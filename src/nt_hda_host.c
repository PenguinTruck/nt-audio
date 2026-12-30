/*
 * nt_hda_host.c — Word-Clocked Out-of-Process Intel HDA Audio Daemon (MIT)
 *
 * Bridges stock QEMU 8.2 `x-pci-proxy-dev` directly to Linux audio servers:
 *   - `pulse`: PipeWire-Pulse / PulseAudio async callback via dlopen("libpulse.so.0")
 *              (zero libpulse-dev build dep; appears in KDE Volume / pavucontrol,
 *               routes cleanly into Viper4Linux and follows default sink switches).
 *   - `jack`:  PipeWire-JACK RT callback (~2.67 ms Word Clock, 0 resampling),
 *              connecting to the system default sink (e.g. Viper4Linux), a chosen
 *              PipeWire sink (`--target <sink>`), or physical hardware (`--target physical`).
 *   - `clock`: Free-running CLOCK_MONOTONIC fallback (also engaged automatically
 *              during transient host audio restarts so Windows hdaudio.sys never stalls).
 */
#define _GNU_SOURCE
#include "nt_hda_core.h"
#include "nt_hda_transport.h"
#include <dlfcn.h>
#include <errno.h>
#include <jack/jack.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_quit = 0;

static void on_sig(int sig) {
    (void)sig;
    g_quit = 1;
}

/* ---- Minimal stable libpulse.so.0 ABI (dlopen'd at runtime) ---- */
typedef struct pa_threaded_mainloop pa_threaded_mainloop;
typedef struct pa_mainloop_api      pa_mainloop_api;
typedef struct pa_context           pa_context;
typedef struct pa_stream            pa_stream;
typedef struct pa_channel_map       pa_channel_map;
typedef struct pa_operation         pa_operation;

enum { PA_SAMPLE_FLOAT32LE = 5 };
enum { PA_CONTEXT_READY = 4, PA_CONTEXT_FAILED = 5, PA_CONTEXT_TERMINATED = 6 };
enum { PA_STREAM_READY = 2, PA_STREAM_FAILED = 3, PA_STREAM_TERMINATED = 4 };
enum {
    PA_STREAM_START_CORKED       = 0x0001,
    PA_STREAM_INTERPOLATE_TIMING = 0x0002,
    PA_STREAM_AUTO_TIMING_UPDATE = 0x0008,
    PA_STREAM_ADJUST_LATENCY     = 0x2000
};
enum { PA_SEEK_RELATIVE = 0 };

typedef struct {
    int      format;
    uint32_t rate;
    uint8_t  channels;
} pa_sample_spec;

typedef struct {
    uint32_t maxlength;
    uint32_t tlength;
    uint32_t prebuf;
    uint32_t minreq;
    uint32_t fragsize;
} pa_buffer_attr;

typedef void (*pa_context_notify_cb_t)(pa_context *, void *);
typedef void (*pa_stream_notify_cb_t)(pa_stream *, void *);
typedef void (*pa_stream_request_cb_t)(pa_stream *, size_t, void *);
typedef void (*pa_stream_success_cb_t)(pa_stream *, int, void *);
typedef void (*pa_free_cb_t)(void *);

typedef struct {
    void *dl;
    pa_threaded_mainloop *(*ml_new)(void);
    void                  (*ml_free)(pa_threaded_mainloop *);
    int                   (*ml_start)(pa_threaded_mainloop *);
    void                  (*ml_stop)(pa_threaded_mainloop *);
    void                  (*ml_lock)(pa_threaded_mainloop *);
    void                  (*ml_unlock)(pa_threaded_mainloop *);
    void                  (*ml_wait)(pa_threaded_mainloop *);
    void                  (*ml_signal)(pa_threaded_mainloop *, int);
    pa_mainloop_api      *(*ml_get_api)(pa_threaded_mainloop *);
    pa_context           *(*ctx_new)(pa_mainloop_api *, const char *);
    void                  (*ctx_unref)(pa_context *);
    int                   (*ctx_connect)(pa_context *, const char *, int, const void *);
    void                  (*ctx_disconnect)(pa_context *);
    void                  (*ctx_set_state_cb)(pa_context *, pa_context_notify_cb_t, void *);
    int                   (*ctx_get_state)(const pa_context *);
    pa_stream            *(*st_new)(pa_context *, const char *, const pa_sample_spec *, const pa_channel_map *);
    void                  (*st_unref)(pa_stream *);
    int                   (*st_connect_playback)(pa_stream *, const char *, const pa_buffer_attr *, int, const void *, pa_stream *);
    int                   (*st_connect_record)(pa_stream *, const char *, const pa_buffer_attr *, int);
    int                   (*st_disconnect)(pa_stream *);
    void                  (*st_set_state_cb)(pa_stream *, pa_stream_notify_cb_t, void *);
    void                  (*st_set_write_cb)(pa_stream *, pa_stream_request_cb_t, void *);
    void                  (*st_set_read_cb)(pa_stream *, pa_stream_request_cb_t, void *);
    void                  (*st_set_underflow_cb)(pa_stream *, pa_stream_notify_cb_t, void *);
    void                  (*st_set_overflow_cb)(pa_stream *, pa_stream_notify_cb_t, void *);
    const pa_buffer_attr *(*st_get_buffer_attr)(pa_stream *);
    int                   (*st_get_latency)(pa_stream *, uint64_t *, int *);
    pa_operation         *(*st_cork)(pa_stream *, int, pa_stream_success_cb_t, void *);
    pa_operation         *(*st_flush)(pa_stream *, pa_stream_success_cb_t, void *);
    pa_operation         *(*st_set_buffer_attr)(pa_stream *, const pa_buffer_attr *, pa_stream_success_cb_t, void *);
    void                  (*op_unref)(pa_operation *);
    int                   (*st_get_state)(const pa_stream *);
    int                   (*st_begin_write)(pa_stream *, void **, size_t *);
    int                   (*st_write)(pa_stream *, const void *, size_t, pa_free_cb_t, int64_t, int);
    int                   (*st_peek)(pa_stream *, const void **, size_t *);
    int                   (*st_drop)(pa_stream *);
} PaApi;

static int load_pa_api(PaApi *pa) {
    memset(pa, 0, sizeof(*pa));
    pa->dl = dlopen("libpulse.so.0", RTLD_NOW | RTLD_LOCAL);
    if (!pa->dl) return -1;
#define LOAD(f, s) do { *(void **)(&pa->f) = dlsym(pa->dl, s); \
    if (!pa->f) { dlclose(pa->dl); pa->dl = NULL; return -1; } } while (0)
    LOAD(ml_new,              "pa_threaded_mainloop_new");
    LOAD(ml_free,             "pa_threaded_mainloop_free");
    LOAD(ml_start,            "pa_threaded_mainloop_start");
    LOAD(ml_stop,             "pa_threaded_mainloop_stop");
    LOAD(ml_lock,             "pa_threaded_mainloop_lock");
    LOAD(ml_unlock,           "pa_threaded_mainloop_unlock");
    LOAD(ml_wait,             "pa_threaded_mainloop_wait");
    LOAD(ml_signal,           "pa_threaded_mainloop_signal");
    LOAD(ml_get_api,          "pa_threaded_mainloop_get_api");
    LOAD(ctx_new,             "pa_context_new");
    LOAD(ctx_unref,           "pa_context_unref");
    LOAD(ctx_connect,         "pa_context_connect");
    LOAD(ctx_disconnect,      "pa_context_disconnect");
    LOAD(ctx_set_state_cb,    "pa_context_set_state_callback");
    LOAD(ctx_get_state,       "pa_context_get_state");
    LOAD(st_new,              "pa_stream_new");
    LOAD(st_unref,            "pa_stream_unref");
    LOAD(st_connect_playback, "pa_stream_connect_playback");
    LOAD(st_connect_record,   "pa_stream_connect_record");
    LOAD(st_disconnect,       "pa_stream_disconnect");
    LOAD(st_set_state_cb,     "pa_stream_set_state_callback");
    LOAD(st_set_write_cb,     "pa_stream_set_write_callback");
    LOAD(st_set_read_cb,      "pa_stream_set_read_callback");
    *(void **)(&pa->st_set_underflow_cb) = dlsym(pa->dl, "pa_stream_set_underflow_callback");
    *(void **)(&pa->st_set_overflow_cb)  = dlsym(pa->dl, "pa_stream_set_overflow_callback");
    *(void **)(&pa->st_get_buffer_attr)  = dlsym(pa->dl, "pa_stream_get_buffer_attr");
    *(void **)(&pa->st_get_latency)      = dlsym(pa->dl, "pa_stream_get_latency");
    *(void **)(&pa->st_cork)             = dlsym(pa->dl, "pa_stream_cork");
    *(void **)(&pa->st_flush)            = dlsym(pa->dl, "pa_stream_flush");
    *(void **)(&pa->st_set_buffer_attr)  = dlsym(pa->dl, "pa_stream_set_buffer_attr");
    *(void **)(&pa->op_unref)            = dlsym(pa->dl, "pa_operation_unref");
    LOAD(st_get_state,        "pa_stream_get_state");
    LOAD(st_begin_write,      "pa_stream_begin_write");
    LOAD(st_write,            "pa_stream_write");
    LOAD(st_peek,             "pa_stream_peek");
    LOAD(st_drop,             "pa_stream_drop");
#undef LOAD
    return 0;
}

typedef enum {
    HDA_BK_JACK = 0,
    HDA_BK_PULSE,
    HDA_BK_CLOCK,
} HdaBackendKind;

/* Simple lock-free SPSC mic ring for Pulse capture -> Word Clock tick */
#define PULSE_MIC_RING_FRAMES 4096u

typedef struct {
    NtHdaCore      *hda;
    int             num_slots;
    HdaBackendKind  backend_kind;
    char            client_name[64];
    char            target_sink[192]; /* "auto", "physical", or explicit sink name */
    char            resolved_target[192];
    char            status_file[256];

    volatile int      audio_alive;
    volatile uint32_t host_rate;
    volatile uint32_t quantum_frames;
    volatile uint32_t pulse_tlen_frames;
    volatile uint32_t live_latency_us;
    uint32_t          pa_lat_poll_div;
    volatile int      rt_prio;
    int               rt_checked;
    volatile uint64_t underruns;
    volatile uint64_t overruns;
    /* Power management: event-driven cork/uncork + power-saver buffer scaling + 3ms fade-in */
    int               pm_efd;
    volatile int      want_out_active;
    volatile int      want_in_active;
    volatile int      play_corked;
    volatile int      mic_corked;
    volatile int      power_saver;
    volatile uint32_t fade_in_rem;

    /* PipeWire-JACK state */
    jack_client_t  *jc;
    jack_port_t    *out_l[NT_HDA_MAX_OUT_SLOTS];
    jack_port_t    *out_r[NT_HDA_MAX_OUT_SLOTS];
    jack_port_t    *in_l;
    jack_port_t    *in_r;

    /* PipeWire-Pulse state */
    PaApi                 pa;
    pa_threaded_mainloop *pa_ml;
    pa_context           *pa_ctx;
    pa_stream            *pa_play[NT_HDA_MAX_OUT_SLOTS];
    pa_stream            *pa_rec;
    float                 mic_l[PULSE_MIC_RING_FRAMES];
    float                 mic_r[PULSE_MIC_RING_FRAMES];
    uint32_t              mic_w;
    uint32_t              mic_r_idx;

    pthread_t       fallback_thr;
    int             fallback_started;
} NtHdaAudioClock;

static void promote_current_rt(NtHdaAudioClock *ac) {
    if (ac->rt_checked) return;
    ac->rt_checked = 1;
    int pol = 0;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0 &&
        (pol == SCHED_FIFO || pol == SCHED_RR) && sp.sched_priority > 0) {
        ac->rt_prio = sp.sched_priority;
        return;
    }
    sp.sched_priority = 50;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
        ac->rt_prio = 50;
    }
}

/* Query default PulseAudio/PipeWire sink name via pactl (best-effort) */
static int query_default_sink(char *out, size_t cap) {
    out[0] = '\0';
    FILE *fp = popen("pactl get-default-sink 2>/dev/null", "r");
    if (!fp) return -1;
    if (fgets(out, (int)cap, fp)) {
        size_t n = strlen(out);
        while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r' || out[n - 1] == ' ')) {
            out[--n] = '\0';
        }
    }
    pclose(fp);
    return out[0] ? 0 : -1;
}

/* ---- PipeWire-JACK Word-Clock backend ---- */
static int jack_process_cb(jack_nframes_t nframes, void *arg) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)arg;
    promote_current_rt(ac);
    ac->quantum_frames = (uint32_t)nframes;

    float *ol[NT_HDA_MAX_OUT_SLOTS];
    float *or_[NT_HDA_MAX_OUT_SLOTS];
    for (int s = 0; s < ac->num_slots; s++) {
        ol[s]  = ac->out_l[s] ? (float *)jack_port_get_buffer(ac->out_l[s], nframes) : NULL;
        or_[s] = ac->out_r[s] ? (float *)jack_port_get_buffer(ac->out_r[s], nframes) : NULL;
    }
    const float *il = ac->in_l ? (const float *)jack_port_get_buffer(ac->in_l, nframes) : NULL;
    const float *ir = ac->in_r ? (const float *)jack_port_get_buffer(ac->in_r, nframes) : NULL;

    nt_hda_core_word_clock_tick(ac->hda, ol, or_, ac->num_slots, il, ir, nframes);
    return 0;
}

static void jack_shutdown_cb(void *arg) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)arg;
    fprintf(stderr, "nt-hda: PipeWire-JACK disconnected — switching to monotonic fallback Word Clock\n");
    ac->audio_alive = 0;
}

static int connect_jack_to_sink_prefix(NtHdaAudioClock *ac, const char *sink_name) {
    char pat[256];
    snprintf(pat, sizeof(pat), "^%s:", sink_name);
    const char **ports = jack_get_ports(ac->jc, pat, JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput);
    if (!ports || !ports[0]) {
        if (ports) jack_free(ports);
        return -1;
    }
    const char *p_l = ports[0];
    const char *p_r = ports[1] ? ports[1] : ports[0];
    for (int s = 0; s < ac->num_slots; s++) {
        if (ac->out_l[s]) jack_connect(ac->jc, jack_port_name(ac->out_l[s]), p_l);
        if (ac->out_r[s]) jack_connect(ac->jc, jack_port_name(ac->out_r[s]), p_r);
    }
    snprintf(ac->resolved_target, sizeof(ac->resolved_target), "%s", sink_name);
    jack_free(ports);
    return 0;
}

static int start_jack_clock(NtHdaAudioClock *ac) {
    jack_status_t st = 0;
    ac->jc = jack_client_open(ac->client_name, JackNoStartServer, &st);
    if (!ac->jc) {
        fprintf(stderr, "nt-hda: PipeWire-JACK unavailable (status=0x%x); using monotonic fallback clock\n", st);
        return -1;
    }

    jack_set_process_callback(ac->jc, jack_process_cb, ac);
    jack_on_shutdown(ac->jc, jack_shutdown_cb, ac);

    for (int s = 0; s < ac->num_slots; s++) {
        char pl[64], pr[64];
        if (s == 0) {
            snprintf(pl, sizeof(pl), "win_shared_L");
            snprintf(pr, sizeof(pr), "win_shared_R");
        } else {
            snprintf(pl, sizeof(pl), "win_slot%d_L", s);
            snprintf(pr, sizeof(pr), "win_slot%d_R", s);
        }
        ac->out_l[s] = jack_port_register(ac->jc, pl, JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
        ac->out_r[s] = jack_port_register(ac->jc, pr, JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    }
    ac->in_l = jack_port_register(ac->jc, "win_mic_L", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    ac->in_r = jack_port_register(ac->jc, "win_mic_R", JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);

    if (jack_activate(ac->jc) != 0) {
        fprintf(stderr, "nt-hda: jack_activate failed\n");
        jack_client_close(ac->jc);
        ac->jc = NULL;
        return -1;
    }

    int connected = 0;
    if (ac->target_sink[0] && strcmp(ac->target_sink, "physical") != 0) {
        char want[192];
        if (strcmp(ac->target_sink, "auto") == 0) {
            if (query_default_sink(want, sizeof(want)) == 0) {
                connected = (connect_jack_to_sink_prefix(ac, want) == 0);
            }
        } else {
            connected = (connect_jack_to_sink_prefix(ac, ac->target_sink) == 0);
        }
    }
    if (!connected) {
        const char **phys_out = jack_get_ports(ac->jc, NULL, JACK_DEFAULT_AUDIO_TYPE,
                                               JackPortIsPhysical | JackPortIsInput);
        if (phys_out && phys_out[0]) {
            const char *r_target = phys_out[1] ? phys_out[1] : phys_out[0];
            for (int s = 0; s < ac->num_slots; s++) {
                if (ac->out_l[s]) jack_connect(ac->jc, jack_port_name(ac->out_l[s]), phys_out[0]);
                if (ac->out_r[s]) jack_connect(ac->jc, jack_port_name(ac->out_r[s]), r_target);
            }
            snprintf(ac->resolved_target, sizeof(ac->resolved_target), "physical");
        }
        if (phys_out) jack_free(phys_out);
    }

    const char **phys_in = jack_get_ports(ac->jc, NULL, JACK_DEFAULT_AUDIO_TYPE,
                                          JackPortIsPhysical | JackPortIsOutput);
    if (phys_in && phys_in[0]) {
        const char *r_src = phys_in[1] ? phys_in[1] : phys_in[0];
        if (ac->in_l) jack_connect(ac->jc, phys_in[0], jack_port_name(ac->in_l));
        if (ac->in_r) jack_connect(ac->jc, r_src,      jack_port_name(ac->in_r));
    }
    if (phys_in) jack_free(phys_in);

    ac->host_rate      = (uint32_t)jack_get_sample_rate(ac->jc);
    ac->quantum_frames = (uint32_t)jack_get_buffer_size(ac->jc);
    ac->audio_alive    = 1;
    fprintf(stderr, "nt-hda: PipeWire-JACK Word Clock locked (rate=%u Hz, quantum=%u frames, slots=%d, target=%s)\n",
            (unsigned)ac->host_rate, (unsigned)ac->quantum_frames, ac->num_slots,
            ac->resolved_target[0] ? ac->resolved_target : "default");
    return 0;
}

/* ---- PipeWire-Pulse (libpulse.so.0 async callback) backend ---- */
static void pa_ctx_cb(pa_context *c, void *ud) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    int st = ac->pa.ctx_get_state(c);
    if (st == PA_CONTEXT_READY) {
        promote_current_rt(ac);
    } else if (st == PA_CONTEXT_FAILED || st == PA_CONTEXT_TERMINATED) {
        ac->audio_alive = 0;
    }
    ac->pa.ml_signal(ac->pa_ml, 0);
}

static void pa_st_cb(pa_stream *s, void *ud) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    int st = ac->pa.st_get_state(s);
    if (st == PA_STREAM_FAILED || st == PA_STREAM_TERMINATED) {
        ac->audio_alive = 0;
    }
    ac->pa.ml_signal(ac->pa_ml, 0);
}

static void pa_underflow_cb(pa_stream *s, void *ud) {
    (void)s;
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    __atomic_add_fetch(&ac->underruns, 1ULL, __ATOMIC_RELAXED);
}

static void pa_overflow_cb(pa_stream *s, void *ud) {
    (void)s;
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    __atomic_add_fetch(&ac->overruns, 1ULL, __ATOMIC_RELAXED);
}

static void pa_rec_cb(pa_stream *s, size_t nbytes, void *ud) {
    (void)nbytes;
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    const size_t fsz = 2 * sizeof(float);
    for (;;) {
        const void *data = NULL;
        size_t len = 0;
        if (ac->pa.st_peek(s, &data, &len) != 0 || len == 0) break;
        if (data && len >= fsz) {
            const float *src = (const float *)data;
            uint32_t nf = (uint32_t)(len / fsz);
            uint32_t w = __atomic_load_n(&ac->mic_w, __ATOMIC_RELAXED);
            for (uint32_t i = 0; i < nf; i++) {
                uint32_t idx = (w + i) & (PULSE_MIC_RING_FRAMES - 1u);
                ac->mic_l[idx] = src[i * 2u];
                ac->mic_r[idx] = src[i * 2u + 1u];
            }
            __atomic_store_n(&ac->mic_w, w + nf, __ATOMIC_RELEASE);
        }
        ac->pa.st_drop(s);
    }
}

static void pa_play_cb(pa_stream *s, size_t nbytes, void *ud) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)ud;
    promote_current_rt(ac);
    const size_t fsz = 2 * sizeof(float);
    /* Periodically sample real negotiated PipeWire-Pulse buffer & latency (~6 Hz) */
    if ((++ac->pa_lat_poll_div & 63u) == 1u) {
        if (ac->pa.st_get_buffer_attr) {
            const pa_buffer_attr *ba = ac->pa.st_get_buffer_attr(s);
            if (ba) {
                if (ba->minreq >= fsz) {
                    __atomic_store_n(&ac->quantum_frames, (uint32_t)(ba->minreq / fsz), __ATOMIC_RELAXED);
                }
                if (ba->tlength >= fsz) {
                    __atomic_store_n(&ac->pulse_tlen_frames, (uint32_t)(ba->tlength / fsz), __ATOMIC_RELAXED);
                }
            }
        }
        if (ac->pa.st_get_latency) {
            uint64_t lat_us = 0;
            int neg = 0;
            if (ac->pa.st_get_latency(s, &lat_us, &neg) == 0 && !neg && lat_us > 0 && lat_us < 2000000ULL) {
                __atomic_store_n(&ac->live_latency_us, (uint32_t)lat_us, __ATOMIC_RELAXED);
            }
        }
    }
    /* Tick at most 128 frames (1 half-buffer of a 256-frame low-latency BDL) per call so
     * LPIB advances cleanly past each IOC boundary instead of wrapping an entire cbl=2048 ring. */
    const uint32_t max_nf = 128u;

    float ol_buf[NT_HDA_MAX_OUT_SLOTS][256];
    float or_buf[NT_HDA_MAX_OUT_SLOTS][256];
    float *ol_ptrs[NT_HDA_MAX_OUT_SLOTS];
    float *or_ptrs[NT_HDA_MAX_OUT_SLOTS];
    for (int sl = 0; sl < ac->num_slots; sl++) {
        ol_ptrs[sl] = ol_buf[sl];
        or_ptrs[sl] = or_buf[sl];
    }
    float il_buf[256], ir_buf[256];

    while (nbytes >= fsz) {
        size_t chunk = nbytes;
        if (chunk > (size_t)max_nf * fsz) chunk = (size_t)max_nf * fsz;
        void *p0 = NULL;
        if (ac->pa.st_begin_write(s, &p0, &chunk) != 0 || !p0 || chunk < fsz) break;
        if (chunk > nbytes) chunk = nbytes;
        chunk -= (chunk % fsz);
        uint32_t nf = (uint32_t)(chunk / fsz);
        if (nf > max_nf) { nf = max_nf; chunk = (size_t)nf * fsz; }
        if (nf == 0) break;

        /* Pull mic samples if available */
        uint32_t w = __atomic_load_n(&ac->mic_w, __ATOMIC_ACQUIRE);
        uint32_t r = ac->mic_r_idx;
        uint32_t avail = w - r;
        if (avail > PULSE_MIC_RING_FRAMES) {
            r = w - nf;
            avail = nf;
        }
        for (uint32_t i = 0; i < nf; i++) {
            if (i < avail) {
                uint32_t idx = (r + i) & (PULSE_MIC_RING_FRAMES - 1u);
                il_buf[i] = ac->mic_l[idx];
                ir_buf[i] = ac->mic_r[idx];
            } else {
                il_buf[i] = 0.0f;
                ir_buf[i] = 0.0f;
            }
        }
        ac->mic_r_idx = r + (avail < nf ? avail : nf);

        nt_hda_core_word_clock_tick(ac->hda, ol_ptrs, or_ptrs, ac->num_slots, il_buf, ir_buf, nf);

        /* Smooth 3 ms (144-frame @ 48 kHz) fade-in on uncork to prevent DC-step pops */
        uint32_t fade_rem = __atomic_load_n(&ac->fade_in_rem, __ATOMIC_ACQUIRE);
        const uint32_t fade_total = 144u;
        float *dst0 = (float *)p0;
        for (uint32_t i = 0; i < nf; i++) {
            float g = 1.0f;
            if (fade_rem > 0) {
                g = (float)(fade_total - fade_rem) / (float)fade_total;
                fade_rem--;
            }
            dst0[i * 2u]      = ol_buf[0][i] * g;
            dst0[i * 2u + 1u] = or_buf[0][i] * g;
        }
        if (fade_rem != __atomic_load_n(&ac->fade_in_rem, __ATOMIC_RELAXED)) {
            __atomic_store_n(&ac->fade_in_rem, fade_rem, __ATOMIC_RELEASE);
        }
        ac->pa.st_write(s, p0, chunk, NULL, 0, PA_SEEK_RELATIVE);

        /* Write secondary slots in lockstep if multi-slot pool is enabled */
        for (int sl = 1; sl < ac->num_slots; sl++) {
            if (!ac->pa_play[sl]) continue;
            void *ps = NULL;
            size_t sz = chunk;
            if (ac->pa.st_begin_write(ac->pa_play[sl], &ps, &sz) == 0 && ps && sz >= chunk) {
                float *ds = (float *)ps;
                for (uint32_t i = 0; i < nf; i++) {
                    ds[i * 2u]      = ol_buf[sl][i];
                    ds[i * 2u + 1u] = or_buf[sl][i];
                }
                ac->pa.st_write(ac->pa_play[sl], ps, chunk, NULL, 0, PA_SEEK_RELATIVE);
            }
        }

        nbytes -= chunk;
    }
}

static int detect_power_saver(void) {
    char buf[64];
    FILE *f = fopen("/sys/devices/system/cpu/cpu0/cpufreq/energy_performance_preference", "r");
    if (f) {
        if (fgets(buf, (int)sizeof(buf), f)) {
            fclose(f);
            if (strncmp(buf, "power", 5) == 0 && strncmp(buf, "power_", 6) != 0) return 1;
            return 0;
        }
        fclose(f);
    }
    f = fopen("/sys/firmware/acpi/platform_profile", "r");
    if (f) {
        if (fgets(buf, (int)sizeof(buf), f)) {
            fclose(f);
            if (strncmp(buf, "low-power", 9) == 0) return 1;
        } else {
            fclose(f);
        }
    }
    return 0;
}

static uint32_t fill_pulse_buf_attr(int power_saver, pa_buffer_attr *play_attr, pa_buffer_attr *rec_attr) {
    const uint32_t qframes = power_saver ? 1024u : 128u;
    const uint32_t qbytes  = qframes * 2u * (uint32_t)sizeof(float);
    /* Never set maxlength tight: pipewire-pulse negotiates tlength >= 2..3*qbytes,
     * so maxlength=(uint32_t)-1 prevents cascading "overrun recover" drops.
     * In power-saver mode (1024f = 21.3ms / 47Hz), 8x fewer wakeups + ~42ms buffer absorbs
     * both CPU downclocking and hardware DAC wakeup cleanly. */
    if (play_attr) {
        play_attr->maxlength = (uint32_t)-1;
        play_attr->tlength   = power_saver ? (qbytes * 2u) : (qbytes * 3u);
        play_attr->prebuf    = power_saver ? qbytes        : (qbytes * 2u);
        play_attr->minreq    = qbytes;
        play_attr->fragsize  = (uint32_t)-1;
    }
    if (rec_attr) {
        rec_attr->maxlength  = (uint32_t)-1;
        rec_attr->tlength    = (uint32_t)-1;
        rec_attr->prebuf     = (uint32_t)-1;
        rec_attr->minreq     = (uint32_t)-1;
        rec_attr->fragsize   = power_saver ? qbytes : (qbytes * 2u);
    }
    return qframes;
}

static int start_pulse_clock(NtHdaAudioClock *ac) {
    if (load_pa_api(&ac->pa) != 0) {
        fprintf(stderr, "nt-hda: libpulse.so.0 unavailable; using monotonic fallback clock\n");
        return -1;
    }

    ac->pa_ml = ac->pa.ml_new();
    if (!ac->pa_ml) return -1;
    ac->pa.ml_lock(ac->pa_ml);

    ac->pa_ctx = ac->pa.ctx_new(ac->pa.ml_get_api(ac->pa_ml), ac->client_name);
    if (!ac->pa_ctx) goto fail_unlock;

    ac->pa.ctx_set_state_cb(ac->pa_ctx, pa_ctx_cb, ac);
    if (ac->pa.ctx_connect(ac->pa_ctx, NULL, 0, NULL) != 0) goto fail_unlock;
    if (ac->pa.ml_start(ac->pa_ml) != 0) goto fail_unlock;

    while (!g_quit) {
        int st = ac->pa.ctx_get_state(ac->pa_ctx);
        if (st == PA_CONTEXT_READY) break;
        if (st == PA_CONTEXT_FAILED || st == PA_CONTEXT_TERMINATED) goto fail_unlock;
        ac->pa.ml_wait(ac->pa_ml);
    }

    pa_sample_spec ss = { .format = PA_SAMPLE_FLOAT32LE, .rate = 48000u, .channels = 2 };
    int ps = detect_power_saver();
    ac->power_saver = ps;
    pa_buffer_attr play_attr, rec_attr;
    const uint32_t qframes = fill_pulse_buf_attr(ps, &play_attr, &rec_attr);

    const char *sink_arg = NULL;
    if (ac->target_sink[0] && strcmp(ac->target_sink, "auto") != 0 && strcmp(ac->target_sink, "physical") != 0) {
        sink_arg = ac->target_sink;
        snprintf(ac->resolved_target, sizeof(ac->resolved_target), "%s", ac->target_sink);
    } else {
        if (query_default_sink(ac->resolved_target, sizeof(ac->resolved_target)) != 0) {
            snprintf(ac->resolved_target, sizeof(ac->resolved_target), "default");
        }
    }

    int can_cork = (ac->pa.st_cork != NULL && ac->pa.op_unref != NULL);
    int flags = PA_STREAM_ADJUST_LATENCY | PA_STREAM_INTERPOLATE_TIMING | PA_STREAM_AUTO_TIMING_UPDATE;
    int play_flags = flags | (can_cork ? PA_STREAM_START_CORKED : 0);
    int rec_flags  = flags | (can_cork ? PA_STREAM_START_CORKED : 0);
    for (int sl = 0; sl < ac->num_slots; sl++) {
        char sname[64];
        if (sl == 0) snprintf(sname, sizeof(sname), "Windows Audio (nt-hda)");
        else         snprintf(sname, sizeof(sname), "Windows Slot %d (nt-hda)", sl);
        ac->pa_play[sl] = ac->pa.st_new(ac->pa_ctx, sname, &ss, NULL);
        if (!ac->pa_play[sl]) goto fail_unlock;
        ac->pa.st_set_state_cb(ac->pa_play[sl], pa_st_cb, ac);
        if (sl == 0) {
            ac->pa.st_set_write_cb(ac->pa_play[sl], pa_play_cb, ac);
            if (ac->pa.st_set_underflow_cb) ac->pa.st_set_underflow_cb(ac->pa_play[sl], pa_underflow_cb, ac);
            if (ac->pa.st_set_overflow_cb)  ac->pa.st_set_overflow_cb(ac->pa_play[sl], pa_overflow_cb, ac);
        }
        if (ac->pa.st_connect_playback(ac->pa_play[sl], sink_arg, &play_attr, play_flags, NULL, NULL) != 0) {
            goto fail_unlock;
        }
    }
    ac->play_corked = can_cork ? 1 : 0;

    /* Connect optional mic capture stream (starts corked so hardware mic stays suspended until used) */
    ac->pa_rec = ac->pa.st_new(ac->pa_ctx, "Windows Mic (nt-hda)", &ss, NULL);
    if (ac->pa_rec) {
        ac->pa.st_set_state_cb(ac->pa_rec, pa_st_cb, ac);
        ac->pa.st_set_read_cb(ac->pa_rec, pa_rec_cb, ac);
        if (ac->pa.st_connect_record(ac->pa_rec, NULL, &rec_attr, rec_flags) != 0) {
            ac->pa.st_unref(ac->pa_rec);
            ac->pa_rec = NULL;
        } else {
            ac->mic_corked = can_cork ? 1 : 0;
        }
    }

    while (!g_quit) {
        int st = ac->pa.st_get_state(ac->pa_play[0]);
        if (st == PA_STREAM_READY) break;
        if (st == PA_STREAM_FAILED || st == PA_STREAM_TERMINATED) goto fail_unlock;
        ac->pa.ml_wait(ac->pa_ml);
    }

    ac->host_rate      = 48000u;
    ac->quantum_frames = qframes;
    ac->audio_alive    = 1;
    ac->pa.ml_unlock(ac->pa_ml);
    fprintf(stderr, "nt-hda: PipeWire-Pulse Word Clock locked (rate=48000 Hz, chunk=%u frames, power_saver=%d, cork=%d, slots=%d, target=%s)\n",
            (unsigned)qframes, ps, can_cork, ac->num_slots, ac->resolved_target);
    return 0;

fail_unlock:
    ac->pa.ml_unlock(ac->pa_ml);
    fprintf(stderr, "nt-hda: PipeWire-Pulse init failed; using monotonic fallback clock\n");
    return -1;
}

static void stop_pulse_clock(NtHdaAudioClock *ac) {
    if (!ac->pa_ml) return;
    ac->pa.ml_lock(ac->pa_ml);
    for (int sl = 0; sl < ac->num_slots; sl++) {
        if (ac->pa_play[sl]) {
            ac->pa.st_disconnect(ac->pa_play[sl]);
            ac->pa.st_unref(ac->pa_play[sl]);
            ac->pa_play[sl] = NULL;
        }
    }
    if (ac->pa_rec) {
        ac->pa.st_disconnect(ac->pa_rec);
        ac->pa.st_unref(ac->pa_rec);
        ac->pa_rec = NULL;
    }
    if (ac->pa_ctx) {
        ac->pa.ctx_disconnect(ac->pa_ctx);
        ac->pa.ctx_unref(ac->pa_ctx);
        ac->pa_ctx = NULL;
    }
    ac->pa.ml_unlock(ac->pa_ml);
    ac->pa.ml_stop(ac->pa_ml);
    ac->pa.ml_free(ac->pa_ml);
    ac->pa_ml = NULL;
    if (ac->pa.dl) {
        dlclose(ac->pa.dl);
        ac->pa.dl = NULL;
    }
}

static void write_status_json(const NtHdaAudioClock *ac) {
    if (!ac->status_file[0]) return;
    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%s.tmp.%d", ac->status_file, (int)getpid());
    FILE *f = fopen(tmp, "w");
    if (!f) return;

    int active_out = 0, active_in = 0;
    uint64_t verbs = 0, irqs = 0, ticks = 0;
    pthread_mutex_lock(&ac->hda->lock);
    verbs = ac->hda->verbs_processed;
    irqs  = ac->hda->irqs_raised;
    ticks = ac->hda->word_clock_ticks;
    for (int i = 0; i < ac->hda->num_streams; i++) {
        if (ac->hda->streams[i].ctl & HDA_SD_CTL_RUN) {
            if (ac->hda->streams[i].is_output) active_out++;
            else active_in++;
        }
    }
    pthread_mutex_unlock(&ac->hda->lock);

    uint32_t rate    = ac->audio_alive ? ac->host_rate : 48000u;
    uint32_t quantum = ac->audio_alive ? ac->quantum_frames : 256u;
    if (rate == 0) rate = 48000u;
    if (quantum == 0) quantum = 128u;
    double est_ms = (double)quantum * 1000.0 / (double)rate;
    if (ac->audio_alive && ac->backend_kind == HDA_BK_PULSE) {
        uint32_t live_us = __atomic_load_n(&ac->live_latency_us, __ATOMIC_RELAXED);
        uint32_t tlen_f  = __atomic_load_n(&ac->pulse_tlen_frames, __ATOMIC_RELAXED);
        if (live_us > 0) {
            est_ms = (double)live_us / 1000.0;
        } else if (tlen_f > 0) {
            est_ms = (double)tlen_f * 1000.0 / (double)rate;
        }
    }
    const char *bk = "nt-hda (Monotonic Clock)";
    if (ac->audio_alive) {
        bk = (ac->backend_kind == HDA_BK_PULSE) ? "nt-hda (PipeWire-Pulse)" : "nt-hda (PipeWire-JACK)";
    }
    uint64_t u_cnt = __atomic_load_n(&ac->underruns, __ATOMIC_RELAXED);
    uint64_t o_cnt = __atomic_load_n(&ac->overruns, __ATOMIC_RELAXED);

    fprintf(f,
            "{\"ok\":true,\"mode\":\"hda\",\"pid\":%d,\"host_alive\":true,"
            "\"agent_alive\":%s,\"backend\":\"%s\",\"hda_backend\":\"%s\","
            "\"target_sink\":\"%s\",\"host_rate\":%u,"
            "\"quantum_frames\":%u,\"est_play_latency_ms\":%.2f,"
            "\"rt_enabled\":%s,\"rt_prio\":%d,\"slots\":%d,"
            "\"active_out_streams\":%d,\"active_in_streams\":%d,"
            "\"verbs\":%llu,\"irqs\":%llu,\"ticks\":%llu,"
            "\"underruns\":%llu,\"overruns\":%llu,"
            "\"power_saver\":%s,\"play_corked\":%s,\"mic_corked\":%s}\n",
            (int)getpid(),
            verbs > 0 ? "true" : "false",
            bk,
            (ac->backend_kind == HDA_BK_PULSE) ? "pulse" : (ac->backend_kind == HDA_BK_JACK ? "jack" : "clock"),
            ac->resolved_target[0] ? ac->resolved_target : "auto",
            (unsigned)rate,
            (unsigned)quantum,
            est_ms,
            ac->rt_prio > 0 ? "true" : "false",
            ac->rt_prio,
            ac->num_slots,
            active_out,
            active_in,
            (unsigned long long)verbs,
            (unsigned long long)irqs,
            (unsigned long long)ticks,
            (unsigned long long)u_cnt,
            (unsigned long long)o_cnt,
            ac->power_saver ? "true" : "false",
            ac->play_corked ? "true" : "false",
            ac->mic_corked  ? "true" : "false");
    fclose(f);
    rename(tmp, ac->status_file);
}

static uint64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void on_hda_stream_state(void *opaque, int active_out, int active_in) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)opaque;
    if (!ac) return;
    __atomic_store_n(&ac->want_out_active, active_out, __ATOMIC_RELEASE);
    __atomic_store_n(&ac->want_in_active,  active_in,  __ATOMIC_RELEASE);
    if (ac->pm_efd >= 0) {
        uint64_t one = 1;
        ssize_t r = write(ac->pm_efd, &one, sizeof(one));
        (void)r;
    }
}

static void apply_pulse_cork(NtHdaAudioClock *ac, int is_output, int cork) {
    if (!ac->pa_ml || !ac->audio_alive || !ac->pa.st_cork || !ac->pa.op_unref) return;
    if (is_output) {
        if (!cork) {
            /* Arm 3 ms linear fade-in before uncorking to prevent DC-step pops */
            __atomic_store_n(&ac->fade_in_rem, 144u, __ATOMIC_RELEASE);
        }
        ac->pa.ml_lock(ac->pa_ml);
        for (int sl = 0; sl < ac->num_slots; sl++) {
            if (!ac->pa_play[sl]) continue;
            pa_operation *op = ac->pa.st_cork(ac->pa_play[sl], cork, NULL, NULL);
            if (op) ac->pa.op_unref(op);
            if (cork && ac->pa.st_flush) {
                pa_operation *fop = ac->pa.st_flush(ac->pa_play[sl], NULL, NULL);
                if (fop) ac->pa.op_unref(fop);
            }
        }
        ac->pa.ml_unlock(ac->pa_ml);
        ac->play_corked = cork ? 1 : 0;
    } else if (ac->pa_rec) {
        ac->pa.ml_lock(ac->pa_ml);
        if (!cork) {
            ac->mic_r_idx = __atomic_load_n(&ac->mic_w, __ATOMIC_ACQUIRE);
        }
        pa_operation *op = ac->pa.st_cork(ac->pa_rec, cork, NULL, NULL);
        if (op) ac->pa.op_unref(op);
        ac->pa.ml_unlock(ac->pa_ml);
        ac->mic_corked = cork ? 1 : 0;
    }
}

static void apply_pulse_power_profile(NtHdaAudioClock *ac, int ps) {
    if (!ac->pa_ml || !ac->audio_alive || !ac->pa.st_set_buffer_attr || !ac->pa.op_unref) return;
    pa_buffer_attr play_attr, rec_attr;
    uint32_t qf = fill_pulse_buf_attr(ps, &play_attr, &rec_attr);
    ac->pa.ml_lock(ac->pa_ml);
    for (int sl = 0; sl < ac->num_slots; sl++) {
        if (!ac->pa_play[sl]) continue;
        pa_operation *op = ac->pa.st_set_buffer_attr(ac->pa_play[sl], &play_attr, NULL, NULL);
        if (op) ac->pa.op_unref(op);
    }
    if (ac->pa_rec) {
        pa_operation *op = ac->pa.st_set_buffer_attr(ac->pa_rec, &rec_attr, NULL, NULL);
        if (op) ac->pa.op_unref(op);
    }
    ac->pa.ml_unlock(ac->pa_ml);
    ac->power_saver    = ps;
    ac->quantum_frames = qf;
    fprintf(stderr, "nt-hda: switched PipeWire-Pulse profile -> %s (chunk=%u frames)\n",
            ps ? "power-saver" : "low-latency", (unsigned)qf);
}

/* Event-driven power/cork manager & 1 Hz telemetry writer (falls back to 5.33 ms Word Clock only if host audio dies) */
static void *fallback_clock_thread(void *arg) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)arg;
    const uint32_t quantum = 256u;
    const uint64_t period_ns = 5333333ULL;

    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);

    uint64_t last_status_ms = 0;
    uint64_t out_idle_since = 0;
    uint64_t in_idle_since  = 0;
    write_status_json(ac);
    last_status_ms = monotonic_ms();

    while (!g_quit) {
        if (!ac->audio_alive) {
            /* Monotonic fallback Word Clock when PipeWire/JACK is disconnected */
            next_ts.tv_nsec += (long)period_ns;
            while (next_ts.tv_nsec >= 1000000000L) {
                next_ts.tv_sec  += 1;
                next_ts.tv_nsec -= 1000000000L;
            }
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL);
            if (!ac->audio_alive) {
                nt_hda_core_word_clock_tick(ac->hda, NULL, NULL, 0, NULL, NULL, quantum);
            }
            uint64_t now = monotonic_ms();
            if (now - last_status_ms >= 1000ULL) {
                last_status_ms = now;
                write_status_json(ac);
            }
            continue;
        }

        /* Healthy audio server: sleep at 1 Hz (or wake instantaneously via pm_efd on HDA RUN change) */
        int wait_ms = 1000;
        if (ac->backend_kind == HDA_BK_PULSE) {
            int want_out = __atomic_load_n(&ac->want_out_active, __ATOMIC_ACQUIRE);
            int want_in  = __atomic_load_n(&ac->want_in_active,  __ATOMIC_ACQUIRE);
            uint64_t now = monotonic_ms();

            if (want_out > 0) {
                out_idle_since = 0;
                if (ac->play_corked) apply_pulse_cork(ac, 1, 0);
            } else if (!ac->play_corked) {
                if (out_idle_since == 0) out_idle_since = now;
                uint64_t elapsed = now - out_idle_since;
                if (elapsed >= 3000ULL) {
                    apply_pulse_cork(ac, 1, 1);
                    out_idle_since = 0;
                } else {
                    int rem = (int)(3000ULL - elapsed);
                    if (rem < wait_ms) wait_ms = rem;
                }
            }

            if (want_in > 0) {
                in_idle_since = 0;
                if (ac->mic_corked) apply_pulse_cork(ac, 0, 0);
            } else if (!ac->mic_corked && ac->pa_rec) {
                if (in_idle_since == 0) in_idle_since = now;
                uint64_t elapsed = now - in_idle_since;
                if (elapsed >= 1000ULL) {
                    apply_pulse_cork(ac, 0, 1);
                    in_idle_since = 0;
                } else {
                    int rem = (int)(1000ULL - elapsed);
                    if (rem < wait_ms) wait_ms = rem;
                }
            }
        }

        if (ac->pm_efd >= 0) {
            struct pollfd pfd = { .fd = ac->pm_efd, .events = POLLIN };
            if (poll(&pfd, 1, wait_ms) > 0 && (pfd.revents & POLLIN)) {
                uint64_t v = 0;
                ssize_t r = read(ac->pm_efd, &v, sizeof(v));
                (void)r;
            }
        } else {
            struct timespec slp = { .tv_sec = wait_ms / 1000, .tv_nsec = (long)(wait_ms % 1000) * 1000000L };
            nanosleep(&slp, NULL);
        }

        uint64_t now = monotonic_ms();
        if (now - last_status_ms >= 1000ULL) {
            last_status_ms = now;
            if (ac->backend_kind == HDA_BK_PULSE && ac->audio_alive) {
                int ps = detect_power_saver();
                if (ps != ac->power_saver) {
                    apply_pulse_power_profile(ac, ps);
                }
            }
            write_status_json(ac);
            clock_gettime(CLOCK_MONOTONIC, &next_ts);
        }
    }
    return NULL;
}

static void usage(const char *argv0) {
    fprintf(stderr,
        "Usage: %s [OPTIONS]\n"
        "  --fd <N>            Connect to QEMU x-pci-proxy-dev over inherited socket fd\n"
        "  --qmp <path>        Hot-plug into running QEMU via QMP UNIX socket\n"
        "  --virsh <vm>        Hot-plug into running libvirt VM via virsh --pass-fds\n"
        "  --bus <id>          PCI bridge bus id for --qmp/--virsh (e.g. pci.16)\n"
        "  --addr <hex>        PCI slot address on SHPC bridge (e.g. 0x2; avoid 0x0)\n"
        "  --id <id>           PCI device id for --qmp/--virsh (default: nthda0)\n"
        "  --slots <1..15>     Output DAC/Pin slots (default: 1; use 15 for 14+1 pool)\n"
        "  --backend <mode>    Audio backend: jack (PipeWire-JACK) | pulse (PipeWire-Pulse) | clock\n"
        "  --target <sink>     Output target: auto (default sink, e.g. viper) | physical | <sink_name>\n"
        "  --name <str>        Client name (default: nt-hda)\n"
        "  --status-file <p>   Write live JSON telemetry periodically to path\n",
        argv0);
}

int main(int argc, char **argv) {
    int            sock_fd  = -1;
    const char    *qmp_path = NULL;
    const char    *virsh_vm = NULL;
    const char    *pci_bus  = NULL;
    const char    *pci_addr = "0x2";
    const char    *dev_id   = "nthda0";
    int            slots    = 1;
    HdaBackendKind bk_kind  = HDA_BK_JACK;
    const char    *target   = "auto";
    const char    *cname    = "nt-hda";
    const char    *st_file  = NULL;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--fd") == 0 && i + 1 < argc) {
            sock_fd = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--qmp") == 0 && i + 1 < argc) {
            qmp_path = argv[++i];
        } else if (strcmp(argv[i], "--virsh") == 0 && i + 1 < argc) {
            virsh_vm = argv[++i];
        } else if (strcmp(argv[i], "--bus") == 0 && i + 1 < argc) {
            pci_bus = argv[++i];
        } else if (strcmp(argv[i], "--addr") == 0 && i + 1 < argc) {
            pci_addr = argv[++i];
        } else if (strcmp(argv[i], "--id") == 0 && i + 1 < argc) {
            dev_id = argv[++i];
        } else if (strcmp(argv[i], "--slots") == 0 && i + 1 < argc) {
            slots = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--backend") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            if (strcmp(b, "clock") == 0)      bk_kind = HDA_BK_CLOCK;
            else if (strcmp(b, "pulse") == 0) bk_kind = HDA_BK_PULSE;
            else                              bk_kind = HDA_BK_JACK;
        } else if (strcmp(argv[i], "--target") == 0 && i + 1 < argc) {
            target = argv[++i];
        } else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) {
            cname = argv[++i];
        } else if (strcmp(argv[i], "--status-file") == 0 && i + 1 < argc) {
            st_file = argv[++i];
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    if (sock_fd < 0 && !qmp_path && !virsh_vm) {
        usage(argv[0]);
        return 2;
    }

    /* Elevate MMIO/IRQ helper threads ahead of nice-0 batch jobs (pairs with PTHREAD_PRIO_INHERIT) */
    (void)setpriority(PRIO_PROCESS, 0, -15);

    signal(SIGINT,  on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    NtHdaCore hda;
    nt_hda_core_init(&hda, slots, NULL, NULL);

    NtHdaMpQemu *tr = NULL;
    if (virsh_vm) {
        tr = nt_hda_mpqemu_attach_virsh(&hda, virsh_vm, pci_bus, pci_addr, dev_id);
    } else if (qmp_path) {
        tr = nt_hda_mpqemu_attach_qmp(&hda, qmp_path, pci_bus, dev_id);
    } else {
        tr = nt_hda_mpqemu_create(&hda, sock_fd);
    }
    if (!tr) {
        nt_hda_core_destroy(&hda);
        return 1;
    }

    pthread_mutex_lock(&hda.lock);
    hda.irq_cb     = nt_hda_mpqemu_irq_cb;
    hda.irq_opaque = tr;
    pthread_mutex_unlock(&hda.lock);

    NtHdaAudioClock ac;
    memset(&ac, 0, sizeof(ac));
    ac.hda          = &hda;
    ac.num_slots    = hda.num_out_slots;
    ac.backend_kind = bk_kind;
    ac.pm_efd       = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    snprintf(ac.client_name, sizeof(ac.client_name), "%s", cname);
    snprintf(ac.target_sink, sizeof(ac.target_sink), "%s", target);
    if (st_file) {
        snprintf(ac.status_file, sizeof(ac.status_file), "%s", st_file);
    }

    pthread_mutex_lock(&hda.lock);
    hda.stream_state_cb     = on_hda_stream_state;
    hda.stream_state_opaque = &ac;
    pthread_mutex_unlock(&hda.lock);

    if (bk_kind == HDA_BK_PULSE) {
        start_pulse_clock(&ac);
    } else if (bk_kind == HDA_BK_JACK) {
        start_jack_clock(&ac);
    }
    if (pthread_create(&ac.fallback_thr, NULL, fallback_clock_thread, &ac) == 0) {
        ac.fallback_started = 1;
    }

    int rc = nt_hda_mpqemu_serve(tr, &g_quit);
    g_quit = 1;
    if (ac.pm_efd >= 0) {
        uint64_t one = 1;
        ssize_t r = write(ac.pm_efd, &one, sizeof(one));
        (void)r;
    }
    if (ac.fallback_started) {
        pthread_join(ac.fallback_thr, NULL);
    }

    if (ac.jc) {
        jack_deactivate(ac.jc);
        jack_client_close(ac.jc);
        ac.jc = NULL;
    }
    stop_pulse_clock(&ac);
    if (ac.pm_efd >= 0) {
        close(ac.pm_efd);
        ac.pm_efd = -1;
    }
    if (ac.status_file[0]) {
        unlink(ac.status_file);
    }

    fprintf(stderr, "nt-hda: shutdown (verbs=%llu, irqs=%llu, ticks=%llu)\n",
            (unsigned long long)hda.verbs_processed,
            (unsigned long long)hda.irqs_raised,
            (unsigned long long)hda.word_clock_ticks);

    nt_hda_mpqemu_destroy(tr);
    nt_hda_core_destroy(&hda);
    return (rc == 0) ? 0 : 1;
}
