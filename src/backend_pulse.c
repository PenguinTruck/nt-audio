#define _GNU_SOURCE
#include "audio_backend.h"
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/*
 * Dynamic libpulse.so.0 async backend (ZERO libpulse-dev build dependency!).
 * Works identically on PulseAudio 16.x (routing through Viper/KDE Volume Mixer)
 * AND on PipeWire desktops via pipewire-pulse with PA_STREAM_ADJUST_LATENCY.
 */

/* Minimal stable PulseAudio ABI types (guaranteed stable since PA 0.9.x) */
typedef struct pa_threaded_mainloop pa_threaded_mainloop;
typedef struct pa_mainloop_api      pa_mainloop_api;
typedef struct pa_context           pa_context;
typedef struct pa_stream            pa_stream;
typedef struct pa_channel_map       pa_channel_map;
typedef struct pa_proplist          pa_proplist;

enum {
    PA_SAMPLE_FLOAT32LE = 5
};
enum {
    PA_CONTEXT_READY      = 4,
    PA_CONTEXT_FAILED     = 5,
    PA_CONTEXT_TERMINATED = 6
};
enum {
    PA_STREAM_READY      = 2,
    PA_STREAM_FAILED     = 3,
    PA_STREAM_TERMINATED = 4
};
enum {
    PA_STREAM_INTERPOLATE_TIMING = 0x0002,
    PA_STREAM_AUTO_TIMING_UPDATE = 0x0008,
    PA_STREAM_ADJUST_LATENCY     = 0x2000
};
enum {
    PA_SEEK_RELATIVE = 0
};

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

typedef void (*pa_context_notify_cb_t)(pa_context *c, void *userdata);
typedef void (*pa_stream_notify_cb_t)(pa_stream *p, void *userdata);
typedef void (*pa_stream_request_cb_t)(pa_stream *p, size_t nbytes, void *userdata);
typedef void (*pa_free_cb_t)(void *p);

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

    pa_context *(*ctx_new)(pa_mainloop_api *, const char *);
    void        (*ctx_unref)(pa_context *);
    int         (*ctx_connect)(pa_context *, const char *, int, const void *);
    void        (*ctx_disconnect)(pa_context *);
    void        (*ctx_set_state_cb)(pa_context *, pa_context_notify_cb_t, void *);
    int         (*ctx_get_state)(const pa_context *);

    pa_stream  *(*st_new)(pa_context *, const char *, const pa_sample_spec *, const pa_channel_map *);
    void        (*st_unref)(pa_stream *);
    int         (*st_connect_playback)(pa_stream *, const char *, const pa_buffer_attr *, int, const void *, pa_stream *);
    int         (*st_connect_record)(pa_stream *, const char *, const pa_buffer_attr *, int);
    int         (*st_disconnect)(pa_stream *);
    void        (*st_set_state_cb)(pa_stream *, pa_stream_notify_cb_t, void *);
    void        (*st_set_write_cb)(pa_stream *, pa_stream_request_cb_t, void *);
    void        (*st_set_read_cb)(pa_stream *, pa_stream_request_cb_t, void *);
    int         (*st_get_state)(const pa_stream *);
    int         (*st_begin_write)(pa_stream *, void **, size_t *);
    int         (*st_write)(pa_stream *, const void *, size_t, pa_free_cb_t, int64_t, int);
    int         (*st_peek)(pa_stream *, const void **, size_t *);
    int         (*st_drop)(pa_stream *);
} PaApi;

static int load_pa_api(PaApi *pa) {
    memset(pa, 0, sizeof(*pa));
    pa->dl = dlopen("libpulse.so.0", RTLD_NOW | RTLD_LOCAL);
    if (!pa->dl) return -1;
#define LOAD(field, sym) do { \
    *(void **)(&pa->field) = dlsym(pa->dl, sym); \
    if (!pa->field) { dlclose(pa->dl); pa->dl = NULL; return -1; } \
} while (0)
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
    LOAD(st_get_state,        "pa_stream_get_state");
    LOAD(st_begin_write,      "pa_stream_begin_write");
    LOAD(st_write,            "pa_stream_write");
    LOAD(st_peek,             "pa_stream_peek");
    LOAD(st_drop,             "pa_stream_drop");
#undef LOAD
    return 0;
}

typedef struct {
    PaApi                pa;
    NtAudioHostCtx      *ctx;
    pa_threaded_mainloop *ml;
    pa_context          *pctx;
    pa_stream           *play_st;
    pa_stream           *rec_st;
    uint32_t             rate;
    uint32_t             period_frames;
    int                  rt_tried;
    volatile int         dead;
} PulseState;

static void ctx_state_cb(pa_context *c, void *ud) {
    PulseState *ps = (PulseState *)ud;
    int st = ps->pa.ctx_get_state(c);
    if (st == PA_CONTEXT_READY && !ps->rt_tried) {
        ps->rt_tried = 1;
        /* This callback executes on pa_threaded_mainloop's audio I/O worker thread. */
        nt_audio_promote_rt_thread(ps->ctx, ps->ctx->rt_prio);
    }
    if (st == PA_CONTEXT_FAILED || st == PA_CONTEXT_TERMINATED) ps->dead = 1;
    ps->pa.ml_signal(ps->ml, 0);
}

static void stream_state_cb(pa_stream *s, void *ud) {
    PulseState *ps = (PulseState *)ud;
    int st = ps->pa.st_get_state(s);
    if (st == PA_STREAM_FAILED || st == PA_STREAM_TERMINATED) ps->dead = 1;
    ps->pa.ml_signal(ps->ml, 0);
}

static void play_write_cb(pa_stream *s, size_t nbytes, void *ud) {
    PulseState *ps = (PulseState *)ud;
    NtAudioHostCtx *ctx = ps->ctx;
    NtAudioShm *shm = ctx->shm;
    const size_t frame_sz = NT_AUDIO_CHANNELS * sizeof(float);

    const size_t max_chunk = (size_t)ps->period_frames * frame_sz;
    while (nbytes >= frame_sz) {
        void *buf = NULL;
        size_t chunk = (nbytes > max_chunk) ? max_chunk : nbytes;
        if (ps->pa.st_begin_write(s, &buf, &chunk) != 0 || !buf || chunk < frame_sz) break;
        chunk -= (chunk % frame_sz);
        uint32_t nf = (uint32_t)(chunk / frame_sz);

        uint32_t p_active = __atomic_load_n(&shm->play.active, __ATOMIC_ACQUIRE);
        uint32_t in_rate  = __atomic_load_n(&shm->play.sample_rate, __ATOMIC_ACQUIRE);
        if (p_active && in_rate >= 8000) {
            uint32_t win_per = __atomic_load_n(&shm->play.period_frames, __ATOMIC_ACQUIRE);
            uint32_t rt_on   = __atomic_load_n(&shm->host_rt_prio, __ATOMIC_RELAXED);
            /* With SCHED_FIFO active, 1x period safety cushion is sufficient; non-RT uses 2x. */
            uint32_t min_fill = win_per + (rt_on ? ps->period_frames : (ps->period_frames * 2u));
            uint32_t req_fill = (ctx->target_latency_ms > 0) ? (in_rate * ctx->target_latency_ms / 1000u) : 0u;
            uint32_t target = (req_fill > min_fill) ? req_fill : min_fill;
            nt_resampler_pull(&ctx->play_rs, &shm->play, shm->play_buf,
                              in_rate, ps->rate, target, nf,
                              (float *)buf, NULL, NULL);
        } else {
            memset(buf, 0, chunk);
        }

        ps->pa.st_write(s, buf, chunk, NULL, 0, PA_SEEK_RELATIVE);
        nbytes -= chunk;
    }
}

static void rec_read_cb(pa_stream *s, size_t nbytes, void *ud) {
    (void)nbytes;
    PulseState *ps = (PulseState *)ud;
    NtAudioHostCtx *ctx = ps->ctx;
    NtAudioShm *shm = ctx->shm;
    const size_t frame_sz = NT_AUDIO_CHANNELS * sizeof(float);

    for (;;) {
        const void *data = NULL;
        size_t len = 0;
        if (ps->pa.st_peek(s, &data, &len) != 0 || len == 0) break;
        if (data && len >= frame_sz && nt_audio_should_capture_shm(ctx)) {
            if (!__atomic_load_n(&shm->cap.active, __ATOMIC_RELAXED)) {
                __atomic_store_n(&shm->cap.sample_rate, ps->rate, __ATOMIC_RELAXED);
                __atomic_store_n(&shm->cap.channels, NT_AUDIO_CHANNELS, __ATOMIC_RELAXED);
                __atomic_store_n(&shm->cap.period_frames, ps->period_frames, __ATOMIC_RELAXED);
                __atomic_add_fetch(&shm->cap.stream_gen, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&shm->cap.active, 1u, __ATOMIC_RELEASE);
            }
            nt_ring_write(&shm->cap, shm->cap_buf, (const float *)data, (uint32_t)(len / frame_sz));
        }
        ps->pa.st_drop(s);
    }
}

static int pulse_probe(NtAudioHostCtx *ctx) {
    (void)ctx;
    const char *rdir = getenv("XDG_RUNTIME_DIR");
    if (rdir && rdir[0]) {
        char sock[256];
        snprintf(sock, sizeof(sock), "%s/pulse/native", rdir);
        if (access(sock, R_OK | W_OK) != 0 && !getenv("PULSE_SERVER")) return 0;
    }
    PaApi pa;
    if (load_pa_api(&pa) != 0) return 0;
    dlclose(pa.dl);
    return 1;
}

static int pulse_run(NtAudioHostCtx *ctx) {
    PulseState ps;
    memset(&ps, 0, sizeof(ps));
    ps.ctx = ctx;
    if (load_pa_api(&ps.pa) != 0) {
        fprintf(stderr, "[nt-audio] Failed to dlopen libpulse.so.0\n");
        return -1;
    }

    ps.rate = 48000u;
    uint32_t w_rate = __atomic_load_n(&ctx->shm->play.sample_rate, __ATOMIC_ACQUIRE);
    if (w_rate == 44100u || w_rate == 48000u || w_rate == 96000u) ps.rate = w_rate;
    uint32_t lat_ms = ctx->target_latency_ms ? ctx->target_latency_ms : 8u;
    if (lat_ms < 4u) lat_ms = 4u;
    ps.period_frames = (ps.rate * lat_ms) / 2000u; /* half of tlength */
    if (ps.period_frames < 128u) ps.period_frames = 128u;

    nt_resampler_init(&ctx->play_rs);

    ps.ml = ps.pa.ml_new();
    if (!ps.ml || ps.pa.ml_start(ps.ml) != 0) {
        fprintf(stderr, "[nt-audio] pulse: mainloop start failed\n");
        goto fail;
    }

    ps.pa.ml_lock(ps.ml);
    ps.pctx = ps.pa.ctx_new(ps.pa.ml_get_api(ps.ml), ctx->client_name);
    if (!ps.pctx) {
        fprintf(stderr, "[nt-audio] pulse: pa_context_new failed\n");
        ps.pa.ml_unlock(ps.ml);
        goto fail;
    }

    ps.pa.ctx_set_state_cb(ps.pctx, ctx_state_cb, &ps);
    if (ps.pa.ctx_connect(ps.pctx, NULL, 0, NULL) != 0) {
        fprintf(stderr, "[nt-audio] pulse: pa_context_connect failed\n");
        ps.pa.ml_unlock(ps.ml);
        goto fail;
    }

    while (!(*ctx->quit) && !ps.dead) {
        int st = ps.pa.ctx_get_state(ps.pctx);
        if (st == PA_CONTEXT_READY) break;
        ps.pa.ml_wait(ps.ml);
    }
    if (ps.dead || *ctx->quit) {
        fprintf(stderr, "[nt-audio] pulse: context did not become READY (state=%d)\n",
                ps.pa.ctx_get_state(ps.pctx));
        ps.pa.ml_unlock(ps.ml);
        goto fail;
    }

    pa_sample_spec ss = { .format = PA_SAMPLE_FLOAT32LE, .rate = ps.rate, .channels = NT_AUDIO_CHANNELS };
    const uint32_t frame_sz = NT_AUDIO_CHANNELS * sizeof(float);
    uint32_t tlen_bytes = (ps.rate * lat_ms / 1000u) * frame_sz;
    uint32_t minreq_bytes = ps.period_frames * frame_sz;

    /* Playback stream */
    ps.play_st = ps.pa.st_new(ps.pctx, "Windows Playback", &ss, NULL);
    if (!ps.play_st) {
        fprintf(stderr, "[nt-audio] pulse: pa_stream_new failed\n");
        ps.pa.ml_unlock(ps.ml);
        goto fail;
    }
    ps.pa.st_set_state_cb(ps.play_st, stream_state_cb, &ps);
    ps.pa.st_set_write_cb(ps.play_st, play_write_cb, &ps);

    pa_buffer_attr pb_attr = {
        .maxlength = tlen_bytes * 4u,
        .tlength   = tlen_bytes,
        .prebuf    = 0u,
        .minreq    = minreq_bytes,
        .fragsize  = (uint32_t)-1
    };
    int pflags = PA_STREAM_INTERPOLATE_TIMING | PA_STREAM_AUTO_TIMING_UPDATE | PA_STREAM_ADJUST_LATENCY;
    if (ps.pa.st_connect_playback(ps.play_st, NULL, &pb_attr, pflags, NULL, NULL) != 0) {
        fprintf(stderr, "[nt-audio] pulse: pa_stream_connect_playback failed\n");
        ps.pa.ml_unlock(ps.ml);
        goto fail;
    }
    while (!(*ctx->quit) && !ps.dead) {
        if (ps.pa.st_get_state(ps.play_st) == PA_STREAM_READY) break;
        ps.pa.ml_wait(ps.ml);
    }

    /* Optional Capture stream (opened lazily or immediately when mic mode needs IVSHMEM) */
    ps.rec_st = ps.pa.st_new(ps.pctx, "Windows Microphone", &ss, NULL);
    if (ps.rec_st) {
        ps.pa.st_set_read_cb(ps.rec_st, rec_read_cb, &ps);
        pa_buffer_attr rec_attr = {
            .maxlength = tlen_bytes * 4u,
            .tlength   = (uint32_t)-1,
            .prebuf    = (uint32_t)-1,
            .minreq    = (uint32_t)-1,
            .fragsize  = minreq_bytes
        };
        if (ps.pa.st_connect_record(ps.rec_st, NULL, &rec_attr, PA_STREAM_ADJUST_LATENCY) != 0) {
            ps.pa.st_unref(ps.rec_st);
            ps.rec_st = NULL;
        }
    }
    ps.pa.ml_unlock(ps.ml);

    uint32_t bid = ctx->report_as_pipewire ? NT_AUDIO_BACKEND_PIPEWIRE : NT_AUDIO_BACKEND_PULSE;
    __atomic_store_n(&ctx->shm->host_backend, bid, __ATOMIC_RELEASE);
    printf("[nt-audio] %s backend active: client=%s rate=%uHz target=%ums (period=%u frames)\n",
           ctx->report_as_pipewire ? "PipeWire (Pulse-compat)" : "PulseAudio",
           ctx->client_name, ps.rate, lat_ms, ps.period_frames);
    fflush(stdout);

    while (!(*ctx->quit) && !ps.dead) {
        if (!nt_audio_should_capture_shm(ctx) && __atomic_load_n(&ctx->shm->cap.active, __ATOMIC_RELAXED)) {
            __atomic_store_n(&ctx->shm->cap.active, 0u, __ATOMIC_RELEASE);
        }
        nt_audio_update_telemetry(ctx, ps.rate, ps.period_frames);
        usleep(50000);
    }

    __atomic_store_n(&ctx->shm->cap.active, 0u, __ATOMIC_RELEASE);
    ps.pa.ml_lock(ps.ml);
    if (ps.rec_st)  { ps.pa.st_disconnect(ps.rec_st);  ps.pa.st_unref(ps.rec_st); }
    if (ps.play_st) { ps.pa.st_disconnect(ps.play_st); ps.pa.st_unref(ps.play_st); }
    ps.pa.ctx_disconnect(ps.pctx);
    ps.pa.ctx_unref(ps.pctx);
    ps.pa.ml_unlock(ps.ml);
    ps.pa.ml_stop(ps.ml);
    ps.pa.ml_free(ps.ml);
    dlclose(ps.pa.dl);
    return ps.dead ? 1 : 0;

fail:
    if (ps.pctx) {
        ps.pa.ml_lock(ps.ml);
        ps.pa.ctx_disconnect(ps.pctx);
        ps.pa.ctx_unref(ps.pctx);
        ps.pa.ml_unlock(ps.ml);
    }
    if (ps.ml) { ps.pa.ml_stop(ps.ml); ps.pa.ml_free(ps.ml); }
    if (ps.pa.dl) dlclose(ps.pa.dl);
    return -1;
}

const NtAudioBackendOps g_backend_pulse = {
    .name  = "pulse",
    .id    = NT_AUDIO_BACKEND_PULSE,
    .probe = pulse_probe,
    .run   = pulse_run,
};
