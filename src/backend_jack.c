#define _GNU_SOURCE
#include "audio_backend.h"
#include <jack/jack.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct {
    NtAudioHostCtx *ctx;
    jack_client_t  *client;
    jack_port_t    *out_l;
    jack_port_t    *out_r;
    jack_port_t    *in_l;
    jack_port_t    *in_r;
    uint32_t        sample_rate;
    uint32_t        buf_size;
    float           cap_tmp[4096 * 2];
    int             rt_reported;
    volatile int    shutdown_flag;
} JackState;

/* 100% Real-Time Lock-Free JACK process() callback:
 * Reads Windows float32 PCM directly out of IVSHMEM and writes Linux mic PCM directly into IVSHMEM.
 * Zero syscalls, zero mutexes, zero heap allocations! */
static int jack_process_cb(jack_nframes_t nframes, void *arg) {
    JackState *js = (JackState *)arg;
    NtAudioHostCtx *ctx = js->ctx;
    NtAudioShm *shm = ctx->shm;

    if (!js->rt_reported) {
        js->rt_reported = 1;
        int pol = 0;
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0 &&
            (pol == SCHED_FIFO || pol == SCHED_RR) && sp.sched_priority > 0) {
            __atomic_store_n(&shm->host_rt_prio, (uint32_t)sp.sched_priority, __ATOMIC_RELEASE);
        } else {
            nt_audio_promote_rt_thread(ctx, ctx->rt_prio);
        }
    }

    float *ol = (float *)jack_port_get_buffer(js->out_l, nframes);
    float *or_ = (float *)jack_port_get_buffer(js->out_r, nframes);
    if (!ol || !or_) return 0;

    uint32_t p_active = __atomic_load_n(&shm->play.active, __ATOMIC_ACQUIRE);
    uint32_t in_rate  = __atomic_load_n(&shm->play.sample_rate, __ATOMIC_ACQUIRE);
    if (p_active && in_rate >= 8000) {
        uint32_t win_per = __atomic_load_n(&shm->play.period_frames, __ATOMIC_ACQUIRE);
        /* Target ring fill = max(win_period + 1ms, requested target_latency_ms) */
        uint32_t min_fill = win_per + (in_rate / 1000u);
        uint32_t req_fill = (ctx->target_latency_ms > 0) ? (in_rate * ctx->target_latency_ms / 1000u) : 0u;
        uint32_t target = (req_fill > min_fill) ? req_fill : min_fill;
        if (target < 128u) target = 128u;

        nt_resampler_pull(&ctx->play_rs, &shm->play, shm->play_buf,
                          in_rate, js->sample_rate, target, (uint32_t)nframes,
                          NULL, ol, or_);
    } else {
        memset(ol, 0, (size_t)nframes * sizeof(float));
        memset(or_, 0, (size_t)nframes * sizeof(float));
    }

    /* Reverse path: Linux JACK mic -> IVSHMEM cap_buf (when virtual cable mic mode active) */
    if (nt_audio_should_capture_shm(ctx)) {
        const float *il = (const float *)jack_port_get_buffer(js->in_l, nframes);
        const float *ir = (const float *)jack_port_get_buffer(js->in_r, nframes);
        if (il && ir) {
            uint32_t nf = (uint32_t)nframes;
            if (nf > 4096u) nf = 4096u;
            for (uint32_t i = 0; i < nf; i++) {
                js->cap_tmp[i * 2u]      = il[i];
                js->cap_tmp[i * 2u + 1u] = ir[i];
            }
            if (!__atomic_load_n(&shm->cap.active, __ATOMIC_RELAXED)) {
                __atomic_store_n(&shm->cap.sample_rate, js->sample_rate, __ATOMIC_RELAXED);
                __atomic_store_n(&shm->cap.channels, NT_AUDIO_CHANNELS, __ATOMIC_RELAXED);
                __atomic_store_n(&shm->cap.period_frames, js->buf_size, __ATOMIC_RELAXED);
                __atomic_add_fetch(&shm->cap.stream_gen, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&shm->cap.active, 1u, __ATOMIC_RELEASE);
            }
            nt_ring_write(&shm->cap, shm->cap_buf, js->cap_tmp, nf);
        }
    } else if (__atomic_load_n(&shm->cap.active, __ATOMIC_RELAXED)) {
        __atomic_store_n(&shm->cap.active, 0u, __ATOMIC_RELEASE);
    }

    return 0;
}

static void jack_shutdown_cb(void *arg) {
    JackState *js = (JackState *)arg;
    js->shutdown_flag = 1;
}

static int jack_probe(NtAudioHostCtx *ctx) {
    (void)ctx;
    jack_status_t st = 0;
    jack_client_t *c = jack_client_open("nt-audio-probe", JackNoStartServer, &st);
    if (!c) return 0;
    jack_client_close(c);
    return 1;
}

static void connect_pair(jack_client_t *c, const char *my_l, const char *my_r,
                         const char *prefix, unsigned long flags, int is_playback) {
    const char **ports = jack_get_ports(c, (prefix && prefix[0]) ? prefix : NULL,
                                        JACK_DEFAULT_AUDIO_TYPE, flags);
    if (!ports) return;
    if (ports[0]) {
        const char *p0 = ports[0];
        const char *p1 = ports[1] ? ports[1] : ports[0];
        if (is_playback) {
            jack_connect(c, my_l, p0);
            jack_connect(c, my_r, p1);
        } else {
            jack_connect(c, p0, my_l);
            jack_connect(c, p1, my_r);
        }
    }
    jack_free(ports);
}

static int jack_run(NtAudioHostCtx *ctx) {
    JackState js;
    memset(&js, 0, sizeof(js));
    js.ctx = ctx;

    jack_status_t st = 0;
    js.client = jack_client_open(ctx->client_name, JackNoStartServer, &st);
    if (!js.client) {
        fprintf(stderr, "[nt-audio] JACK server unavailable (status=0x%x)\n", (unsigned)st);
        return -1;
    }

    js.sample_rate = (uint32_t)jack_get_sample_rate(js.client);
    js.buf_size    = (uint32_t)jack_get_buffer_size(js.client);
    nt_resampler_init(&ctx->play_rs);

    js.out_l = jack_port_register(js.client, "out_L", JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    js.out_r = jack_port_register(js.client, "out_R", JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput, 0);
    js.in_l  = jack_port_register(js.client, "in_L",  JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput,  0);
    js.in_r  = jack_port_register(js.client, "in_R",  JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput,  0);
    if (!js.out_l || !js.out_r || !js.in_l || !js.in_r) {
        jack_client_close(js.client);
        return -1;
    }

    jack_set_process_callback(js.client, jack_process_cb, &js);
    jack_on_shutdown(js.client, jack_shutdown_cb, &js);

    if (jack_activate(js.client) != 0) {
        fprintf(stderr, "[nt-audio] jack_activate failed\n");
        jack_client_close(js.client);
        return -1;
    }

    /* Auto-connect to physical playback/capture (or user-specified JACK port regex) */
    unsigned long out_flags = (ctx->jack_out_prefix[0]) ? JackPortIsInput : (JackPortIsPhysical | JackPortIsInput);
    unsigned long in_flags  = (ctx->jack_in_prefix[0])  ? JackPortIsOutput : (JackPortIsPhysical | JackPortIsOutput);
    connect_pair(js.client, jack_port_name(js.out_l), jack_port_name(js.out_r),
                 ctx->jack_out_prefix, out_flags, 1);
    connect_pair(js.client, jack_port_name(js.in_l), jack_port_name(js.in_r),
                 ctx->jack_in_prefix, in_flags, 0);

    __atomic_store_n(&ctx->shm->host_backend, NT_AUDIO_BACKEND_JACK, __ATOMIC_RELEASE);
    printf("[nt-audio] JACK RT backend active: client=%s rate=%uHz period=%u (%.2f ms)\n",
           jack_get_client_name(js.client), js.sample_rate, js.buf_size,
           1000.0 * (double)js.buf_size / (double)js.sample_rate);
    fflush(stdout);

    while (!(*ctx->quit) && !js.shutdown_flag) {
        js.sample_rate = (uint32_t)jack_get_sample_rate(js.client);
        js.buf_size    = (uint32_t)jack_get_buffer_size(js.client);
        nt_audio_update_telemetry(ctx, js.sample_rate, js.buf_size);
        usleep(50000);
    }

    __atomic_store_n(&ctx->shm->cap.active, 0u, __ATOMIC_RELEASE);
    jack_deactivate(js.client);
    jack_client_close(js.client);
    return js.shutdown_flag ? 1 : 0;
}

const NtAudioBackendOps g_backend_jack = {
    .name  = "jack",
    .id    = NT_AUDIO_BACKEND_JACK,
    .probe = jack_probe,
    .run   = jack_run,
};
