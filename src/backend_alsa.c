#define _GNU_SOURCE
#include "audio_backend.h"
#include <alsa/asoundlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Direct low-latency ALSA fallback backend (for headless/minimal Linux systems). */

static int alsa_probe(NtAudioHostCtx *ctx) {
    (void)ctx;
    snd_pcm_t *pcm = NULL;
    if (snd_pcm_open(&pcm, "default", SND_PCM_STREAM_PLAYBACK, SND_PCM_NONBLOCK) < 0) return 0;
    snd_pcm_close(pcm);
    return 1;
}

static int alsa_run(NtAudioHostCtx *ctx) {
    snd_pcm_t *pcm = NULL;
    int err = snd_pcm_open(&pcm, "default", SND_PCM_STREAM_PLAYBACK, 0);
    if (err < 0) {
        fprintf(stderr, "[nt-audio] ALSA open failed: %s\n", snd_strerror(err));
        return -1;
    }

    unsigned int rate = 48000;
    uint32_t w_rate = __atomic_load_n(&ctx->shm->play.sample_rate, __ATOMIC_ACQUIRE);
    if (w_rate == 44100u || w_rate == 48000u) rate = w_rate;

    uint32_t lat_ms = ctx->target_latency_ms ? ctx->target_latency_ms : 12u;
    snd_pcm_uframes_t period = (snd_pcm_uframes_t)((rate * lat_ms) / 2000u);
    if (period < 128) period = 128;
    snd_pcm_uframes_t buffer = period * 2;

    snd_pcm_hw_params_t *hw = NULL;
    snd_pcm_hw_params_alloca(&hw);
    snd_pcm_hw_params_any(pcm, hw);
    snd_pcm_hw_params_set_access(pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED);
    snd_pcm_hw_params_set_format(pcm, hw, SND_PCM_FORMAT_FLOAT_LE);
    snd_pcm_hw_params_set_channels(pcm, hw, NT_AUDIO_CHANNELS);
    snd_pcm_hw_params_set_rate_near(pcm, hw, &rate, NULL);
    snd_pcm_hw_params_set_period_size_near(pcm, hw, &period, NULL);
    snd_pcm_hw_params_set_buffer_size_near(pcm, hw, &buffer);

    if ((err = snd_pcm_hw_params(pcm, hw)) < 0) {
        fprintf(stderr, "[nt-audio] ALSA hw_params failed: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        return -1;
    }

    float *buf = (float *)calloc((size_t)period * NT_AUDIO_CHANNELS, sizeof(float));
    if (!buf) { snd_pcm_close(pcm); return -1; }

    nt_resampler_init(&ctx->play_rs);
    nt_audio_promote_rt_thread(ctx, ctx->rt_prio);
    __atomic_store_n(&ctx->shm->host_backend, NT_AUDIO_BACKEND_ALSA, __ATOMIC_RELEASE);
    printf("[nt-audio] ALSA backend active: rate=%uHz period=%lu buffer=%lu\n",
           rate, (unsigned long)period, (unsigned long)buffer);
    fflush(stdout);

    uint32_t iter = 0;
    while (!(*ctx->quit)) {
        uint32_t p_active = __atomic_load_n(&ctx->shm->play.active, __ATOMIC_ACQUIRE);
        uint32_t in_rate  = __atomic_load_n(&ctx->shm->play.sample_rate, __ATOMIC_ACQUIRE);
        if (p_active && in_rate >= 8000) {
            uint32_t win_per = __atomic_load_n(&ctx->shm->play.period_frames, __ATOMIC_ACQUIRE);
            uint32_t target = win_per + (uint32_t)period;
            nt_resampler_pull(&ctx->play_rs, &ctx->shm->play, ctx->shm->play_buf,
                              in_rate, rate, target, (uint32_t)period,
                              buf, NULL, NULL);
        } else {
            memset(buf, 0, (size_t)period * NT_AUDIO_CHANNELS * sizeof(float));
        }

        snd_pcm_sframes_t written = snd_pcm_writei(pcm, buf, period);
        if (written < 0) {
            written = snd_pcm_recover(pcm, (int)written, 1);
            if (written < 0) break;
        }
        if ((++iter & 7u) == 0u) {
            nt_audio_update_telemetry(ctx, rate, (uint32_t)period);
        }
    }

    free(buf);
    snd_pcm_drop(pcm);
    snd_pcm_close(pcm);
    return 0;
}

const NtAudioBackendOps g_backend_alsa = {
    .name  = "alsa",
    .id    = NT_AUDIO_BACKEND_ALSA,
    .probe = alsa_probe,
    .run   = alsa_run,
};
