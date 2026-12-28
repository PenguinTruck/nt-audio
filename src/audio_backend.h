#ifndef NT_AUDIO_BACKEND_H
#define NT_AUDIO_BACKEND_H

#include <signal.h>
#include <stdint.h>
#include "shm_audio.h"
#include "audio_dsp.h"

typedef struct {
    NtAudioShm            *shm;
    volatile sig_atomic_t *quit;
    char                   client_name[64];
    uint32_t               target_latency_ms; /* 0 = minimum automatic */
    uint32_t               mic_mode;          /* NT_AUDIO_MIC_* */
    int                    rt_prio;           /* Requested SCHED_FIFO priority (default 50, 0 = disabled) */
    char                   jack_out_prefix[128];
    char                   jack_in_prefix[128];
    NtAudioResampler       play_rs;
    int                    report_as_pipewire;
} NtAudioHostCtx;

typedef struct {
    const char *name;
    uint32_t    id;
    int (*probe)(NtAudioHostCtx *ctx);
    int (*run)(NtAudioHostCtx *ctx);
} NtAudioBackendOps;

extern const NtAudioBackendOps g_backend_jack;
extern const NtAudioBackendOps g_backend_pulse;
extern const NtAudioBackendOps g_backend_pipewire;
extern const NtAudioBackendOps g_backend_alsa;

/* Helper shared by all backends to publish live latency & fill telemetry */
void nt_audio_update_telemetry(NtAudioHostCtx *ctx, uint32_t host_rate, uint32_t host_period_frames);

/* Returns 1 if Linux should pump mic samples into IVSHMEM cap_buf right now */
int nt_audio_should_capture_shm(const NtAudioHostCtx *ctx);

/* Promote calling audio I/O thread to SCHED_FIFO + mlockall, publishing host_rt_prio in SHM.
 * Returns active SCHED_FIFO priority (>0) on success, 0 if disabled, or -1 if unauthorized (EPERM). */
int nt_audio_promote_rt_thread(NtAudioHostCtx *ctx, int requested_prio);

#endif /* NT_AUDIO_BACKEND_H */
