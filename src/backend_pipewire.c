#define _GNU_SOURCE
#include "audio_backend.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

/*
 * PipeWire backend:
 * Detects a live PipeWire daemon socket ($XDG_RUNTIME_DIR/pipewire-0), configures
 * PIPEWIRE_LATENCY for minimal quantum (e.g. 256/48000 = 5.33ms), and connects
 * cleanly over PipeWire's native PulseAudio compatibility bridge (pipewire-pulse)
 * with zero fragile SPA POD ABI dependencies across PipeWire versions.
 */

static int pipewire_probe(NtAudioHostCtx *ctx) {
    const char *rdir = getenv("XDG_RUNTIME_DIR");
    if (!rdir || !rdir[0]) return 0;
    char sock[256];
    snprintf(sock, sizeof(sock), "%s/pipewire-0", rdir);
    if (access(sock, R_OK | W_OK) != 0) return 0;
    return g_backend_pulse.probe(ctx);
}

static int pipewire_run(NtAudioHostCtx *ctx) {
    uint32_t lat_ms = ctx->target_latency_ms ? ctx->target_latency_ms : 6u;
    uint32_t quantum = (48000u * lat_ms) / 1000u;
    if (quantum < 128u) quantum = 128u;
    char lat_env[32];
    snprintf(lat_env, sizeof(lat_env), "%u/48000", quantum);
    setenv("PIPEWIRE_LATENCY", lat_env, 0);

    ctx->report_as_pipewire = 1;
    int rc = g_backend_pulse.run(ctx);
    ctx->report_as_pipewire = 0;
    return rc;
}

const NtAudioBackendOps g_backend_pipewire = {
    .name  = "pipewire",
    .id    = NT_AUDIO_BACKEND_PIPEWIRE,
    .probe = pipewire_probe,
    .run   = pipewire_run,
};
