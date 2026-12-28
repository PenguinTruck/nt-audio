#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include "shm_video.h"
#include "shm_audio.h"
#include "audio_backend.h"

static volatile sig_atomic_t g_quit = 0;

static void on_sig(int s) {
    (void)s;
    g_quit = 1;
}

static uint32_t parse_mic_mode(const char *s) {
    if (!s) return NT_AUDIO_MIC_AUTO;
    if (strcmp(s, "shm-vcable") == 0 || strcmp(s, "vcable") == 0 || strcmp(s, "shm") == 0)
        return NT_AUDIO_MIC_SHM_VCABLE;
    if (strcmp(s, "rdp-audin") == 0 || strcmp(s, "audin") == 0 || strcmp(s, "rdp") == 0)
        return NT_AUDIO_MIC_RDP_AUDIN;
    if (strcmp(s, "off") == 0 || strcmp(s, "none") == 0)
        return NT_AUDIO_MIC_OFF;
    return NT_AUDIO_MIC_AUTO;
}

int nt_audio_should_capture_shm(const NtAudioHostCtx *ctx) {
    uint32_t mode = __atomic_load_n(&ctx->shm->requested_mic_mode, __ATOMIC_ACQUIRE);
    if (mode == NT_AUDIO_MIC_OFF || mode == NT_AUDIO_MIC_RDP_AUDIN) return 0;
    if (mode == NT_AUDIO_MIC_SHM_VCABLE) return 1;
    /* NT_AUDIO_MIC_AUTO: only pump IVSHMEM mic if Windows detected a Virtual Audio Cable */
    return __atomic_load_n(&ctx->shm->win_vcable_found, __ATOMIC_ACQUIRE) ? 1 : 0;
}

int nt_audio_promote_rt_thread(NtAudioHostCtx *ctx, int requested_prio) {
    if (!ctx || !ctx->shm) return -1;
    if (requested_prio <= 0) {
        __atomic_store_n(&ctx->shm->host_rt_prio, 0u, __ATOMIC_RELEASE);
        return 0;
    }

    int pmin = sched_get_priority_min(SCHED_FIFO);
    int pmax = sched_get_priority_max(SCHED_FIFO);
    int prio = requested_prio;
    if (pmin > 0 && prio < pmin) prio = pmin;
    if (pmax > 0 && prio > pmax) prio = pmax;

    /* Clamp to RLIMIT_RTPRIO if non-zero (still try requested prio when rlim_cur == 0
     * because CAP_SYS_NICE on the binary allows SCHED_FIFO regardless of RLIMIT_RTPRIO). */
    struct rlimit rl;
    if (getrlimit(RLIMIT_RTPRIO, &rl) == 0 && rl.rlim_cur != RLIM_INFINITY && rl.rlim_cur > 0) {
        if ((rlim_t)prio > rl.rlim_cur) prio = (int)rl.rlim_cur;
    }

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc == 0) {
        /* Lock memory pages into RAM so audio callbacks never stall on page faults */
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
            fprintf(stderr, "[nt-audio] mlockall warning (non-fatal): %s\n", strerror(errno));
        }
        int actual_pol = 0;
        struct sched_param actual_sp;
        memset(&actual_sp, 0, sizeof(actual_sp));
        if (pthread_getschedparam(pthread_self(), &actual_pol, &actual_sp) == 0 &&
            (actual_pol == SCHED_FIFO || actual_pol == SCHED_RR) && actual_sp.sched_priority > 0) {
            prio = actual_sp.sched_priority;
        }
        __atomic_store_n(&ctx->shm->host_rt_prio, (uint32_t)prio, __ATOMIC_RELEASE);
        fprintf(stderr, "[nt-audio] Real-time scheduling active: SCHED_FIFO prio=%d\n", prio);
        return prio;
    }

    __atomic_store_n(&ctx->shm->host_rt_prio, 0u, __ATOMIC_RELEASE);
    fprintf(stderr,
            "[nt-audio] RT scheduling (SCHED_FIFO prio=%d) not authorized: %s "
            "(run audio/install-rt.sh or click '授權 RT 即時排程' in UI)\n",
            prio, strerror(rc));
    return -1;
}

static int print_check_rt_json(int requested_prio) {
    struct rlimit rl_rt = {0, 0};
    struct rlimit rl_ml = {0, 0};
    getrlimit(RLIMIT_RTPRIO, &rl_rt);
    getrlimit(RLIMIT_MEMLOCK, &rl_ml);

    int prio = (requested_prio > 0) ? requested_prio : 50;
    if (rl_rt.rlim_cur != RLIM_INFINITY && rl_rt.rlim_cur > 0 && (rlim_t)prio > rl_rt.rlim_cur) {
        prio = (int)rl_rt.rlim_cur;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    int can_rt = (rc == 0);

    long long max_rt = (rl_rt.rlim_cur == RLIM_INFINITY) ? 99LL : (long long)rl_rt.rlim_cur;
    int ml_unlim = (rl_ml.rlim_cur == RLIM_INFINITY);

    printf("{\"ok\":true,\"can_rt\":%s,\"tested_prio\":%d,\"rlimit_rtprio\":%lld,"
           "\"memlock_unlimited\":%s,\"errno\":%d}\n",
           can_rt ? "true" : "false", prio, max_rt,
           ml_unlim ? "true" : "false", rc);
    return 0;
}

void nt_audio_update_telemetry(NtAudioHostCtx *ctx, uint32_t host_rate, uint32_t host_period_frames) {
    NtAudioShm *shm = ctx->shm;
    __atomic_add_fetch(&shm->host_heartbeat, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->host_sample_rate, host_rate, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->host_period_frames, host_period_frames, __ATOMIC_RELAXED);

    uint32_t pfill_raw = nt_ring_avail_read(&shm->play);
    uint32_t pfill_smooth = __atomic_load_n(&ctx->play_rs.telemetry_fill, __ATOMIC_RELAXED);
    uint32_t pfill = (pfill_smooth > 0) ? pfill_smooth : pfill_raw;
    uint32_t cfill = nt_ring_avail_read(&shm->cap);
    __atomic_store_n(&shm->play_fill_frames, pfill, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->cap_fill_frames, cfill, __ATOMIC_RELAXED);

    uint32_t wrate = __atomic_load_n(&shm->play.sample_rate, __ATOMIC_ACQUIRE);
    uint32_t wper  = __atomic_load_n(&shm->play.period_frames, __ATOMIC_ACQUIRE);
    uint32_t play_us = 0;
    if (wrate >= 8000 && host_rate >= 8000) {
        /* Note: pre-pull ring fill (pfill_smooth) ALREADY includes the host_period_frames
         * accumulated while waiting for the next Linux audio callback (= post_pull_headroom + host_period).
         * Adding host_period_ms on top would double-count the Linux period! */
        double win_ms  = 1000.0 * (double)wper  / (double)wrate;
        double host_ms = 1000.0 * (double)host_period_frames / (double)host_rate;
        double ring_ms = 1000.0 * (double)pfill / (double)wrate;
        double linux_side_ms = (ring_ms > host_ms) ? ring_ms : host_ms;
        play_us = (uint32_t)((win_ms + linux_side_ms) * 1000.0);
    }
    __atomic_store_n(&shm->est_play_latency_us, play_us, __ATOMIC_RELAXED);

    uint32_t cap_us = 0;
    if (host_rate >= 8000 && __atomic_load_n(&shm->win_mic_active, __ATOMIC_ACQUIRE)) {
        double ring_ms = 1000.0 * (double)cfill / (double)host_rate;
        double host_ms = 1000.0 * (double)host_period_frames / (double)host_rate;
        cap_us = (uint32_t)((ring_ms + host_ms * 2.0) * 1000.0);
    }
    __atomic_store_n(&shm->est_cap_latency_us, cap_us, __ATOMIC_RELAXED);
}

static void print_json_escaped(const char *s) {
    putchar('"');
    for (; s && *s; s++) {
        if (*s == '"' || *s == '\\') putchar('\\');
        if ((unsigned char)*s >= 0x20) putchar(*s);
    }
    putchar('"');
}

static int print_status_json(const char *shm_path) {
    int fd = open(shm_path, O_RDONLY);
    if (fd < 0) {
        printf("{\"ok\":false,\"error\":\"cannot open %s: %s\"}\n", shm_path, strerror(errno));
        return 1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || (size_t)st.st_size < NT_SHM_TOTAL_BYTES) {
        close(fd);
        printf("{\"ok\":false,\"error\":\"shm file too small\"}\n");
        return 1;
    }
    void *base = mmap(NULL, NT_SHM_TOTAL_BYTES, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (base == MAP_FAILED) {
        printf("{\"ok\":false,\"error\":\"mmap failed\"}\n");
        return 1;
    }
    const NtAudioShm *a = (const NtAudioShm *)((const uint8_t *)base + NT_AUDIO_SHM_OFFSET);
    int valid = (a->magic == NT_AUDIO_MAGIC && a->version == NT_AUDIO_VERSION);
    if (!valid) {
        printf("{\"ok\":true,\"initialized\":false,\"agent_alive\":false,\"host_alive\":false}\n");
        munmap(base, NT_SHM_TOTAL_BYTES);
        return 0;
    }
    int host_alive = (a->host_pid > 0 && kill((pid_t)a->host_pid, 0) == 0);
    double win_per_ms = (a->play.sample_rate > 0) ? (1000.0 * a->play.period_frames / a->play.sample_rate) : 0.0;
    double host_per_ms = (a->host_sample_rate > 0) ? (1000.0 * a->host_period_frames / a->host_sample_rate) : 0.0;
    double est_ms = (double)a->est_play_latency_us / 1000.0;

    printf("{\"ok\":true,\"initialized\":true,"
           "\"agent_alive\":%s,\"agent_pid\":%u,\"play_active\":%s,"
           "\"win_rate\":%u,\"win_period_frames\":%u,\"win_period_ms\":%.2f,"
           "\"win_play_device\":",
           a->agent_pid ? "true" : "false", a->agent_pid, a->play.active ? "true" : "false",
           a->play.sample_rate, a->play.period_frames, win_per_ms);
    print_json_escaped(a->win_play_device);
    printf(",\"win_vcable_found\":%s,\"win_vcable_device\":",
           a->win_vcable_found ? "true" : "false");
    print_json_escaped(a->win_vcable_device);
    printf(",\"win_mic_active\":%s,"
           "\"host_alive\":%s,\"host_pid\":%u,\"backend\":\"%s\","
           "\"host_rate\":%u,\"host_period_frames\":%u,\"host_period_ms\":%.2f,"
           "\"rt_enabled\":%s,\"rt_prio\":%u,\"target_latency_ms\":%u,"
           "\"mic_mode\":\"%s\",\"play_fill_frames\":%u,\"cap_fill_frames\":%u,"
           "\"est_play_latency_ms\":%.2f,\"underruns\":%u,\"overruns\":%u}\n",
           a->win_mic_active ? "true" : "false",
           host_alive ? "true" : "false", a->host_pid, nt_audio_backend_name(a->host_backend),
           a->host_sample_rate, a->host_period_frames, host_per_ms,
           (host_alive && a->host_rt_prio > 0) ? "true" : "false",
           host_alive ? a->host_rt_prio : 0u, a->target_latency_ms,
           nt_audio_mic_mode_name(a->requested_mic_mode),
           a->play_fill_frames, a->cap_fill_frames,
           est_ms, a->play.underruns, a->play.overruns);
    munmap(base, NT_SHM_TOTAL_BYTES);
    return 0;
}

static int set_mic_mode_only(const char *shm_path, uint32_t mode) {
    int fd = open(shm_path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[nt-audio] cannot open %s: %s\n", shm_path, strerror(errno));
        return 1;
    }
    void *base = mmap(NULL, NT_SHM_TOTAL_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (base == MAP_FAILED) return 1;
    NtAudioShm *a = (NtAudioShm *)((uint8_t *)base + NT_AUDIO_SHM_OFFSET);
    if (a->magic != NT_AUDIO_MAGIC) {
        memset(a, 0, sizeof(*a));
        a->version = NT_AUDIO_VERSION;
        __atomic_store_n(&a->magic, NT_AUDIO_MAGIC, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&a->requested_mic_mode, mode, __ATOMIC_RELEASE);
    munmap(base, NT_SHM_TOTAL_BYTES);
    printf("{\"ok\":true,\"mic_mode\":\"%s\"}\n", nt_audio_mic_mode_name(mode));
    return 0;
}

static const NtAudioBackendOps *select_backend(const char *want, NtAudioHostCtx *ctx) {
    if (strcmp(want, "jack") == 0)     return &g_backend_jack;
    if (strcmp(want, "pipewire") == 0) return &g_backend_pipewire;
    if (strcmp(want, "pulse") == 0)    return &g_backend_pulse;
    if (strcmp(want, "alsa") == 0)     return &g_backend_alsa;

    /* auto: PipeWire -> PulseAudio (preserves user desktop mixer/EQ) -> JACK -> ALSA */
    const NtAudioBackendOps *order[] = {
        &g_backend_pipewire,
        &g_backend_pulse,
        &g_backend_jack,
        &g_backend_alsa,
    };
    for (size_t i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
        if (order[i]->probe(ctx)) return order[i];
    }
    return &g_backend_alsa;
}

int main(int argc, char **argv) {
    const char *shm_path = NT_SHM_DEFAULT_PATH;
    const char *backend_name = "auto";
    const char *bottle_name = "dev1";
    const char *status_path = NULL;
    const char *set_mic_str = NULL;
    uint32_t latency_ms = 0;
    uint32_t mic_mode = NT_AUDIO_MIC_AUTO;
    int rt_prio = 50;
    int check_rt = 0;
    const char *jack_out = "";
    const char *jack_in  = "";

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--shm") == 0 && i + 1 < argc) shm_path = argv[++i];
        else if (strcmp(argv[i], "--backend") == 0 && i + 1 < argc) backend_name = argv[++i];
        else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) bottle_name = argv[++i];
        else if (strcmp(argv[i], "--latency-ms") == 0 && i + 1 < argc) latency_ms = (uint32_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--mic") == 0 && i + 1 < argc) mic_mode = parse_mic_mode(argv[++i]);
        else if (strcmp(argv[i], "--rt-prio") == 0 && i + 1 < argc) rt_prio = atoi(argv[++i]);
        else if (strcmp(argv[i], "--no-rt") == 0) rt_prio = 0;
        else if (strcmp(argv[i], "--check-rt") == 0) check_rt = 1;
        else if (strcmp(argv[i], "--jack-out") == 0 && i + 1 < argc) jack_out = argv[++i];
        else if (strcmp(argv[i], "--jack-in") == 0 && i + 1 < argc) jack_in = argv[++i];
        else if (strcmp(argv[i], "--status") == 0 && i + 1 < argc) status_path = argv[++i];
        else if (strcmp(argv[i], "--set-mic") == 0 && i + 1 < argc) set_mic_str = argv[++i];
        else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            printf("Usage: %s [--shm PATH] [--name BOTTLE] [--backend auto|jack|pipewire|pulse|alsa]\n"
                   "          [--latency-ms MS] [--mic auto|shm-vcable|rdp-audin|off]\n"
                   "          [--rt-prio 1..95 | --no-rt] [--jack-out REGEX] [--jack-in REGEX]\n"
                   "       %s --status SHM_PATH\n"
                   "       %s --check-rt [--rt-prio N]\n"
                   "       %s --set-mic MODE --shm SHM_PATH\n", argv[0], argv[0], argv[0], argv[0]);
            return 0;
        }
    }

    if (check_rt) return print_check_rt_json(rt_prio);
    if (status_path) return print_status_json(status_path);
    if (set_mic_str) return set_mic_mode_only(shm_path, parse_mic_mode(set_mic_str));

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    int fd = open(shm_path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[nt-audio] Cannot open IVSHMEM %s: %s\n", shm_path, strerror(errno));
        return 1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || (size_t)st.st_size < NT_SHM_TOTAL_BYTES) {
        fprintf(stderr, "[nt-audio] IVSHMEM %s too small (%lld < %u)\n",
                shm_path, (long long)st.st_size, NT_SHM_TOTAL_BYTES);
        close(fd);
        return 1;
    }
    void *base = mmap(NULL, NT_SHM_TOTAL_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (base == MAP_FAILED) {
        perror("[nt-audio] mmap");
        return 1;
    }

    NtAudioShm *ashm = (NtAudioShm *)((uint8_t *)base + NT_AUDIO_SHM_OFFSET);
    if (__atomic_load_n(&ashm->magic, __ATOMIC_ACQUIRE) != NT_AUDIO_MAGIC ||
        __atomic_load_n(&ashm->version, __ATOMIC_ACQUIRE) != NT_AUDIO_VERSION) {
        memset(ashm, 0, sizeof(*ashm));
        ashm->version = NT_AUDIO_VERSION;
        __atomic_store_n(&ashm->magic, NT_AUDIO_MAGIC, __ATOMIC_RELEASE);
    }

    __atomic_store_n(&ashm->host_pid, (uint32_t)getpid(), __ATOMIC_RELEASE);
    __atomic_store_n(&ashm->host_rt_prio, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&ashm->target_latency_ms, latency_ms, __ATOMIC_RELEASE);
    __atomic_store_n(&ashm->requested_mic_mode, mic_mode, __ATOMIC_RELEASE);
    /* Reset session xrun counters on fresh host attach so telemetry reflects current session */
    __atomic_store_n(&ashm->play.underruns, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&ashm->play.overruns, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&ashm->cap.underruns, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&ashm->cap.overruns, 0u, __ATOMIC_RELAXED);

    NtAudioHostCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.shm = ashm;
    ctx.quit = &g_quit;
    snprintf(ctx.client_name, sizeof(ctx.client_name), "NT-Seamless-%s", bottle_name);
    ctx.target_latency_ms = latency_ms;
    ctx.mic_mode = mic_mode;
    ctx.rt_prio = rt_prio;
    snprintf(ctx.jack_out_prefix, sizeof(ctx.jack_out_prefix), "%s", jack_out);
    snprintf(ctx.jack_in_prefix, sizeof(ctx.jack_in_prefix), "%s", jack_in);

    while (!g_quit) {
        const NtAudioBackendOps *ops = select_backend(backend_name, &ctx);
        int rc = ops->run(&ctx);
        if (g_quit || rc == 0) break;
        fprintf(stderr, "[nt-audio] Backend '%s' interrupted (rc=%d), retrying in 1s...\n", ops->name, rc);
        sleep(1);
    }

    __atomic_store_n(&ashm->host_rt_prio, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&ashm->host_backend, NT_AUDIO_BACKEND_NONE, __ATOMIC_RELEASE);
    __atomic_store_n(&ashm->host_pid, 0u, __ATOMIC_RELEASE);
    munmap(base, NT_SHM_TOTAL_BYTES);
    return 0;
}
