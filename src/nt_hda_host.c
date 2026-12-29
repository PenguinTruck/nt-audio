/*
 * nt_hda_host.c — Word-Clocked Out-of-Process Intel HDA Audio Daemon (MIT)
 *
 * Bridges stock QEMU 8.2 `x-pci-proxy-dev` directly to PipeWire-JACK's RT
 * audio callback (serving as the hardware Word Clock with 0 software
 * resampling), with automatic CLOCK_MONOTONIC fallback during host device
 * hot-swap or headless runs so Windows `hdaudio.sys` never stalls.
 */
#define _GNU_SOURCE
#include "nt_hda_core.h"
#include "nt_hda_transport.h"
#include <errno.h>
#include <jack/jack.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_quit = 0;

static void on_sig(int sig) {
    (void)sig;
    g_quit = 1;
}

typedef struct {
    NtHdaCore    *hda;
    int           num_slots;
    int           use_jack;
    char          client_name[64];
    volatile int  jack_alive;
    jack_client_t *jc;
    jack_port_t   *out_l[NT_HDA_MAX_OUT_SLOTS];
    jack_port_t   *out_r[NT_HDA_MAX_OUT_SLOTS];
    jack_port_t   *in_l;
    jack_port_t   *in_r;
    pthread_t     fallback_thr;
    int           fallback_started;
} NtHdaAudioClock;

static int jack_process_cb(jack_nframes_t nframes, void *arg) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)arg;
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
    ac->jack_alive = 0;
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

    /* Auto-connect all slots to physical playback & mic to physical capture */
    const char **phys_out = jack_get_ports(ac->jc, NULL, JACK_DEFAULT_AUDIO_TYPE,
                                           JackPortIsPhysical | JackPortIsInput);
    if (phys_out && phys_out[0]) {
        const char *r_target = phys_out[1] ? phys_out[1] : phys_out[0];
        for (int s = 0; s < ac->num_slots; s++) {
            if (ac->out_l[s]) jack_connect(ac->jc, jack_port_name(ac->out_l[s]), phys_out[0]);
            if (ac->out_r[s]) jack_connect(ac->jc, jack_port_name(ac->out_r[s]), r_target);
        }
    }
    if (phys_out) jack_free(phys_out);

    const char **phys_in = jack_get_ports(ac->jc, NULL, JACK_DEFAULT_AUDIO_TYPE,
                                          JackPortIsPhysical | JackPortIsOutput);
    if (phys_in && phys_in[0]) {
        const char *r_src = phys_in[1] ? phys_in[1] : phys_in[0];
        if (ac->in_l) jack_connect(ac->jc, phys_in[0], jack_port_name(ac->in_l));
        if (ac->in_r) jack_connect(ac->jc, r_src,      jack_port_name(ac->in_r));
    }
    if (phys_in) jack_free(phys_in);

    ac->jack_alive = 1;
    fprintf(stderr, "nt-hda: PipeWire-JACK Word Clock locked (rate=%u Hz, quantum=%u frames, slots=%d)\n",
            (unsigned)jack_get_sample_rate(ac->jc),
            (unsigned)jack_get_buffer_size(ac->jc),
            ac->num_slots);
    return 0;
}

/* Fallback 48 kHz / 256-frame (5.333 ms) Word Clock ticker when JACK is offline/swapping */
static void *fallback_clock_thread(void *arg) {
    NtHdaAudioClock *ac = (NtHdaAudioClock *)arg;
    const uint32_t quantum = 256u;
    const uint64_t period_ns = 5333333ULL; /* 256 / 48000 s */

    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);

    while (!g_quit) {
        next_ts.tv_nsec += (long)period_ns;
        while (next_ts.tv_nsec >= 1000000000L) {
            next_ts.tv_sec  += 1;
            next_ts.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL);
        if (!ac->jack_alive) {
            nt_hda_core_word_clock_tick(ac->hda, NULL, NULL, 0, NULL, NULL, quantum);
        }
    }
    return NULL;
}

static void usage(const char *argv0) {
    fprintf(stderr,
        "Usage: %s [OPTIONS]\n"
        "  --fd <N>            Connect to QEMU x-pci-proxy-dev over inherited socket fd\n"
        "  --qmp <path>        Hot-plug into running QEMU via QMP UNIX socket\n"
        "  --bus <id>          PCI bridge bus id for --qmp hot-plug (e.g. pci.bridge)\n"
        "  --id <id>           PCI device id for --qmp (default: nthda0)\n"
        "  --slots <1..15>     Output DAC/Pin slots (default: 1; use 15 for 14+1 pool)\n"
        "  --backend <mode>    Word clock source: jack (default, PipeWire-JACK) | clock\n"
        "  --name <str>        PipeWire/JACK client name (default: nt-hda)\n",
        argv0);
}

int main(int argc, char **argv) {
    int         sock_fd = -1;
    const char *qmp_path = NULL;
    const char *pci_bus  = NULL;
    const char *dev_id   = "nthda0";
    int         slots    = 1;
    int         use_jack = 1;
    const char *cname    = "nt-hda";

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--fd") == 0 && i + 1 < argc) {
            sock_fd = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--qmp") == 0 && i + 1 < argc) {
            qmp_path = argv[++i];
        } else if (strcmp(argv[i], "--bus") == 0 && i + 1 < argc) {
            pci_bus = argv[++i];
        } else if (strcmp(argv[i], "--id") == 0 && i + 1 < argc) {
            dev_id = argv[++i];
        } else if (strcmp(argv[i], "--slots") == 0 && i + 1 < argc) {
            slots = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--backend") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            if (strcmp(b, "clock") == 0) use_jack = 0;
            else use_jack = 1;
        } else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) {
            cname = argv[++i];
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    if (sock_fd < 0 && !qmp_path) {
        usage(argv[0]);
        return 2;
    }

    signal(SIGINT,  on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    NtHdaCore hda;
    nt_hda_core_init(&hda, slots, NULL, NULL);

    NtHdaMpQemu *tr = NULL;
    if (qmp_path) {
        tr = nt_hda_mpqemu_attach_qmp(&hda, qmp_path, pci_bus, dev_id);
    } else {
        tr = nt_hda_mpqemu_create(&hda, sock_fd);
    }
    if (!tr) {
        nt_hda_core_destroy(&hda);
        return 1;
    }

    /* Wire KVM irqfd callback now that transport exists */
    pthread_mutex_lock(&hda.lock);
    hda.irq_cb     = nt_hda_mpqemu_irq_cb;
    hda.irq_opaque = tr;
    pthread_mutex_unlock(&hda.lock);

    NtHdaAudioClock ac;
    memset(&ac, 0, sizeof(ac));
    ac.hda       = &hda;
    ac.num_slots = hda.num_out_slots;
    ac.use_jack  = use_jack;
    snprintf(ac.client_name, sizeof(ac.client_name), "%s", cname);

    if (use_jack) {
        start_jack_clock(&ac);
    }
    if (pthread_create(&ac.fallback_thr, NULL, fallback_clock_thread, &ac) == 0) {
        ac.fallback_started = 1;
    }

    int rc = nt_hda_mpqemu_serve(tr, &g_quit);
    g_quit = 1;

    if (ac.jc) {
        jack_deactivate(ac.jc);
        jack_client_close(ac.jc);
        ac.jc = NULL;
    }
    if (ac.fallback_started) {
        pthread_join(ac.fallback_thr, NULL);
    }

    fprintf(stderr, "nt-hda: shutdown (verbs=%llu, irqs=%llu, ticks=%llu)\n",
            (unsigned long long)hda.verbs_processed,
            (unsigned long long)hda.irqs_raised,
            (unsigned long long)hda.word_clock_ticks);

    nt_hda_mpqemu_destroy(tr);
    nt_hda_core_destroy(&hda);
    return (rc == 0) ? 0 : 1;
}
