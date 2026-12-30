/*
 * nt_hda_core.h — Transport-Independent Intel HDA Controller & DMA Core
 *
 * Strictly decoupled from PCIe transport (works over QEMU 8.2 x-pci-proxy-dev,
 * future vfio-user-pci, or in-memory unit test harnesses).
 */
#ifndef NT_HDA_CORE_H
#define NT_HDA_CORE_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include "nt_hda_defs.h"
#include "nt_hda_codec.h"

#define NT_HDA_MAX_MEM_REGIONS 16

typedef struct {
    uint64_t gpa;
    uint64_t size;
    uint8_t *hva;
    int      fd;     /* -1 if externally owned (e.g. unit test buffer) */
    size_t   map_len;
    void    *map_base;
} NtHdaMemRegion;

typedef struct {
    NtHdaMemRegion regions[NT_HDA_MAX_MEM_REGIONS];
    int            count;
} NtHdaGuestMem;

typedef void (*NtHdaIrqCallback)(void *opaque, int asserted);
typedef void (*NtHdaStreamStateCallback)(void *opaque, int active_out, int active_in);

typedef struct {
    uint32_t ctl;    /* 24-bit SD_CTL */
    uint8_t  sts;    /* 8-bit SD_STS (BCIS/FIFOE/DESE/FIFORDY) */
    uint32_t lpib;   /* Link Position in Buffer (bytes) */
    uint32_t cbl;    /* Cyclic Buffer Length (bytes) */
    uint16_t lvi;    /* Last Valid Index (0..255) */
    uint16_t fmt;    /* SD_FMT */
    uint32_t bdpl;
    uint32_t bdpu;
    int      is_output;
    /* Cached runtime cursor inside BDL */
    uint32_t bdl_idx;
    uint32_t bdl_off;
    uint64_t frames_transferred;
} NtHdaStream;

typedef struct {
    pthread_mutex_t  lock;
    int              num_out_slots;
    int              num_in_streams;
    int              num_streams;

    NtHdaGuestMem    mem;
    NtHdaCodec       codec;
    NtHdaIrqCallback irq_cb;
    void            *irq_opaque;
    int              irq_asserted;
    NtHdaStreamStateCallback stream_state_cb;
    void                    *stream_state_opaque;

    /* Global controller registers */
    uint32_t gctl;
    uint16_t wakeen;
    uint16_t statests;
    uint16_t gsts;
    uint32_t intctl;
    uint32_t ssync;
    uint64_t start_ns;

    /* CORB */
    uint32_t corblbase;
    uint32_t corbubase;
    uint16_t corbwp;
    uint16_t corbrp;
    uint8_t  corbctl;
    uint8_t  corbsts;

    /* RIRB */
    uint32_t rirblbase;
    uint32_t rirbubase;
    uint16_t rirbwp;
    uint16_t rintcnt;
    uint16_t rirb_resp_cnt;
    uint8_t  rirbctl;
    uint8_t  rirbsts;

    /* Immediate Command */
    uint32_t icoi;
    uint32_t icii;
    uint16_t icis;

    /* DMA Position in Buffer */
    uint32_t dplbase;
    uint32_t dpubase;

    /* Streams: [0 .. num_in_streams-1] = Input, [num_in_streams .. num_streams-1] = Output */
    NtHdaStream streams[NT_HDA_MAX_STREAMS];

    /* Telemetry */
    uint64_t verbs_processed;
    uint64_t irqs_raised;
    uint64_t word_clock_ticks;
} NtHdaCore;

void     nt_hda_core_init(NtHdaCore *hda, int num_out_slots,
                          NtHdaIrqCallback irq_cb, void *irq_opaque);
void     nt_hda_core_destroy(NtHdaCore *hda);
void     nt_hda_core_reset(NtHdaCore *hda);

/* Guest physical memory management */
void     nt_hda_mem_clear(NtHdaCore *hda);
int      nt_hda_mem_add_raw(NtHdaCore *hda, uint64_t gpa, void *hva, uint64_t size);
int      nt_hda_mem_add_fd(NtHdaCore *hda, uint64_t gpa, uint64_t size, int fd, int64_t offset);
void    *nt_hda_gpa_to_hva_locked(const NtHdaCore *hda, uint64_t gpa, size_t len);

/* MMIO register access (offset 0 .. NT_HDA_BAR0_SIZE-1) */
uint64_t nt_hda_core_mmio_read(NtHdaCore *hda, uint32_t offset, unsigned size);
void     nt_hda_core_mmio_write(NtHdaCore *hda, uint32_t offset, uint64_t val, unsigned size);

/* Called when KVM resample eventfd fires (guest EOI'd level-triggered INTx) */
void     nt_hda_core_irq_resample(NtHdaCore *hda);

/*
 * Host Word-Clock Audio Pump:
 * Called from the PipeWire/JACK RT callback (or monotonic fallback timer).
 * Pulls `nframes` stereo float32 samples from every active Output slot whose
 * stream is running, and pushes `nframes` stereo float32 samples into the
 * active Input stream (if running). Zero resampling, zero intermediate ring!
 *
 * out_l[slot] and out_r[slot] may be NULL if that slot is not wired; DMA still
 * advances cleanly so Windows hdaudio.sys never stalls.
 */
void     nt_hda_core_word_clock_tick(NtHdaCore *hda,
                                     float * const *out_l,
                                     float * const *out_r,
                                     int out_count,
                                     const float *in_l,
                                     const float *in_r,
                                     uint32_t nframes);

#endif /* NT_HDA_CORE_H */
