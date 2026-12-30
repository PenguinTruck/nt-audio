/*
 * nt_hda_core.c — Transport-Independent Intel HDA Controller & Zero-Copy BDL DMA Core (MIT)
 */
#define _GNU_SOURCE
#include "nt_hda_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint32_t compute_intsts_locked(const NtHdaCore *hda) {
    uint32_t sts = 0;

    if (((hda->rirbsts & HDA_RIRBSTS_RINTFL) && (hda->rirbctl & HDA_RIRBCTL_RINTCTL)) ||
        ((hda->rirbsts & HDA_RIRBSTS_RIRBOIS) && (hda->rirbctl & HDA_RIRBCTL_OIC)) ||
        ((hda->corbsts & HDA_CORBSTS_CMEI) && (hda->corbctl & HDA_CORBCTL_CMEIE)) ||
        (hda->statests & hda->wakeen)) {
        sts |= HDA_INT_CTRL;
    }

    for (int i = 0; i < hda->num_streams; i++) {
        const NtHdaStream *s = &hda->streams[i];
        int bcis  = (s->sts & HDA_SD_STS_BCIS)  && (s->ctl & HDA_SD_CTL_IOCE);
        int fifoe = (s->sts & HDA_SD_STS_FIFOE) && (s->ctl & HDA_SD_CTL_FEIE);
        int dese  = (s->sts & HDA_SD_STS_DESE)  && (s->ctl & HDA_SD_CTL_DEIE);
        if (bcis || fifoe || dese) {
            sts |= (1u << i);
        }
    }

    /* GIS is set if any enabled interrupt source is active */
    uint32_t masked = sts & hda->intctl & ~HDA_INT_GLOBAL;
    if (masked) {
        sts |= HDA_INT_GLOBAL;
    }
    return sts;
}

static void update_irq_locked(NtHdaCore *hda) {
    uint32_t intsts = compute_intsts_locked(hda);
    int want = ((hda->intctl & HDA_INT_GLOBAL) != 0) && ((intsts & HDA_INT_GLOBAL) != 0);
    if (want && !hda->irq_asserted) {
        hda->irq_asserted = 1;
        hda->irqs_raised++;
        if (hda->irq_cb) hda->irq_cb(hda->irq_opaque, 1);
    } else if (!want && hda->irq_asserted) {
        hda->irq_asserted = 0;
        if (hda->irq_cb) hda->irq_cb(hda->irq_opaque, 0);
    }
}

void nt_hda_core_irq_resample(NtHdaCore *hda) {
    pthread_mutex_lock(&hda->lock);
    /* KVM just deasserted our level-triggered INTx on guest EOI */
    hda->irq_asserted = 0;
    /* Re-assert immediately if interrupt condition is still pending */
    update_irq_locked(hda);
    pthread_mutex_unlock(&hda->lock);
}

void *nt_hda_gpa_to_hva_locked(const NtHdaCore *hda, uint64_t gpa, size_t len) {
    for (int i = 0; i < hda->mem.count; i++) {
        const NtHdaMemRegion *r = &hda->mem.regions[i];
        if (gpa >= r->gpa && (gpa - r->gpa) <= r->size && len <= (r->size - (gpa - r->gpa))) {
            return r->hva + (gpa - r->gpa);
        }
    }
    return NULL;
}

static int guest_read_locked(const NtHdaCore *hda, uint64_t gpa, void *dst, size_t len) {
    size_t done = 0;
    while (done < len) {
        const NtHdaMemRegion *found = NULL;
        for (int i = 0; i < hda->mem.count; i++) {
            const NtHdaMemRegion *r = &hda->mem.regions[i];
            if (gpa + done >= r->gpa && gpa + done < r->gpa + r->size) {
                found = r;
                break;
            }
        }
        if (!found) return -1;
        size_t off = (size_t)((gpa + done) - found->gpa);
        size_t avail = (size_t)(found->size - off);
        size_t chunk = (len - done < avail) ? (len - done) : avail;
        memcpy((uint8_t *)dst + done, found->hva + off, chunk);
        done += chunk;
    }
    return 0;
}

static int guest_write_locked(const NtHdaCore *hda, uint64_t gpa, const void *src, size_t len) {
    size_t done = 0;
    while (done < len) {
        const NtHdaMemRegion *found = NULL;
        for (int i = 0; i < hda->mem.count; i++) {
            const NtHdaMemRegion *r = &hda->mem.regions[i];
            if (gpa + done >= r->gpa && gpa + done < r->gpa + r->size) {
                found = r;
                break;
            }
        }
        if (!found) return -1;
        size_t off = (size_t)((gpa + done) - found->gpa);
        size_t avail = (size_t)(found->size - off);
        size_t chunk = (len - done < avail) ? (len - done) : avail;
        memcpy(found->hva + off, (const uint8_t *)src + done, chunk);
        done += chunk;
    }
    return 0;
}

static void mem_clear_locked(NtHdaCore *hda) {
    for (int i = 0; i < hda->mem.count; i++) {
        NtHdaMemRegion *r = &hda->mem.regions[i];
        if (r->map_base && r->map_base != MAP_FAILED) {
            munmap(r->map_base, r->map_len);
        }
        if (r->fd >= 0) {
            close(r->fd);
        }
    }
    hda->mem.count = 0;
}

void nt_hda_mem_clear(NtHdaCore *hda) {
    pthread_mutex_lock(&hda->lock);
    mem_clear_locked(hda);
    pthread_mutex_unlock(&hda->lock);
}

int nt_hda_mem_add_raw(NtHdaCore *hda, uint64_t gpa, void *hva, uint64_t size) {
    pthread_mutex_lock(&hda->lock);
    if (hda->mem.count >= NT_HDA_MAX_MEM_REGIONS) {
        pthread_mutex_unlock(&hda->lock);
        return -1;
    }
    NtHdaMemRegion *r = &hda->mem.regions[hda->mem.count++];
    r->gpa      = gpa;
    r->size     = size;
    r->hva      = (uint8_t *)hva;
    r->fd       = -1;
    r->map_base = NULL;
    r->map_len  = 0;
    pthread_mutex_unlock(&hda->lock);
    return 0;
}

int nt_hda_mem_add_fd(NtHdaCore *hda, uint64_t gpa, uint64_t size, int fd, int64_t offset) {
    long pagesz = sysconf(_SC_PAGESIZE);
    if (pagesz <= 0) pagesz = 4096;
    off_t page_off = (off_t)(offset & ~((int64_t)pagesz - 1));
    size_t delta   = (size_t)(offset - page_off);
    size_t map_len = (size_t)size + delta;

    void *base = mmap(NULL, map_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, page_off);
    if (base == MAP_FAILED) {
        return -1;
    }

    pthread_mutex_lock(&hda->lock);
    if (hda->mem.count >= NT_HDA_MAX_MEM_REGIONS) {
        pthread_mutex_unlock(&hda->lock);
        munmap(base, map_len);
        return -1;
    }
    NtHdaMemRegion *r = &hda->mem.regions[hda->mem.count++];
    r->gpa      = gpa;
    r->size     = size;
    r->hva      = (uint8_t *)base + delta;
    r->fd       = fd;
    r->map_base = base;
    r->map_len  = map_len;
    pthread_mutex_unlock(&hda->lock);
    return 0;
}

static void reset_locked(NtHdaCore *hda) {
    hda->gctl          = 0;
    hda->wakeen        = 0;
    hda->statests      = 0;
    hda->gsts          = 0;
    hda->intctl        = 0;
    hda->ssync         = 0;
    hda->start_ns      = mono_ns();
    hda->corblbase     = 0;
    hda->corbubase     = 0;
    hda->corbwp        = 0;
    hda->corbrp        = 0;
    hda->corbctl       = 0;
    hda->corbsts       = 0;
    hda->rirblbase     = 0;
    hda->rirbubase     = 0;
    hda->rirbwp        = 0;
    hda->rintcnt       = 0;
    hda->rirb_resp_cnt = 0;
    hda->rirbctl       = 0;
    hda->rirbsts       = 0;
    hda->icoi          = 0;
    hda->icii          = 0;
    hda->icis          = 0;
    hda->dplbase       = 0;
    hda->dpubase       = 0;
    hda->irq_asserted  = 0;

    for (int i = 0; i < hda->num_streams; i++) {
        memset(&hda->streams[i], 0, sizeof(hda->streams[i]));
        hda->streams[i].is_output = (i >= hda->num_in_streams);
        hda->streams[i].sts = HDA_SD_STS_FIFORDY;
    }

    nt_hda_codec_reset(&hda->codec);
}

void nt_hda_core_init(NtHdaCore *hda, int num_out_slots,
                      NtHdaIrqCallback irq_cb, void *irq_opaque) {
    if (num_out_slots < 1) num_out_slots = 1;
    if (num_out_slots > NT_HDA_MAX_OUT_SLOTS) num_out_slots = NT_HDA_MAX_OUT_SLOTS;
    memset(hda, 0, sizeof(*hda));
    {
        pthread_mutexattr_t mattr;
        if (pthread_mutexattr_init(&mattr) == 0) {
            pthread_mutexattr_setprotocol(&mattr, PTHREAD_PRIO_INHERIT);
            if (pthread_mutex_init(&hda->lock, &mattr) != 0) {
                pthread_mutex_init(&hda->lock, NULL);
            }
            pthread_mutexattr_destroy(&mattr);
        } else {
            pthread_mutex_init(&hda->lock, NULL);
        }
    }
    hda->num_in_streams = NT_HDA_MAX_IN_STREAMS;
    hda->num_out_slots  = num_out_slots;
    hda->num_streams    = hda->num_in_streams + hda->num_out_slots;
    hda->irq_cb         = irq_cb;
    hda->irq_opaque     = irq_opaque;
    nt_hda_codec_init(&hda->codec, num_out_slots);
    reset_locked(hda);
}

void nt_hda_core_destroy(NtHdaCore *hda) {
    pthread_mutex_lock(&hda->lock);
    mem_clear_locked(hda);
    pthread_mutex_unlock(&hda->lock);
    pthread_mutex_destroy(&hda->lock);
}

void nt_hda_core_reset(NtHdaCore *hda) {
    pthread_mutex_lock(&hda->lock);
    reset_locked(hda);
    pthread_mutex_unlock(&hda->lock);
}

/* Dispatch a single 32-bit HDA codec command (CAD[31:28], NID[27:20], Verb+Data[19:0]) */
static int dispatch_verb_locked(NtHdaCore *hda, uint32_t cmd, uint32_t *resp_out) {
    uint8_t  cad  = (uint8_t)((cmd >> 28) & 0xFu);
    uint8_t  nid  = (uint8_t)((cmd >> 20) & 0xFFu);
    uint32_t verb = cmd & 0xFFFFFu;

    if (cad != 0) {
        return 0; /* Only Codec 0 is populated */
    }
    *resp_out = nt_hda_codec_verb(&hda->codec, nid, verb);
    hda->verbs_processed++;
    return 1;
}

static void push_rirb_locked(NtHdaCore *hda, uint32_t resp, uint32_t resp_ex) {
    if (!(hda->rirbctl & HDA_RIRBCTL_RUN)) return;
    uint64_t rirb_base = ((uint64_t)hda->rirbubase << 32) | (hda->rirblbase & ~0x7Fu);
    uint16_t next_wp   = (uint16_t)((hda->rirbwp + 1u) & (NT_HDA_RIRB_ENTRIES - 1u));
    uint32_t entry[2]  = { resp, resp_ex };

    if (guest_write_locked(hda, rirb_base + (uint64_t)next_wp * 8u, entry, 8u) == 0) {
        hda->rirbwp = next_wp;
        hda->rirb_resp_cnt++;
        uint16_t limit = (hda->rintcnt & 0xFFu);
        if (limit == 0) limit = 256;
        if (hda->rirb_resp_cnt >= limit) {
            hda->rirb_resp_cnt = 0;
            hda->rirbsts |= HDA_RIRBSTS_RINTFL;
        }
    }
}

static void run_corb_locked(NtHdaCore *hda) {
    if (!(hda->corbctl & HDA_CORBCTL_RUN)) return;
    uint64_t corb_base = ((uint64_t)hda->corblbase & ~0x7Fu) | ((uint64_t)hda->corbubase << 32);
    int sent_any = 0;

    while ((hda->corbrp & 0xFFu) != (hda->corbwp & 0xFFu)) {
        uint16_t next_rp = (uint16_t)((hda->corbrp + 1u) & (NT_HDA_CORB_ENTRIES - 1u));
        uint32_t cmd = 0;
        if (guest_read_locked(hda, corb_base + (uint64_t)next_rp * 4u, &cmd, 4u) != 0) {
            hda->corbsts |= HDA_CORBSTS_CMEI;
            break;
        }
        hda->corbrp = next_rp;
        uint32_t resp = 0;
        if (dispatch_verb_locked(hda, cmd, &resp)) {
            push_rirb_locked(hda, resp, 0 /* CAD 0, solicited */);
            sent_any = 1;
        }
    }

    /* Flush RINTFL if responses were written and RINTCNT == 0 or pending */
    if (sent_any && hda->rirb_resp_cnt > 0) {
        hda->rirb_resp_cnt = 0;
        hda->rirbsts |= HDA_RIRBSTS_RINTFL;
    }
    update_irq_locked(hda);
}

static void update_dpl_locked(const NtHdaCore *hda, int stream_idx) {
    if (!(hda->dplbase & 1u)) return;
    uint64_t dp_base = ((uint64_t)hda->dpubase << 32) | (hda->dplbase & ~0x7Fu);
    uint32_t pos = hda->streams[stream_idx].lpib;
    guest_write_locked(hda, dp_base + (uint64_t)stream_idx * 8u, &pos, 4u);
}

/* Read a single byte at MMIO offset `off` (supports arbitrary 1/2/4-byte aligned/unaligned accesses) */
static uint8_t read_byte_locked(NtHdaCore *hda, uint32_t off) {
    uint32_t reg = 0;
    uint32_t shift = 0;

    /* Intel HDA 1.0a Section 3.3.37: 0x2000 alias page (read-only WALCLK & SDnLPIB for WaveRT!) */
    if (off >= 0x2000u && off < 0x3000u) {
        uint32_t aliased = off - 0x2000u;
        if (aliased >= HDA_REG_WALCLK && aliased < HDA_REG_WALCLK + 4u) {
            off = aliased;
        } else if (aliased >= HDA_REG_SD_BASE) {
            uint32_t soff = (aliased - HDA_REG_SD_BASE) % HDA_REG_SD_STRIDE;
            if (soff >= HDA_SD_LPIB && soff < HDA_SD_LPIB + 4u) {
                off = aliased;
            } else {
                return 0;
            }
        } else {
            return 0;
        }
    }

    if (off >= HDA_REG_SD_BASE) {
        uint32_t rel = off - HDA_REG_SD_BASE;
        int idx = (int)(rel / HDA_REG_SD_STRIDE);
        uint32_t soff = rel % HDA_REG_SD_STRIDE;
        if (idx < 0 || idx >= hda->num_streams) return 0;
        const NtHdaStream *s = &hda->streams[idx];
        switch (soff) {
        case 0x00: return (uint8_t)(s->ctl & 0xFFu);
        case 0x01: return (uint8_t)((s->ctl >> 8) & 0xFFu);
        case 0x02: return (uint8_t)((s->ctl >> 16) & 0xFFu);
        case 0x03: return (uint8_t)((s->sts & ~HDA_SD_STS_FIFORDY)
                                  | ((s->ctl & HDA_SD_CTL_RUN) ? HDA_SD_STS_FIFORDY : 0u));
        case 0x04: case 0x05: case 0x06: case 0x07:
            return (uint8_t)((s->lpib >> ((soff - 0x04) * 8)) & 0xFFu);
        case 0x08: case 0x09: case 0x0A: case 0x0B:
            return (uint8_t)((s->cbl >> ((soff - 0x08) * 8)) & 0xFFu);
        case 0x0C: return (uint8_t)(s->lvi & 0xFFu);
        case 0x0D: return (uint8_t)((s->lvi >> 8) & 0xFFu);
        case 0x0E: return 0x20u; /* FIFOW = 32 bytes */
        case 0x0F: return 0x00u;
        case 0x10: return 0x00u; /* FIFOS = 256 bytes (0x0100) */
        case 0x11: return 0x01u;
        case 0x12: return (uint8_t)(s->fmt & 0xFFu);
        case 0x13: return (uint8_t)((s->fmt >> 8) & 0xFFu);
        case 0x18: case 0x19: case 0x1A: case 0x1B:
            return (uint8_t)((s->bdpl >> ((soff - 0x18) * 8)) & 0xFFu);
        case 0x1C: case 0x1D: case 0x1E: case 0x1F:
            return (uint8_t)((s->bdpu >> ((soff - 0x1C) * 8)) & 0xFFu);
        default: return 0;
        }
    }

    switch (off & ~3u) {
    case 0x00: {
        uint16_t gcap = (uint16_t)(((uint16_t)hda->num_out_slots << 12)
                      | ((uint16_t)hda->num_in_streams << 8)
                      | 1u); /* 64OK = 1 */
        reg = (uint32_t)gcap | (0x00u << 16) | (0x01u << 24); /* VMIN=0, VMAJ=1 */
        break;
    }
    case 0x04: reg = 0x001D003Cu; break; /* OUTPAY=0x3C, INPAY=0x1D */
    case 0x08: reg = hda->gctl; break;
    case 0x0C: reg = (uint32_t)hda->wakeen | ((uint32_t)hda->statests << 16); break;
    case 0x10: reg = (uint32_t)hda->gsts; break;
    case 0x18: reg = 0x001D003Cu; break;
    case 0x20: reg = hda->intctl; break;
    case 0x24: reg = compute_intsts_locked(hda); break;
    case 0x30: {
        /* 24 MHz Wall Clock Counter */
        uint64_t dt_ns = mono_ns() - hda->start_ns;
        reg = (uint32_t)((dt_ns * 24ULL) / 1000ULL);
        break;
    }
    case 0x38: reg = hda->ssync; break;
    case 0x40: reg = hda->corblbase; break;
    case 0x44: reg = hda->corbubase; break;
    case 0x48: reg = (uint32_t)hda->corbwp | ((uint32_t)hda->corbrp << 16); break;
    case 0x4C: reg = (uint32_t)hda->corbctl | ((uint32_t)hda->corbsts << 8) | (0x42u << 16); break;
    case 0x50: reg = hda->rirblbase; break;
    case 0x54: reg = hda->rirbubase; break;
    case 0x58: reg = (uint32_t)hda->rirbwp | ((uint32_t)hda->rintcnt << 16); break;
    case 0x5C: reg = (uint32_t)hda->rirbctl | ((uint32_t)hda->rirbsts << 8) | (0x42u << 16); break;
    case 0x60: reg = hda->icoi; break;
    case 0x64: reg = hda->icii; break;
    case 0x68: reg = hda->icis; break;
    case 0x70: reg = hda->dplbase; break;
    case 0x74: reg = hda->dpubase; break;
    default:   reg = 0; break;
    }
    shift = (off & 3u) * 8u;
    return (uint8_t)((reg >> shift) & 0xFFu);
}

uint64_t nt_hda_core_mmio_read(NtHdaCore *hda, uint32_t offset, unsigned size) {
    if (size > 8) size = 8;
    pthread_mutex_lock(&hda->lock);
    uint64_t out = 0;
    for (unsigned i = 0; i < size; i++) {
        uint8_t b = read_byte_locked(hda, offset + i);
        out |= ((uint64_t)b << (i * 8u));
    }
    pthread_mutex_unlock(&hda->lock);
    return out;
}

static void write_reg32_masked(uint32_t *dst, uint32_t byte_off, uint8_t val) {
    uint32_t shift = byte_off * 8u;
    *dst = (*dst & ~(0xFFu << shift)) | ((uint32_t)val << shift);
}

static void write_reg16_masked(uint16_t *dst, uint32_t byte_off, uint8_t val) {
    uint32_t shift = byte_off * 8u;
    *dst = (uint16_t)((*dst & ~(0xFFu << shift)) | ((uint16_t)val << shift));
}

void nt_hda_core_mmio_write(NtHdaCore *hda, uint32_t offset, uint64_t val, unsigned size) {
    if (size > 8) size = 8;
    pthread_mutex_lock(&hda->lock);

    int trigger_corb = 0;
    int trigger_imm  = 0;
    int stream_state_changed = 0;

    for (unsigned i = 0; i < size; i++) {
        uint32_t off = offset + i;
        uint8_t  b   = (uint8_t)((val >> (i * 8u)) & 0xFFu);

        if (off >= HDA_REG_SD_BASE) {
            uint32_t rel = off - HDA_REG_SD_BASE;
            int idx = (int)(rel / HDA_REG_SD_STRIDE);
            uint32_t soff = rel % HDA_REG_SD_STRIDE;
            if (idx < 0 || idx >= hda->num_streams) continue;
            NtHdaStream *s = &hda->streams[idx];

            switch (soff) {
            case 0x00: {
                uint32_t old_ctl = s->ctl;
                s->ctl = (s->ctl & ~0xFFu) | (b & 0x1Fu);
                if (b & HDA_SD_CTL_SRST) {
                    /* Entering stream reset: zero stream state, keep SRST=1 so guest sees ACK */
                    if (old_ctl & HDA_SD_CTL_RUN) stream_state_changed = 1;
                    s->ctl     = HDA_SD_CTL_SRST;
                    s->sts     = HDA_SD_STS_FIFORDY;
                    s->lpib    = 0;
                    s->bdl_idx = 0;
                    s->bdl_off = 0;
                } else if ((old_ctl & HDA_SD_CTL_RUN) == 0 && (s->ctl & HDA_SD_CTL_RUN)) {
                    /* Stream starting fresh */
                    stream_state_changed = 1;
                    s->sts |= HDA_SD_STS_FIFORDY;
                    if (s->lpib >= s->cbl) {
                        s->lpib = 0;
                        s->bdl_idx = 0;
                        s->bdl_off = 0;
                    }
                    fprintf(stderr, "nt-hda: stream[%d] (%s) START cbl=%u lvi=%u fmt=0x%04x bdpl=0x%08x\n",
                            idx, s->is_output ? "OUT" : "IN", s->cbl, s->lvi, s->fmt, s->bdpl);
                } else if ((old_ctl & HDA_SD_CTL_RUN) != 0 && (s->ctl & HDA_SD_CTL_RUN) == 0) {
                    stream_state_changed = 1;
                    fprintf(stderr, "nt-hda: stream[%d] (%s) STOP lpib=%u frames=%llu\n",
                            idx, s->is_output ? "OUT" : "IN", s->lpib,
                            (unsigned long long)s->frames_transferred);
                }
                break;
            }
            case 0x01:
                s->ctl = (s->ctl & ~0xFF00u) | ((uint32_t)b << 8);
                break;
            case 0x02:
                s->ctl = (s->ctl & ~0xFF0000u) | ((uint32_t)b << 16);
                break;
            case 0x03:
                /* RW1C for bits 4:2 (DESE, FIFOE, BCIS); bit 5 (FIFORDY) is RO */
                s->sts &= (uint8_t)~(b & (HDA_SD_STS_BCIS | HDA_SD_STS_FIFOE | HDA_SD_STS_DESE));
                break;
            case 0x08: case 0x09: case 0x0A: case 0x0B:
                write_reg32_masked(&s->cbl, soff - 0x08, b);
                break;
            case 0x0C: case 0x0D:
                write_reg16_masked(&s->lvi, soff - 0x0C, b);
                s->lvi &= 0xFFu;
                break;
            case 0x12: case 0x13:
                write_reg16_masked(&s->fmt, soff - 0x12, b);
                break;
            case 0x18: case 0x19: case 0x1A: case 0x1B:
                write_reg32_masked(&s->bdpl, soff - 0x18, b);
                break;
            case 0x1C: case 0x1D: case 0x1E: case 0x1F:
                write_reg32_masked(&s->bdpu, soff - 0x1C, b);
                break;
            default:
                break;
            }
            continue;
        }

        switch (off) {
        case 0x08: {
            uint32_t old_crst = hda->gctl & HDA_GCTL_CRST;
            write_reg32_masked(&hda->gctl, 0, b);
            uint32_t new_crst = hda->gctl & HDA_GCTL_CRST;
            if (old_crst && !new_crst) {
                /* Entering controller reset */
                reset_locked(hda);
                stream_state_changed = 1;
            } else if (!old_crst && new_crst) {
                /* Leaving controller reset -> Codec 0 present! */
                hda->statests = 0x0001u;
            }
            break;
        }
        case 0x09: case 0x0A: case 0x0B:
            write_reg32_masked(&hda->gctl, off - 0x08, b);
            break;
        case 0x0C: case 0x0D:
            write_reg16_masked(&hda->wakeen, off - 0x0C, b);
            break;
        case 0x0E:
            hda->statests &= (uint16_t)~b; /* RW1C */
            break;
        case 0x0F:
            hda->statests &= (uint16_t)~((uint16_t)b << 8);
            break;
        case 0x10:
            hda->gsts &= (uint16_t)~b; /* RW1C */
            break;
        case 0x20: case 0x21: case 0x22: case 0x23:
            write_reg32_masked(&hda->intctl, off - 0x20, b);
            break;
        case 0x38: case 0x39: case 0x3A: case 0x3B:
            write_reg32_masked(&hda->ssync, off - 0x38, b);
            break;
        case 0x40: case 0x41: case 0x42: case 0x43:
            write_reg32_masked(&hda->corblbase, off - 0x40, b);
            break;
        case 0x44: case 0x45: case 0x46: case 0x47:
            write_reg32_masked(&hda->corbubase, off - 0x44, b);
            break;
        case 0x48:
            hda->corbwp = b;
            trigger_corb = 1;
            break;
        case 0x4A:
            /* CORBRP low byte is RO */
            break;
        case 0x4B:
            if (b & 0x80u) {
                /* CORBRPRST = 1: reset RP to 0 and reflect bit 15 until guest clears it */
                hda->corbrp = HDA_CORBRP_RST;
            } else {
                hda->corbrp &= (uint16_t)~HDA_CORBRP_RST;
            }
            break;
        case 0x4C:
            hda->corbctl = b & (HDA_CORBCTL_CMEIE | HDA_CORBCTL_RUN);
            if (hda->corbctl & HDA_CORBCTL_RUN) trigger_corb = 1;
            break;
        case 0x4D:
            hda->corbsts &= (uint8_t)~(b & HDA_CORBSTS_CMEI);
            break;
        case 0x50: case 0x51: case 0x52: case 0x53:
            write_reg32_masked(&hda->rirblbase, off - 0x50, b);
            break;
        case 0x54: case 0x55: case 0x56: case 0x57:
            write_reg32_masked(&hda->rirbubase, off - 0x54, b);
            break;
        case 0x59:
            if (b & 0x80u) {
                hda->rirbwp = 0; /* RIRBWPRST resets WP to 0 (self-clearing) */
            }
            break;
        case 0x5A:
            hda->rintcnt = b;
            break;
        case 0x5C:
            hda->rirbctl = b & (HDA_RIRBCTL_RINTCTL | HDA_RIRBCTL_RUN | HDA_RIRBCTL_OIC);
            break;
        case 0x5D:
            hda->rirbsts &= (uint8_t)~(b & (HDA_RIRBSTS_RINTFL | HDA_RIRBSTS_RIRBOIS));
            break;
        case 0x60: case 0x61: case 0x62: case 0x63:
            write_reg32_masked(&hda->icoi, off - 0x60, b);
            break;
        case 0x68:
            if (b & HDA_ICIS_IRV) hda->icis &= (uint16_t)~HDA_ICIS_IRV; /* RW1C */
            if (b & HDA_ICIS_ICB) trigger_imm = 1;
            break;
        case 0x70: case 0x71: case 0x72: case 0x73:
            write_reg32_masked(&hda->dplbase, off - 0x70, b);
            break;
        case 0x74: case 0x75: case 0x76: case 0x77:
            write_reg32_masked(&hda->dpubase, off - 0x74, b);
            break;
        default:
            break;
        }
    }

    if (trigger_imm) {
        uint32_t resp = 0;
        if (dispatch_verb_locked(hda, hda->icoi, &resp)) {
            hda->icii = resp;
            hda->icis = HDA_ICIS_IRV; /* ICB cleared, IRV set */
        } else {
            hda->icis &= (uint16_t)~HDA_ICIS_ICB;
        }
    }
    if (trigger_corb) {
        run_corb_locked(hda);
    }

    update_irq_locked(hda);
    NtHdaStreamStateCallback st_cb = NULL;
    void *st_opaque = NULL;
    int act_out = 0, act_in = 0;
    if (stream_state_changed && hda->stream_state_cb) {
        st_cb     = hda->stream_state_cb;
        st_opaque = hda->stream_state_opaque;
        for (int k = 0; k < hda->num_streams; k++) {
            if (hda->streams[k].ctl & HDA_SD_CTL_RUN) {
                if (hda->streams[k].is_output) act_out++;
                else act_in++;
            }
        }
    }
    pthread_mutex_unlock(&hda->lock);

    if (st_cb) {
        st_cb(st_opaque, act_out, act_in);
    }
}

/* Decode HDA SD_FMT -> bytes per sample container & channel count */
static void decode_fmt(uint16_t fmt, uint32_t *bytes_per_sample, uint32_t *channels, uint32_t *bits_code) {
    uint32_t bc = (fmt >> HDA_FMT_BITS_SHIFT) & HDA_FMT_BITS_MASK;
    *bits_code = bc;
    *channels  = (fmt & HDA_FMT_CHAN_MASK) + 1u;
    switch (bc) {
    case HDA_FMT_BITS_8:  *bytes_per_sample = 1u; break;
    case HDA_FMT_BITS_16: *bytes_per_sample = 2u; break;
    case HDA_FMT_BITS_20:
    case HDA_FMT_BITS_24:
    case HDA_FMT_BITS_32: *bytes_per_sample = 4u; break;
    default:              *bytes_per_sample = 2u; break;
    }
}

/* Transfer `nbytes` between Guest BDL cyclic ring and `buf` (is_read=1: Guest->Host, 0: Host->Guest) */
static int bdl_transfer_locked(NtHdaCore *hda, int stream_idx, uint8_t *buf, uint32_t nbytes, int is_read) {
    NtHdaStream *s = &hda->streams[stream_idx];
    if (s->cbl == 0 || nbytes == 0) return 0;

    uint64_t bdl_base = ((uint64_t)s->bdpu << 32) | (s->bdpl & ~0x7Fu);
    uint32_t n_entries = (uint32_t)s->lvi + 1u;
    if (n_entries == 0 || n_entries > 256) return -1;

    uint32_t done = 0;
    int hit_ioc = 0;
    int guard = 0;

    while (done < nbytes && guard++ < 512) {
        if (s->bdl_idx >= n_entries) {
            s->bdl_idx = 0;
            s->bdl_off = 0;
        }
        HdaBdlEntry ent;
        if (guest_read_locked(hda, bdl_base + (uint64_t)s->bdl_idx * sizeof(HdaBdlEntry),
                              &ent, sizeof(ent)) != 0) {
            s->sts |= HDA_SD_STS_DESE;
            return -1;
        }
        if (ent.length == 0) {
            s->bdl_idx = (s->bdl_idx + 1u) % n_entries;
            s->bdl_off = 0;
            continue;
        }
        if (s->bdl_off >= ent.length) {
            s->bdl_off = 0;
            s->bdl_idx = (s->bdl_idx + 1u) % n_entries;
            continue;
        }

        uint32_t avail = ent.length - s->bdl_off;
        uint32_t chunk = (nbytes - done < avail) ? (nbytes - done) : avail;

        if (buf) {
            int rc = is_read
                ? guest_read_locked(hda, ent.addr + s->bdl_off, buf + done, chunk)
                : guest_write_locked(hda, ent.addr + s->bdl_off, buf + done, chunk);
            if (rc != 0) {
                s->sts |= HDA_SD_STS_FIFOE;
                return -1;
            }
        }

        done       += chunk;
        s->bdl_off += chunk;
        s->lpib     = (s->lpib + chunk) % s->cbl;

        if (s->bdl_off >= ent.length) {
            if (ent.ioc & 1u) hit_ioc = 1;
            s->bdl_off = 0;
            s->bdl_idx = (s->bdl_idx + 1u) % n_entries;
        }
    }

    update_dpl_locked(hda, stream_idx);
    if (hit_ioc) {
        s->sts |= HDA_SD_STS_BCIS;
    }
    return 0;
}

static void convert_pcm_to_float_stereo(const uint8_t *raw, uint32_t nframes,
                                        uint32_t bps, uint32_t ch, uint32_t bits_code,
                                        float gl, float gr, float *out_l, float *out_r) {
    uint32_t frame_bytes = bps * ch;
    for (uint32_t f = 0; f < nframes; f++) {
        const uint8_t *p = raw + f * frame_bytes;
        float fl = 0.0f, fr = 0.0f;
        if (bps == 2u) {
            int16_t sl, sr;
            memcpy(&sl, p, 2);
            if (ch >= 2u) memcpy(&sr, p + 2, 2); else sr = sl;
            fl = (float)sl * (1.0f / 32768.0f);
            fr = (float)sr * (1.0f / 32768.0f);
        } else if (bps == 4u) {
            int32_t sl, sr;
            memcpy(&sl, p, 4);
            if (ch >= 2u) memcpy(&sr, p + 4, 4); else sr = sl;
            if (bits_code == HDA_FMT_BITS_24) {
                /* HDA 24-bit in 32-bit container: sign-extend 24-bit or MSB-aligned */
                if ((sl & 0xFF) == 0 && (sl & 0xFF000000) != 0) {
                    fl = (float)sl * (1.0f / 2147483648.0f);
                    fr = (float)sr * (1.0f / 2147483648.0f);
                } else {
                    int32_t s24l = (sl << 8) >> 8;
                    int32_t s24r = (sr << 8) >> 8;
                    fl = (float)s24l * (1.0f / 8388608.0f);
                    fr = (float)s24r * (1.0f / 8388608.0f);
                }
            } else {
                fl = (float)sl * (1.0f / 2147483648.0f);
                fr = (float)sr * (1.0f / 2147483648.0f);
            }
        } else if (bps == 1u) {
            int8_t sl = (int8_t)p[0];
            int8_t sr = (ch >= 2u) ? (int8_t)p[1] : sl;
            fl = (float)sl * (1.0f / 128.0f);
            fr = (float)sr * (1.0f / 128.0f);
        }
        if (out_l) out_l[f] = fl * gl;
        if (out_r) out_r[f] = fr * gr;
    }
}

static void convert_float_stereo_to_pcm(const float *in_l, const float *in_r,
                                        uint32_t nframes, uint32_t bps, uint32_t ch,
                                        uint32_t bits_code, float gl, float gr, uint8_t *raw) {
    uint32_t frame_bytes = bps * ch;
    memset(raw, 0, (size_t)nframes * frame_bytes);
    for (uint32_t f = 0; f < nframes; f++) {
        float fl = (in_l ? in_l[f] : 0.0f) * gl;
        float fr = (in_r ? in_r[f] : fl) * gr;
        if (fl > 1.0f) fl = 1.0f; else if (fl < -1.0f) fl = -1.0f;
        if (fr > 1.0f) fr = 1.0f; else if (fr < -1.0f) fr = -1.0f;
        uint8_t *p = raw + f * frame_bytes;
        if (bps == 2u) {
            int16_t sl = (int16_t)lrintf(fl * 32767.0f);
            int16_t sr = (int16_t)lrintf(fr * 32767.0f);
            memcpy(p, &sl, 2);
            if (ch >= 2u) memcpy(p + 2, &sr, 2);
        } else if (bps == 4u) {
            int32_t sl, sr;
            if (bits_code == HDA_FMT_BITS_24) {
                sl = (int32_t)lrintf(fl * 8388607.0f) & 0x00FFFFFF;
                sr = (int32_t)lrintf(fr * 8388607.0f) & 0x00FFFFFF;
            } else {
                sl = (int32_t)lrintf(fl * 2147483647.0f);
                sr = (int32_t)lrintf(fr * 2147483647.0f);
            }
            memcpy(p, &sl, 4);
            if (ch >= 2u) memcpy(p + 4, &sr, 4);
        }
    }
}

void nt_hda_core_word_clock_tick(NtHdaCore *hda,
                                 float * const *out_l,
                                 float * const *out_r,
                                 int out_count,
                                 const float *in_l,
                                 const float *in_r,
                                 uint32_t nframes) {
    /* Zero host output buffers by default */
    for (int s = 0; s < out_count; s++) {
        if (out_l && out_l[s]) memset(out_l[s], 0, nframes * sizeof(float));
        if (out_r && out_r[s]) memset(out_r[s], 0, nframes * sizeof(float));
    }
    if (nframes == 0 || nframes > 4096) return;

    /* Stack scratch for up to 4096 frames * 8ch * 4B = 128 KB; keep typical quantum 128..512 fast */
    uint8_t stack_buf[4096 * 8]; /* 32 KB fits 4096 stereo 32-bit frames */

    pthread_mutex_lock(&hda->lock);
    hda->word_clock_ticks++;

    if (!(hda->gctl & HDA_GCTL_CRST)) {
        pthread_mutex_unlock(&hda->lock);
        return;
    }

    /* Pump all running Output Streams */
    for (int idx = hda->num_in_streams; idx < hda->num_streams; idx++) {
        NtHdaStream *st = &hda->streams[idx];
        if (!(st->ctl & HDA_SD_CTL_RUN) || (st->ctl & HDA_SD_CTL_SRST) ||
            (hda->ssync & (1u << idx)) || st->cbl == 0) {
            continue;
        }
        uint8_t tag = (uint8_t)((st->ctl & HDA_SD_CTL_STRM_MASK) >> HDA_SD_CTL_STRM_SHIFT);
        uint32_t bps = 2, ch = 2, bc = HDA_FMT_BITS_16;
        decode_fmt(st->fmt, &bps, &ch, &bc);
        uint32_t nbytes = nframes * bps * ch;

        uint8_t *raw = (nbytes <= sizeof(stack_buf)) ? stack_buf : NULL;
        if (bdl_transfer_locked(hda, idx, raw, nbytes, 1) == 0 && raw) {
            st->frames_transferred += nframes;
            /* Route this stream's audio to every DAC bound to `tag` */
            for (int slot = 0; slot < hda->codec.num_out_slots; slot++) {
                const NtHdaOutSlot *os = &hda->codec.out[slot];
                if (tag == 0 || os->stream_tag != tag) continue;
                if (slot < out_count && (out_l || out_r)) {
                    float gl = nt_hda_amp_to_linear(os->gain_l, os->mute_l);
                    float gr = nt_hda_amp_to_linear(os->gain_r, os->mute_r);
                    convert_pcm_to_float_stereo(raw, nframes, bps, ch, bc, gl, gr,
                                                out_l ? out_l[slot] : NULL,
                                                out_r ? out_r[slot] : NULL);
                }
            }
        }
    }

    /* Pump running Input Stream(s) */
    for (int idx = 0; idx < hda->num_in_streams; idx++) {
        NtHdaStream *st = &hda->streams[idx];
        if (!(st->ctl & HDA_SD_CTL_RUN) || (st->ctl & HDA_SD_CTL_SRST) ||
            (hda->ssync & (1u << idx)) || st->cbl == 0) {
            continue;
        }
        uint32_t bps = 2, ch = 2, bc = HDA_FMT_BITS_16;
        decode_fmt(st->fmt, &bps, &ch, &bc);
        uint32_t nbytes = nframes * bps * ch;
        uint8_t *raw = (nbytes <= sizeof(stack_buf)) ? stack_buf : NULL;
        if (raw) {
            float gl = nt_hda_amp_to_linear(hda->codec.in.gain_l, hda->codec.in.mute_l);
            float gr = nt_hda_amp_to_linear(hda->codec.in.gain_r, hda->codec.in.mute_r);
            convert_float_stereo_to_pcm(in_l, in_r, nframes, bps, ch, bc, gl, gr, raw);
            if (bdl_transfer_locked(hda, idx, raw, nbytes, 0) == 0) {
                st->frames_transferred += nframes;
            }
        }
    }

    update_irq_locked(hda);
    pthread_mutex_unlock(&hda->lock);
}
