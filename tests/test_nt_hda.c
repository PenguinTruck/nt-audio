/*
 * test_nt_hda.c — Comprehensive C unit & loopback tests for nt-hda (MIT)
 */
#define _GNU_SOURCE
#include "nt_hda_core.h"
#include "nt_hda_transport.h"
#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static int g_irq_count = 0;
static int g_irq_level = 0;

static void test_irq_cb(void *opaque, int asserted) {
    (void)opaque;
    g_irq_level = asserted;
    if (asserted) g_irq_count++;
}

static uint32_t make_verb(uint8_t cad, uint8_t nid, uint32_t verb12, uint8_t data8) {
    return ((uint32_t)(cad & 0xFu) << 28)
         | ((uint32_t)nid << 20)
         | ((verb12 & 0xFFFu) << 8)
         | data8;
}

static uint32_t make_verb4(uint8_t cad, uint8_t nid, uint32_t verb4, uint16_t data16) {
    return ((uint32_t)(cad & 0xFu) << 28)
         | ((uint32_t)nid << 20)
         | ((verb4 & 0xFu) << 16)
         | data16;
}

static void test_reset_and_gcap(void) {
    NtHdaCore hda;
    g_irq_count = g_irq_level = 0;
    nt_hda_core_init(&hda, 15, test_irq_cb, NULL);

    /* GCAP: 15 OSS, 1 ISS, 64OK=1 */
    uint16_t gcap = (uint16_t)nt_hda_core_mmio_read(&hda, HDA_REG_GCAP, 2);
    assert(((gcap >> 12) & 0xF) == 15);
    assert(((gcap >> 8) & 0xF) == 1);
    assert((gcap & 1) == 1);

    /* Before CRST=1, STATESTS is 0 */
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_STATESTS, 2) == 0);

    /* Set GCTL.CRST=1 -> Codec 0 present */
    nt_hda_core_mmio_write(&hda, HDA_REG_GCTL, HDA_GCTL_CRST, 4);
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_GCTL, 4) == HDA_GCTL_CRST);
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_STATESTS, 2) == 0x0001u);

    /* RW1C clears STATESTS */
    nt_hda_core_mmio_write(&hda, HDA_REG_STATESTS, 0x0001u, 2);
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_STATESTS, 2) == 0);

    nt_hda_core_destroy(&hda);
    printf("  [PASS] test_reset_and_gcap (15 OSS + 1 ISS + CRST/STATESTS)\n");
}

static void test_corb_rirb_and_codec_topology(void) {
    uint8_t *ram = (uint8_t *)calloc(1, 256 * 1024);
    assert(ram != NULL);

    NtHdaCore hda;
    g_irq_count = g_irq_level = 0;
    nt_hda_core_init(&hda, 15, test_irq_cb, NULL);
    assert(nt_hda_mem_add_raw(&hda, 0x100000ULL, ram, 256 * 1024) == 0);

    nt_hda_core_mmio_write(&hda, HDA_REG_GCTL, HDA_GCTL_CRST, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_INTCTL, HDA_INT_GLOBAL | HDA_INT_CTRL | 0xFFFFu, 4);

    /* Place CORB at GPA 0x100000 (1KB) and RIRB at GPA 0x101000 (2KB) */
    uint32_t *corb = (uint32_t *)(ram + 0x0000);
    uint32_t *rirb = (uint32_t *)(ram + 0x1000);

    nt_hda_core_mmio_write(&hda, HDA_REG_CORBLBASE, 0x100000u, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_CORBUBASE, 0, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_RIRBLBASE, 0x101000u, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_RIRBUBASE, 0, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_RINTCNT, 1, 2);
    nt_hda_core_mmio_write(&hda, HDA_REG_RIRBCTL, HDA_RIRBCTL_RUN | HDA_RIRBCTL_RINTCTL, 1);
    nt_hda_core_mmio_write(&hda, HDA_REG_CORBCTL, HDA_CORBCTL_RUN, 1);

    /* Issue 6 verbs via CORB (entries 1..6):
     * 1: Root Vendor ID
     * 2: AFG SubNodeCount (should be start=2, count=32 for 15 out + 1 in)
     * 3: Slot 0 Pin ConfigDefault (assoc=1, Speaker)
     * 4: Slot 14 Pin ConfigDefault (assoc=15, Line Out)
     * 5: Slot 0 DAC SET_CHANNEL_STREAMID -> tag=1, ch=0
     * 6: Slot 0 DAC SET_CONV_FMT -> 48kHz 24-bit stereo (0x0031) */
    corb[1] = make_verb(0, 0, HDA_VERB_GET_PARAMETER, HDA_PARAM_VENDOR_ID);
    corb[2] = make_verb(0, 1, HDA_VERB_GET_PARAMETER, HDA_PARAM_SUB_NODE_COUNT);
    corb[3] = make_verb(0, 3, HDA_VERB_GET_CONFIG_DEFAULT, 0);
    corb[4] = make_verb(0, 31, HDA_VERB_GET_CONFIG_DEFAULT, 0);
    corb[5] = make_verb(0, 2, HDA_VERB_SET_CHANNEL_STREAMID, (1u << 4) | 0u);
    corb[6] = make_verb4(0, 2, HDA_VERB4_SET_CONV_FMT, 0x0031u);

    nt_hda_core_mmio_write(&hda, HDA_REG_CORBWP, 6, 2);

    assert(nt_hda_core_mmio_read(&hda, HDA_REG_CORBRP, 2) == 6);
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_RIRBWP, 2) == 6);
    assert(rirb[1 * 2] == NT_HDA_CODEC_VENDOR_ID);
    assert(rirb[2 * 2] == ((2u << 16) | 32u));
    /* Distinct associations: Slot 0 = 1, Slot 14 = 15 */
    assert(((rirb[3 * 2] >> 4) & 0xFu) == 1u);
    assert(((rirb[4 * 2] >> 4) & 0xFu) == 15u);
    assert(hda.codec.out[0].stream_tag == 1u);
    assert(hda.codec.out[0].format == 0x0031u);

    /* RIRB interrupt must have fired */
    assert(g_irq_count >= 1);
    assert((nt_hda_core_mmio_read(&hda, HDA_REG_RIRBSTS, 1) & HDA_RIRBSTS_RINTFL) != 0);
    nt_hda_core_mmio_write(&hda, HDA_REG_RIRBSTS, HDA_RIRBSTS_RINTFL, 1);
    assert(g_irq_level == 0);

    /* Test Immediate Command interface (ICOI/ICIS -> ICII) */
    nt_hda_core_mmio_write(&hda, HDA_REG_ICOI,
                           make_verb(0, 0, HDA_VERB_GET_PARAMETER, HDA_PARAM_REV_ID), 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_ICIS, HDA_ICIS_ICB, 2);
    assert((nt_hda_core_mmio_read(&hda, HDA_REG_ICIS, 2) & HDA_ICIS_IRV) != 0);
    assert(nt_hda_core_mmio_read(&hda, HDA_REG_ICII, 4) == NT_HDA_CODEC_REV_ID);

    nt_hda_core_destroy(&hda);
    free(ram);
    printf("  [PASS] test_corb_rirb_and_codec_topology (14+1 pins + CORB/RIRB + ICOI)\n");
}

static void test_bdl_dma_playback_and_capture(void) {
    uint8_t *ram = (uint8_t *)calloc(1, 256 * 1024);
    assert(ram != NULL);

    NtHdaCore hda;
    g_irq_count = g_irq_level = 0;
    nt_hda_core_init(&hda, 2, test_irq_cb, NULL);
    assert(nt_hda_mem_add_raw(&hda, 0x200000ULL, ram, 256 * 1024) == 0);

    nt_hda_core_mmio_write(&hda, HDA_REG_GCTL, HDA_GCTL_CRST, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_INTCTL, HDA_INT_GLOBAL | 0xFFu, 4);

    /* Enable DMA Position in Buffer at GPA 0x200000 */
    nt_hda_core_mmio_write(&hda, HDA_REG_DPLBASE, 0x200000u | 1u, 4);
    nt_hda_core_mmio_write(&hda, HDA_REG_DPUBASE, 0, 4);

    /* Bind DAC 0 (NID 2) to stream tag 1, and ADC 0 (NID 6) to stream tag 2 */
    nt_hda_codec_verb(&hda.codec, 2, (HDA_VERB_SET_CHANNEL_STREAMID << 8) | (1u << 4));
    nt_hda_codec_verb(&hda.codec, 6, (HDA_VERB_SET_CHANNEL_STREAMID << 8) | (2u << 4));

    /* Output stream is stream index 1 (SD1 at 0x80 + 1*0x20 = 0xA0) */
    /* Two 1024-byte BDL entries (256 stereo int16 frames each; total CBL = 2048 bytes) */
    HdaBdlEntry *out_bdl = (HdaBdlEntry *)(ram + 0x1000);
    out_bdl[0].addr   = 0x202000ULL;
    out_bdl[0].length = 1024u;
    out_bdl[0].ioc    = 1u;
    out_bdl[1].addr   = 0x202400ULL;
    out_bdl[1].length = 1024u;
    out_bdl[1].ioc    = 1u;

    /* Fill Guest PCM16 buffer with known values: L = +16384 (+0.5), R = -8192 (-0.25) */
    int16_t *pcm = (int16_t *)(ram + 0x2000);
    for (int i = 0; i < 512; i++) {
        pcm[i * 2 + 0] = (i < 256) ? 16384 : 8192;
        pcm[i * 2 + 1] = (i < 256) ? -8192 : -4096;
    }

    uint32_t sd1 = HDA_REG_SD_BASE + 1u * HDA_REG_SD_STRIDE;
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_BDPL, 0x201000u, 4);
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_BDPU, 0, 4);
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_CBL,  2048u, 4);
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_LVI,  1u, 2);
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_FMT,  0x0011u, 2); /* 48kHz, 16-bit, stereo */
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_CTL,
                           (1u << HDA_SD_CTL_STRM_SHIFT) | HDA_SD_CTL_IOCE | HDA_SD_CTL_RUN, 3);

    /* Configure Input stream (SD0 at 0x80) */
    HdaBdlEntry *in_bdl = (HdaBdlEntry *)(ram + 0x3000);
    in_bdl[0].addr   = 0x204000ULL;
    in_bdl[0].length = 1024u;
    in_bdl[0].ioc    = 1u;
    uint32_t sd0 = HDA_REG_SD_BASE;
    nt_hda_core_mmio_write(&hda, sd0 + HDA_SD_BDPL, 0x203000u, 4);
    nt_hda_core_mmio_write(&hda, sd0 + HDA_SD_CBL,  1024u, 4);
    nt_hda_core_mmio_write(&hda, sd0 + HDA_SD_LVI,  0u, 2);
    nt_hda_core_mmio_write(&hda, sd0 + HDA_SD_FMT,  0x0011u, 2);
    nt_hda_core_mmio_write(&hda, sd0 + HDA_SD_CTL,
                           (2u << HDA_SD_CTL_STRM_SHIFT) | HDA_SD_CTL_RUN, 3);

    /* Word-Clock Tick #1: 256 frames -> consumes BDL[0], fires BCIS IRQ, updates DPL */
    float out_l0[256], out_r0[256], in_l[256], in_r[256];
    for (int i = 0; i < 256; i++) { in_l[i] = 0.5f; in_r[i] = -0.5f; }
    float *ol_arr[1] = { out_l0 };
    float *or_arr[1] = { out_r0 };

    nt_hda_core_word_clock_tick(&hda, ol_arr, or_arr, 1, in_l, in_r, 256);

    assert(fabsf(out_l0[0] - 0.5f) < 1e-5f);
    assert(fabsf(out_r0[255] - (-0.25f)) < 1e-5f);
    assert(nt_hda_core_mmio_read(&hda, sd1 + HDA_SD_LPIB, 4) == 1024u);
    /* Verify Intel HDA 0x2000 alias page (WaveRT user-mode LPIB mirror!) */
    assert(nt_hda_core_mmio_read(&hda, 0x2000u + sd1 + HDA_SD_LPIB, 4) == 1024u);
    /* Verify DMA Position Buffer in Guest RAM matches LPIB! */
    uint32_t dpl_sd1 = 0;
    memcpy(&dpl_sd1, ram + 1 * 8, 4);
    assert(dpl_sd1 == 1024u);
    /* Verify IOC interrupt fired */
    assert((nt_hda_core_mmio_read(&hda, sd1 + HDA_SD_STS, 1) & HDA_SD_STS_BCIS) != 0);
    assert(g_irq_count == 1);
    /* Verify Capture wrote PCM16 into Guest RAM */
    int16_t *cap_pcm = (int16_t *)(ram + 0x4000);
    assert(abs(cap_pcm[0] - 16384) <= 1);
    assert(abs(cap_pcm[1] - (-16384)) <= 1);

    /* Clear BCIS, mute left channel via codec verb, and Tick #2 -> wraps LPIB back to 0! */
    nt_hda_core_mmio_write(&hda, sd1 + HDA_SD_STS, HDA_SD_STS_BCIS, 1);
    assert(g_irq_level == 0);
    /* SET_AMP_GAIN_MUTE: Output(15) | SetLeft(13) | Mute(7) */
    nt_hda_codec_verb(&hda.codec, 2, (HDA_VERB4_SET_AMP_GAIN_MUTE << 16) | (1u << 15) | (1u << 13) | (1u << 7));
    nt_hda_core_word_clock_tick(&hda, ol_arr, or_arr, 1, in_l, in_r, 256);
    assert(fabsf(out_l0[0]) < 1e-6f);               /* Left muted */
    assert(fabsf(out_r0[0] - (-0.125f)) < 1e-5f);   /* Right unmuted (-4096 / 32768) */
    assert(nt_hda_core_mmio_read(&hda, sd1 + HDA_SD_LPIB, 4) == 0u); /* Wrapped cleanly! */
    assert(g_irq_count == 2);

    nt_hda_core_destroy(&hda);
    free(ram);
    printf("  [PASS] test_bdl_dma_playback_and_capture (zero-copy BDL wrap + DPL + BCIS + amp mute + mic)\n");
}

/* Loopback test of mpqemu wire protocol */
typedef struct {
    NtHdaMpQemu *tr;
    volatile sig_atomic_t quit;
} LoopArg;

static void *loop_srv(void *p) {
    LoopArg *a = (LoopArg *)p;
    nt_hda_mpqemu_serve(a->tr, &a->quit);
    return NULL;
}

static uint64_t mp_rpc(int fd, int cmd, const void *payload, uint64_t sz) {
    struct { int32_t cmd; uint32_t pad; uint64_t sz; } hdr = { cmd, 0, sz };
    assert(send(fd, &hdr, 16, 0) == 16);
    if (sz > 0) assert(send(fd, payload, (size_t)sz, 0) == (ssize_t)sz);
    struct { int32_t cmd; uint32_t pad; uint64_t sz; uint64_t val; } rep;
    assert(recv(fd, &rep, 24, MSG_WAITALL) == 24);
    assert(rep.cmd == 1 && rep.sz == 8);
    return rep.val;
}

static void test_mpqemu_wire_loopback(void) {
    int sv[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);

    NtHdaCore hda;
    nt_hda_core_init(&hda, 4, NULL, NULL);
    NtHdaMpQemu *tr = nt_hda_mpqemu_create(&hda, sv[0]);
    assert(tr != NULL);

    LoopArg arg = { .tr = tr, .quit = 0 };
    pthread_t th;
    assert(pthread_create(&th, NULL, loop_srv, &arg) == 0);

    /* Probe Vendor ID & Device ID */
    struct { uint32_t addr, val; int32_t len; } cfg = { 0x00, 0, 2 };
    assert(mp_rpc(sv[1], 3, &cfg, sizeof(cfg)) == NT_HDA_PCI_VENDOR_ID);
    cfg.addr = 0x02;
    assert(mp_rpc(sv[1], 3, &cfg, sizeof(cfg)) == NT_HDA_PCI_DEVICE_ID);

    /* Probe BAR0 size (write 0xFFFFFFFF, read 0xFFFFC000 -> 16 KB) */
    cfg.addr = 0x10; cfg.val = 0xFFFFFFFFu; cfg.len = 4;
    mp_rpc(sv[1], 2, &cfg, sizeof(cfg));
    assert(mp_rpc(sv[1], 3, &cfg, sizeof(cfg)) == 0xFFFFC000u);

    /* Assign BAR0 = 0xFEBF0000 and test BAR_READ of GCAP (4 OSS + 1 ISS) */
    cfg.val = 0xFEBF0000u;
    mp_rpc(sv[1], 2, &cfg, sizeof(cfg));
    struct { uint64_t addr, val; uint32_t size; uint8_t mem; uint8_t pad[3]; } bar = {
        .addr = 0xFEBF0000ULL + HDA_REG_GCAP, .val = 0, .size = 2, .mem = 1
    };
    uint64_t gcap = mp_rpc(sv[1], 5, &bar, sizeof(bar));
    assert(((gcap >> 12) & 0xFu) == 4u);

    close(sv[1]);
    pthread_join(th, NULL);
    nt_hda_mpqemu_destroy(tr);
    nt_hda_core_destroy(&hda);
    printf("  [PASS] test_mpqemu_wire_loopback (PCI 8086:293E + BAR0 16KB + MMIO)\n");
}

int main(void) {
    printf("=== Running nt-hda unit tests ===\n");
    test_reset_and_gcap();
    test_corb_rirb_and_codec_topology();
    test_bdl_dma_playback_and_capture();
    test_mpqemu_wire_loopback();
    printf("ALL nt-hda UNIT TESTS PASSED!\n");
    return 0;
}
