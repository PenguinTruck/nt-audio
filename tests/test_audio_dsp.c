#include "shm_video.h"
#include "shm_audio.h"
#include "audio_dsp.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_passed = 0;
#define RUN_TEST(fn) do { fn(); g_passed++; printf("  [PASS] %s\n", #fn); } while (0)

static void test_abi_layout(void) {
    /* Must NEVER overlap the 12 x 10 MB video slots (0x00010000 .. 0x07810000) */
    uint32_t video_end = NT_SHM_HEADER_BYTES + NT_SHM_MAX_SLOTS * NT_SHM_SLOT_BYTES;
    assert(NT_AUDIO_SHM_OFFSET >= video_end);
    assert(NT_AUDIO_SHM_OFFSET + sizeof(NtAudioShm) <= NT_SHM_TOTAL_BYTES);
    assert((NT_AUDIO_RING_FRAMES & (NT_AUDIO_RING_FRAMES - 1u)) == 0);
}

static void test_ring_wraparound(void) {
    NtAudioRingCtrl ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    float *ring = (float *)calloc((size_t)NT_AUDIO_RING_FRAMES * 2u, sizeof(float));
    assert(ring != NULL);

    /* Advance write_pos/read_pos right up to wrap boundary */
    ctrl.write_pos = NT_AUDIO_RING_FRAMES - 100u;
    ctrl.read_pos  = NT_AUDIO_RING_FRAMES - 100u;

    float src[256 * 2];
    float dst[256 * 2];
    for (int i = 0; i < 256; i++) {
        src[i * 2]     = (float)i * 0.001f;
        src[i * 2 + 1] = -(float)i * 0.001f;
    }

    uint32_t w = nt_ring_write(&ctrl, ring, src, 256);
    assert(w == 256);
    assert(nt_ring_avail_read(&ctrl) == 256);

    uint32_t r = nt_ring_read(&ctrl, ring, dst, 256);
    assert(r == 256);
    assert(nt_ring_avail_read(&ctrl) == 0);
    for (int i = 0; i < 256; i++) {
        assert(fabsf(dst[i * 2] - src[i * 2]) < 1e-7f);
        assert(fabsf(dst[i * 2 + 1] - src[i * 2 + 1]) < 1e-7f);
    }

    free(ring);
}

static void test_resampler_48k_to_44k1_sine_and_drift(void) {
    /* Simulate Windows pushing 48 kHz stereo 440 Hz sine in 128-frame packets (2.67 ms)
     * while Linux JACK pulls 44.1 kHz in 256-frame callbacks (5.80 ms) for 2 seconds! */
    NtAudioRingCtrl ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.sample_rate = 48000;
    ctrl.channels = 2;
    ctrl.period_frames = 128;
    ctrl.active = 1;
    ctrl.stream_gen = 1;

    float *ring = (float *)calloc((size_t)NT_AUDIO_RING_FRAMES * 2u, sizeof(float));
    assert(ring != NULL);

    NtAudioResampler rs;
    nt_resampler_init(&rs);

    const double in_rate = 48000.0;
    const double out_rate = 44100.0;
    const double freq = 440.0;
    const double two_pi = 6.28318530717958647692;

    uint64_t in_sample = 0;
    double in_accum = 0.0;
    float in_blk[128 * 2];
    float out_l[256], out_r[256];

    double sig_pow = 0.0, err_pow = 0.0;
    int measured_blocks = 0;

    /* Run 350 JACK blocks (~2.03 seconds of real audio) with slight +0.05% clock drift */
    for (int blk = 0; blk < 350; blk++) {
        in_accum += (256.0 * (in_rate * 1.0005) / out_rate);
        while (in_accum >= 128.0) {
            for (int i = 0; i < 128; i++) {
                double ph = two_pi * freq * (double)(in_sample++) / in_rate;
                in_blk[i * 2]     = (float)sin(ph);
                in_blk[i * 2 + 1] = (float)cos(ph);
            }
            nt_ring_write(&ctrl, ring, in_blk, 128);
            in_accum -= 128.0;
        }

        nt_resampler_pull(&rs, &ctrl, ring, 48000, 44100, 320, 256, NULL, out_l, out_r);

        /* After warm-up, verify smooth continuous output (no NaN, no clicks, steady ring fill) */
        if (blk >= 100) {
            measured_blocks++;
            for (int i = 1; i < 256; i++) {
                /* For 440 Hz @ 44.1 kHz, max adjacent-sample delta is 2*pi*440/44100 ~= 0.0627 */
                float dl = fabsf(out_l[i] - out_l[i - 1]);
                float dr = fabsf(out_r[i] - out_r[i - 1]);
                assert(dl < 0.09f && dr < 0.09f);
                sig_pow += (double)out_l[i] * (double)out_l[i];
                /* Check quadrature identity sin^2 + cos^2 ~= 1 */
                double mag2 = (double)out_l[i] * (double)out_l[i] + (double)out_r[i] * (double)out_r[i];
                double e = mag2 - 1.0;
                err_pow += e * e;
            }
        }
    }

    assert(measured_blocks == 250);
    assert(ctrl.underruns == 0);
    assert(ctrl.overruns == 0);
    /* Ring fill must stay bounded near math_min (~410 frames), never bloating! */
    uint32_t final_fill = nt_ring_avail_read(&ctrl);
    assert(final_fill >= 150 && final_fill <= 900);
    assert(sig_pow > 10000.0);
    assert(err_pow / (250.0 * 255.0) < 0.005);

    free(ring);
}

int main(void) {
    printf("Running nt-audio DSP & ABI unit tests...\n");
    RUN_TEST(test_abi_layout);
    RUN_TEST(test_ring_wraparound);
    RUN_TEST(test_resampler_48k_to_44k1_sine_and_drift);
    printf("All %d audio C unit tests passed.\n", g_passed);
    return 0;
}
