/*
 * nt_hda_codec.h — Virtual Multi-Pin Intel HDA Codec (up to 15 DACs + 1 ADC)
 *
 * Exposes a single HDA Audio Function Group (NID 1) with configurable
 * independent Output DAC + Pin Complex pairs (14+1 dynamic slot pool)
 * plus 1 Input ADC + Microphone Pin pair.
 */
#ifndef NT_HDA_CODEC_H
#define NT_HDA_CODEC_H

#include <stdint.h>
#include "nt_hda_defs.h"

/* Amp range: 0..127 steps of 0.5 dB (0 dB at step 127, -63.5 dB at step 0) */
#define NT_HDA_AMP_NUM_STEPS   127u
#define NT_HDA_AMP_OFFSET      127u /* 0 dB index */
#define NT_HDA_AMP_STEP_SIZE   1u   /* (1+1)*0.25 = 0.5 dB */

typedef struct {
    uint8_t  dac_nid;
    uint8_t  pin_nid;
    uint8_t  stream_tag;   /* 1..15, 0 = unassigned */
    uint8_t  channel;      /* starting channel (usually 0) */
    uint16_t format;       /* HDA SD_FMT */
    uint8_t  gain_l;       /* 0..127 */
    uint8_t  gain_r;       /* 0..127 */
    uint8_t  mute_l;       /* 0 or 1 */
    uint8_t  mute_r;       /* 0 or 1 */
    uint8_t  pin_ctl;      /* bit 6 = OUT_EN */
    uint8_t  eapd;         /* bit 1 = EAPD */
    uint8_t  power_state;  /* 0 = D0 .. 3 = D3 */
    uint32_t config_default;
    uint8_t  unsol;
} NtHdaOutSlot;

typedef struct {
    uint8_t  adc_nid;
    uint8_t  pin_nid;
    uint8_t  stream_tag;
    uint8_t  channel;
    uint16_t format;
    uint8_t  gain_l;
    uint8_t  gain_r;
    uint8_t  mute_l;
    uint8_t  mute_r;
    uint8_t  pin_ctl;      /* bit 5 = IN_EN */
    uint8_t  power_state;
    uint32_t config_default;
    uint8_t  unsol;
} NtHdaInSlot;

typedef struct {
    int          num_out_slots; /* 1..NT_HDA_MAX_OUT_SLOTS */
    uint8_t      afg_power;
    NtHdaOutSlot out[NT_HDA_MAX_OUT_SLOTS];
    NtHdaInSlot  in;
} NtHdaCodec;

void     nt_hda_codec_init(NtHdaCodec *c, int num_out_slots);
void     nt_hda_codec_reset(NtHdaCodec *c);
uint32_t nt_hda_codec_verb(NtHdaCodec *c, uint8_t nid, uint32_t verb_payload);

/* Convert HDA amp step (0..127, 0.5 dB/step, 127 = 0 dB) + mute to linear float gain */
float    nt_hda_amp_to_linear(uint8_t gain, uint8_t mute);

#endif /* NT_HDA_CODEC_H */
