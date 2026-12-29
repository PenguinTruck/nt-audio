/*
 * nt_hda_codec.c — Virtual Multi-Pin Intel HDA Codec (MIT)
 *
 * Node Topology (Codec Address 0):
 *   NID 0             : Root Node (1 function group starting at NID 1)
 *   NID 1             : Audio Function Group (AFG), 2*(N_OUT + 1) widgets
 *   NID 2 + 2*s       : Output DAC s (s = 0..N_OUT-1)
 *   NID 3 + 2*s       : Output Pin Complex s (connected to DAC 2 + 2*s)
 *   NID 2 + 2*N_OUT   : Input ADC 0 (connected to Mic Pin 3 + 2*N_OUT)
 *   NID 3 + 2*N_OUT   : Input Microphone Pin Complex
 *
 * Each Output Pin has a unique Default Association (1..15) with Sequence 0 so
 * Microsoft's inbox hdaudio.sys creates independent WaveRT endpoints for every
 * slot (enabling the 14+1 Dynamic Multi-Pin Slot Pool) rather than collapsing
 * them into a single multi-channel surround device.
 */
#include "nt_hda_codec.h"
#include <math.h>
#include <string.h>

/* Amp capability register: Mute capable | 0.5 dB step | 127 steps | 0 dB at 127 */
static uint32_t make_amp_caps(void) {
    return (1u << 31)                        /* Mute capable */
         | (NT_HDA_AMP_STEP_SIZE << 16)      /* StepSize = 1 -> 0.5 dB */
         | (NT_HDA_AMP_NUM_STEPS << 8)       /* NumSteps = 127 */
         | (NT_HDA_AMP_OFFSET);              /* Offset = 127 (0 dB) */
}

/* Build HDA 1.0a Pin Configuration Default (Table 105) */
static uint32_t make_pin_cfg(uint8_t connectivity, uint8_t location,
                             uint8_t def_dev, uint8_t conn_type,
                             uint8_t color, uint8_t assoc, uint8_t seq) {
    return ((uint32_t)(connectivity & 0x3u) << 30)
         | ((uint32_t)(location     & 0x3Fu) << 24)
         | ((uint32_t)(def_dev      & 0xFu)  << 20)
         | ((uint32_t)(conn_type    & 0xFu)  << 16)
         | ((uint32_t)(color        & 0xFu)  << 12)
         | ((uint32_t)(assoc        & 0xFu)  << 4)
         | ((uint32_t)(seq          & 0xFu));
}

void nt_hda_codec_init(NtHdaCodec *c, int num_out_slots) {
    if (num_out_slots < 1) num_out_slots = 1;
    if (num_out_slots > NT_HDA_MAX_OUT_SLOTS) num_out_slots = NT_HDA_MAX_OUT_SLOTS;
    memset(c, 0, sizeof(*c));
    c->num_out_slots = num_out_slots;
    nt_hda_codec_reset(c);
}

void nt_hda_codec_reset(NtHdaCodec *c) {
    int n = c->num_out_slots;
    c->afg_power = 0;

    for (int s = 0; s < n; s++) {
        NtHdaOutSlot *os = &c->out[s];
        memset(os, 0, sizeof(*os));
        os->dac_nid = (uint8_t)(2 + 2 * s);
        os->pin_nid = (uint8_t)(3 + 2 * s);
        os->format  = 0x0011u; /* 48 kHz, 16-bit, stereo */
        os->gain_l  = NT_HDA_AMP_OFFSET;
        os->gain_r  = NT_HDA_AMP_OFFSET;
        os->mute_l  = 0;
        os->mute_r  = 0;
        os->pin_ctl = 0x40u;   /* OUT_EN */
        os->eapd    = 0x02u;   /* EAPD enabled */
        os->power_state = 0;
        /* Slot 0 = Speaker (assoc 1, green); Slot 1..14 = Line Out (assoc 2..15) */
        uint8_t def_dev = (s == 0) ? 0x01u : 0x00u; /* 0x01 Speaker, 0x00 Line Out */
        uint8_t color   = (s == 0) ? 0x04u : 0x02u; /* Green vs Grey */
        os->config_default = make_pin_cfg(
            0x0u,            /* Jack */
            0x01u,           /* External Rear */
            def_dev,
            0x01u,           /* 1/8" stereo jack */
            color,
            (uint8_t)(s + 1),/* Unique Association 1..15 -> distinct WaveRT endpoints */
            0x0u             /* Sequence 0 */
        );
    }

    NtHdaInSlot *is = &c->in;
    memset(is, 0, sizeof(*is));
    is->adc_nid = (uint8_t)(2 + 2 * n);
    is->pin_nid = (uint8_t)(3 + 2 * n);
    is->format  = 0x0011u;
    is->gain_l  = NT_HDA_AMP_OFFSET;
    is->gain_r  = NT_HDA_AMP_OFFSET;
    is->mute_l  = 0;
    is->mute_r  = 0;
    is->pin_ctl = 0x20u;   /* IN_EN */
    is->power_state = 0;
    is->config_default = make_pin_cfg(
        0x0u,   /* Jack */
        0x01u,  /* External Rear */
        0x0Au,  /* Mic In */
        0x01u,  /* 1/8" stereo jack */
        0x09u,  /* Pink */
        0x0Fu,  /* Association 15 (input) */
        0x0u
    );
}

static uint32_t handle_root_param(uint8_t param) {
    switch (param) {
    case HDA_PARAM_VENDOR_ID:      return NT_HDA_CODEC_VENDOR_ID;
    case HDA_PARAM_REV_ID:         return NT_HDA_CODEC_REV_ID;
    case HDA_PARAM_SUB_NODE_COUNT: return (1u << 16) | 1u; /* start=1, count=1 */
    default:                       return 0;
    }
}

static uint32_t handle_afg_param(const NtHdaCodec *c, uint8_t param) {
    uint32_t total_widgets = (uint32_t)(2 * (c->num_out_slots + 1));
    switch (param) {
    case HDA_PARAM_SUB_NODE_COUNT:  return (2u << 16) | total_widgets;
    case HDA_PARAM_FUNC_GROUP_TYPE: return 0x01u; /* Audio Function Group */
    case HDA_PARAM_AUDIO_FG_CAPS:   return 0x00010101u; /* beep=0, input/output delay=1 */
    case HDA_PARAM_PCM_RATES_SIZES:
        return HDA_PCM_RATE_48000 | HDA_PCM_SIZE_16 | HDA_PCM_SIZE_24 | HDA_PCM_SIZE_32;
    case HDA_PARAM_STREAM_FORMATS:  return 0x01u; /* PCM only */
    case HDA_PARAM_AMP_IN_CAPS:     return make_amp_caps();
    case HDA_PARAM_AMP_OUT_CAPS:    return make_amp_caps();
    case HDA_PARAM_POWER_STATES:    return 0x00000009u; /* D0 | D3 */
    case HDA_PARAM_GPIO_COUNT:      return 0;
    default:                        return 0;
    }
}

static void apply_amp_write(uint16_t payload, uint8_t *gl, uint8_t *gr,
                            uint8_t *ml, uint8_t *mr) {
    uint8_t gain = (uint8_t)(payload & 0x7Fu);
    uint8_t mute = (uint8_t)((payload >> 7) & 1u);
    if (gain > NT_HDA_AMP_NUM_STEPS) gain = NT_HDA_AMP_NUM_STEPS;
    if (payload & (1u << 13)) { /* Set Left */
        *gl = gain;
        *ml = mute;
    }
    if (payload & (1u << 12)) { /* Set Right */
        *gr = gain;
        *mr = mute;
    }
}

static uint32_t read_amp_state(uint16_t payload, uint8_t gl, uint8_t gr,
                               uint8_t ml, uint8_t mr) {
    int left = (payload & (1u << 13)) != 0;
    uint8_t g = left ? gl : gr;
    uint8_t m = left ? ml : mr;
    return (uint32_t)g | ((uint32_t)m << 7);
}

static void set_cfg_byte(uint32_t *cfg, int byte_idx, uint8_t val) {
    uint32_t shift = (uint32_t)(byte_idx * 8);
    *cfg = (*cfg & ~(0xFFu << shift)) | ((uint32_t)val << shift);
}

static uint32_t handle_dac_verb(NtHdaOutSlot *os, uint32_t verb12, uint8_t data8,
                                uint32_t verb4, uint16_t data16) {
    if (verb4 == HDA_VERB4_GET_CONV_FMT) return os->format;
    if (verb4 == HDA_VERB4_SET_CONV_FMT) { os->format = data16; return 0; }
    if (verb4 == HDA_VERB4_GET_AMP_GAIN_MUTE) {
        return read_amp_state(data16, os->gain_l, os->gain_r, os->mute_l, os->mute_r);
    }
    if (verb4 == HDA_VERB4_SET_AMP_GAIN_MUTE) {
        if (data16 & (1u << 15)) { /* Set Output Amp */
            apply_amp_write(data16, &os->gain_l, &os->gain_r, &os->mute_l, &os->mute_r);
        }
        return 0;
    }

    switch (verb12) {
    case HDA_VERB_GET_PARAMETER:
        switch (data8) {
        case HDA_PARAM_AUDIO_WIDGET_CAPS:
            /* Type=0 (Audio Output) | PowerCntrl | FormatOverride | AmpParamOverride | OutAmpPresent | Stereo */
            return (0u << 20) | (1u << 10) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 0);
        case HDA_PARAM_PCM_RATES_SIZES:
            return HDA_PCM_RATE_48000 | HDA_PCM_SIZE_16 | HDA_PCM_SIZE_24 | HDA_PCM_SIZE_32;
        case HDA_PARAM_STREAM_FORMATS: return 0x01u; /* PCM */
        case HDA_PARAM_AMP_OUT_CAPS:   return make_amp_caps();
        case HDA_PARAM_POWER_STATES:   return 0x00000009u; /* D0 | D3 */
        default:                       return 0;
        }
    case HDA_VERB_GET_CONV:
        return ((uint32_t)os->stream_tag << 4) | (os->channel & 0xFu);
    case HDA_VERB_SET_CHANNEL_STREAMID:
        os->stream_tag = (uint8_t)((data8 >> 4) & 0xFu);
        os->channel    = (uint8_t)(data8 & 0xFu);
        return 0;
    case HDA_VERB_GET_POWER_STATE:
        return ((uint32_t)os->power_state << 4) | os->power_state;
    case HDA_VERB_SET_POWER_STATE:
        os->power_state = data8 & 0x3u;
        return 0;
    default:
        return 0;
    }
}

static uint32_t handle_out_pin_verb(NtHdaOutSlot *os, uint32_t verb12, uint8_t data8) {
    switch (verb12) {
    case HDA_VERB_GET_PARAMETER:
        switch (data8) {
        case HDA_PARAM_AUDIO_WIDGET_CAPS:
            /* Type=4 (Pin Complex) | PowerCntrl | ConnList | Stereo */
            return (4u << 20) | (1u << 10) | (1u << 8) | (1u << 0);
        case HDA_PARAM_PIN_CAPS:
            /* EAPD(16) | Output(4) | PresenceDetect(2) */
            return (1u << 16) | (1u << 4) | (1u << 2);
        case HDA_PARAM_CONN_LIST_LEN:
            return 1u;
        case HDA_PARAM_POWER_STATES:
            return 0x00000009u;
        default:
            return 0;
        }
    case HDA_VERB_GET_CONN_LIST:
        return (data8 == 0) ? os->dac_nid : 0;
    case HDA_VERB_GET_CONN_SELECT:
        return 0;
    case HDA_VERB_GET_PIN_WIDGET_CTL:
        return os->pin_ctl;
    case HDA_VERB_SET_PIN_WIDGET_CTL:
        os->pin_ctl = data8;
        return 0;
    case HDA_VERB_GET_PIN_SENSE:
        return 0x80000000u; /* Presence Detect = plugged in */
    case HDA_VERB_GET_EAPD_BTL:
        return os->eapd;
    case HDA_VERB_SET_EAPD_BTL:
        os->eapd = data8;
        return 0;
    case HDA_VERB_GET_CONFIG_DEFAULT:
        return os->config_default;
    case HDA_VERB_SET_CONFIG_DEFAULT_0:
        set_cfg_byte(&os->config_default, 0, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_1:
        set_cfg_byte(&os->config_default, 1, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_2:
        set_cfg_byte(&os->config_default, 2, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_3:
        set_cfg_byte(&os->config_default, 3, data8); return 0;
    case HDA_VERB_GET_UNSOL_ENABLE:
        return os->unsol;
    case HDA_VERB_SET_UNSOL_ENABLE:
        os->unsol = data8;
        return 0;
    case HDA_VERB_GET_POWER_STATE:
        return ((uint32_t)os->power_state << 4) | os->power_state;
    case HDA_VERB_SET_POWER_STATE:
        os->power_state = data8 & 0x3u;
        return 0;
    default:
        return 0;
    }
}

static uint32_t handle_adc_verb(NtHdaInSlot *is, uint32_t verb12, uint8_t data8,
                                uint32_t verb4, uint16_t data16) {
    if (verb4 == HDA_VERB4_GET_CONV_FMT) return is->format;
    if (verb4 == HDA_VERB4_SET_CONV_FMT) { is->format = data16; return 0; }
    if (verb4 == HDA_VERB4_GET_AMP_GAIN_MUTE) {
        return read_amp_state(data16, is->gain_l, is->gain_r, is->mute_l, is->mute_r);
    }
    if (verb4 == HDA_VERB4_SET_AMP_GAIN_MUTE) {
        if (data16 & (1u << 14)) { /* Set Input Amp */
            apply_amp_write(data16, &is->gain_l, &is->gain_r, &is->mute_l, &is->mute_r);
        }
        return 0;
    }

    switch (verb12) {
    case HDA_VERB_GET_PARAMETER:
        switch (data8) {
        case HDA_PARAM_AUDIO_WIDGET_CAPS:
            /* Type=1 (Audio Input) | PowerCntrl | ConnList | FormatOverride | AmpParamOverride | InAmpPresent | Stereo */
            return (1u << 20) | (1u << 10) | (1u << 8) | (1u << 4) | (1u << 3) | (1u << 1) | (1u << 0);
        case HDA_PARAM_PCM_RATES_SIZES:
            return HDA_PCM_RATE_48000 | HDA_PCM_SIZE_16 | HDA_PCM_SIZE_24 | HDA_PCM_SIZE_32;
        case HDA_PARAM_STREAM_FORMATS: return 0x01u;
        case HDA_PARAM_AMP_IN_CAPS:    return make_amp_caps();
        case HDA_PARAM_CONN_LIST_LEN:  return 1u;
        case HDA_PARAM_POWER_STATES:   return 0x00000009u;
        default:                       return 0;
        }
    case HDA_VERB_GET_CONN_LIST:
        return (data8 == 0) ? is->pin_nid : 0;
    case HDA_VERB_GET_CONN_SELECT:
        return 0;
    case HDA_VERB_GET_CONV:
        return ((uint32_t)is->stream_tag << 4) | (is->channel & 0xFu);
    case HDA_VERB_SET_CHANNEL_STREAMID:
        is->stream_tag = (uint8_t)((data8 >> 4) & 0xFu);
        is->channel    = (uint8_t)(data8 & 0xFu);
        return 0;
    case HDA_VERB_GET_POWER_STATE:
        return ((uint32_t)is->power_state << 4) | is->power_state;
    case HDA_VERB_SET_POWER_STATE:
        is->power_state = data8 & 0x3u;
        return 0;
    default:
        return 0;
    }
}

static uint32_t handle_in_pin_verb(NtHdaInSlot *is, uint32_t verb12, uint8_t data8) {
    switch (verb12) {
    case HDA_VERB_GET_PARAMETER:
        switch (data8) {
        case HDA_PARAM_AUDIO_WIDGET_CAPS:
            /* Type=4 (Pin Complex) | PowerCntrl | Stereo */
            return (4u << 20) | (1u << 10) | (1u << 0);
        case HDA_PARAM_PIN_CAPS:
            /* Input(5) | PresenceDetect(2) */
            return (1u << 5) | (1u << 2);
        case HDA_PARAM_POWER_STATES:
            return 0x00000009u;
        default:
            return 0;
        }
    case HDA_VERB_GET_PIN_WIDGET_CTL:
        return is->pin_ctl;
    case HDA_VERB_SET_PIN_WIDGET_CTL:
        is->pin_ctl = data8;
        return 0;
    case HDA_VERB_GET_PIN_SENSE:
        return 0x80000000u; /* Mic plugged in */
    case HDA_VERB_GET_CONFIG_DEFAULT:
        return is->config_default;
    case HDA_VERB_SET_CONFIG_DEFAULT_0:
        set_cfg_byte(&is->config_default, 0, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_1:
        set_cfg_byte(&is->config_default, 1, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_2:
        set_cfg_byte(&is->config_default, 2, data8); return 0;
    case HDA_VERB_SET_CONFIG_DEFAULT_3:
        set_cfg_byte(&is->config_default, 3, data8); return 0;
    case HDA_VERB_GET_UNSOL_ENABLE:
        return is->unsol;
    case HDA_VERB_SET_UNSOL_ENABLE:
        is->unsol = data8;
        return 0;
    case HDA_VERB_GET_POWER_STATE:
        return ((uint32_t)is->power_state << 4) | is->power_state;
    case HDA_VERB_SET_POWER_STATE:
        is->power_state = data8 & 0x3u;
        return 0;
    default:
        return 0;
    }
}

uint32_t nt_hda_codec_verb(NtHdaCodec *c, uint8_t nid, uint32_t verb_payload) {
    uint32_t verb4  = (verb_payload >> 16) & 0xFu;
    uint16_t data16 = (uint16_t)(verb_payload & 0xFFFFu);
    uint32_t verb12 = (verb_payload >> 8) & 0xFFFu;
    uint8_t  data8  = (uint8_t)(verb_payload & 0xFFu);

    if (nid == 0) {
        if (verb12 == HDA_VERB_GET_PARAMETER) return handle_root_param(data8);
        return 0;
    }
    if (nid == 1) {
        if (verb12 == HDA_VERB_GET_PARAMETER) return handle_afg_param(c, data8);
        if (verb12 == HDA_VERB_FUNCTION_RESET) {
            nt_hda_codec_reset(c);
            return 0;
        }
        if (verb12 == HDA_VERB_GET_POWER_STATE) {
            return ((uint32_t)c->afg_power << 4) | c->afg_power;
        }
        if (verb12 == HDA_VERB_SET_POWER_STATE) {
            c->afg_power = data8 & 0x3u;
            return 0;
        }
        return 0;
    }

    for (int s = 0; s < c->num_out_slots; s++) {
        if (nid == c->out[s].dac_nid) {
            return handle_dac_verb(&c->out[s], verb12, data8, verb4, data16);
        }
        if (nid == c->out[s].pin_nid) {
            return handle_out_pin_verb(&c->out[s], verb12, data8);
        }
    }

    if (nid == c->in.adc_nid) {
        return handle_adc_verb(&c->in, verb12, data8, verb4, data16);
    }
    if (nid == c->in.pin_nid) {
        return handle_in_pin_verb(&c->in, verb12, data8);
    }
    return 0;
}

float nt_hda_amp_to_linear(uint8_t gain, uint8_t mute) {
    if (mute) return 0.0f;
    if (gain >= NT_HDA_AMP_OFFSET) return 1.0f;
    float db = -0.5f * (float)(NT_HDA_AMP_OFFSET - gain);
    return powf(10.0f, db / 20.0f);
}
