/*
 * nt_hda_defs.h — Intel High Definition Audio Specification Rev 1.0a constants
 *
 * Clean-room MIT header derived from the public Intel HDA 1.0a specification.
 */
#ifndef NT_HDA_DEFS_H
#define NT_HDA_DEFS_H

#include <stdint.h>

/* PCI identification (Intel ICH9 High Definition Audio Controller) */
#define NT_HDA_PCI_VENDOR_ID      0x8086u
#define NT_HDA_PCI_DEVICE_ID      0x293Eu
#define NT_HDA_PCI_SUBSYS_VENDOR  0x8086u
#define NT_HDA_PCI_SUBSYS_DEVICE  0x293Eu
#define NT_HDA_PCI_CLASS_CODE     0x0403u /* Multimedia / HD Audio */
#define NT_HDA_PCI_REV_ID         0x03u
#define NT_HDA_BAR0_SIZE          0x4000u /* 16 KB MMIO register space */

/* Virtual Codec ID ("NT" v1 — avoids Windows Update hijacking inbox hdaudio.sys) */
#define NT_HDA_CODEC_VENDOR_ID    0x4E540001u
#define NT_HDA_CODEC_REV_ID       0x00100100u

/* Stream limits (HDA 1.0a allows up to 15 OSS + 15 ISS) */
#define NT_HDA_MAX_OUT_SLOTS      15
#define NT_HDA_MAX_IN_STREAMS     1
#define NT_HDA_MAX_STREAMS        (NT_HDA_MAX_IN_STREAMS + NT_HDA_MAX_OUT_SLOTS)
#define NT_HDA_CORB_ENTRIES       256
#define NT_HDA_RIRB_ENTRIES       256

/* Controller MMIO Register Offsets (Intel HDA 1.0a Table 50) */
#define HDA_REG_GCAP              0x00u
#define HDA_REG_VMIN              0x02u
#define HDA_REG_VMAJ              0x03u
#define HDA_REG_OUTPAY            0x04u
#define HDA_REG_INPAY             0x06u
#define HDA_REG_GCTL              0x08u
#define HDA_REG_WAKEEN            0x0Cu
#define HDA_REG_STATESTS          0x0Eu
#define HDA_REG_GSTS              0x10u
#define HDA_REG_OUTSTRMPAY        0x18u
#define HDA_REG_INSTRMPAY         0x1Au
#define HDA_REG_INTCTL            0x20u
#define HDA_REG_INTSTS            0x24u
#define HDA_REG_WALCLK            0x30u
#define HDA_REG_SSYNC             0x38u
#define HDA_REG_CORBLBASE         0x40u
#define HDA_REG_CORBUBASE         0x44u
#define HDA_REG_CORBWP            0x48u
#define HDA_REG_CORBRP            0x4Au
#define HDA_REG_CORBCTL           0x4Cu
#define HDA_REG_CORBSTS           0x4Du
#define HDA_REG_CORBSIZE          0x4Eu
#define HDA_REG_RIRBLBASE         0x50u
#define HDA_REG_RIRBUBASE         0x54u
#define HDA_REG_RIRBWP            0x58u
#define HDA_REG_RINTCNT           0x5Au
#define HDA_REG_RIRBCTL           0x5Cu
#define HDA_REG_RIRBSTS           0x5Du
#define HDA_REG_RIRBSIZE          0x5Eu
#define HDA_REG_ICOI              0x60u
#define HDA_REG_ICII              0x64u
#define HDA_REG_ICIS              0x68u
#define HDA_REG_DPLBASE           0x70u
#define HDA_REG_DPUBASE           0x74u

/* Stream Descriptor Base & Per-Stream Offsets (0x80 + idx * 0x20) */
#define HDA_REG_SD_BASE           0x80u
#define HDA_REG_SD_STRIDE         0x20u
#define HDA_SD_CTL                0x00u /* 24-bit */
#define HDA_SD_STS                0x03u /* 8-bit */
#define HDA_SD_LPIB               0x04u /* 32-bit RO */
#define HDA_SD_CBL                0x08u /* 32-bit RW */
#define HDA_SD_LVI                0x0Cu /* 16-bit RW */
#define HDA_SD_FIFOW              0x0Eu /* 16-bit RO */
#define HDA_SD_FIFOS              0x10u /* 16-bit RO */
#define HDA_SD_FMT                0x12u /* 16-bit RW */
#define HDA_SD_BDPL               0x18u /* 32-bit RW */
#define HDA_SD_BDPU               0x1Cu /* 32-bit RW */

/* GCTL bits */
#define HDA_GCTL_CRST             (1u << 0)
#define HDA_GCTL_FCNTRL           (1u << 1)
#define HDA_GCTL_UNSOL            (1u << 8)

/* INTCTL / INTSTS bits */
#define HDA_INT_GLOBAL            (1u << 31)
#define HDA_INT_CTRL              (1u << 30)

/* CORB / RIRB control & status bits */
#define HDA_CORBRP_RST            (1u << 15)
#define HDA_CORBCTL_CMEIE         (1u << 0)
#define HDA_CORBCTL_RUN           (1u << 1)
#define HDA_CORBSTS_CMEI          (1u << 0)

#define HDA_RIRBWP_RST            (1u << 15)
#define HDA_RIRBCTL_RINTCTL       (1u << 0)
#define HDA_RIRBCTL_RUN           (1u << 1)
#define HDA_RIRBCTL_OIC           (1u << 2)
#define HDA_RIRBSTS_RINTFL        (1u << 0)
#define HDA_RIRBSTS_RIRBOIS       (1u << 2)

/* ICIS bits */
#define HDA_ICIS_ICB              (1u << 0)
#define HDA_ICIS_IRV              (1u << 1)

/* Stream Descriptor CTL bits */
#define HDA_SD_CTL_SRST           (1u << 0)
#define HDA_SD_CTL_RUN            (1u << 1)
#define HDA_SD_CTL_IOCE           (1u << 2)
#define HDA_SD_CTL_FEIE           (1u << 3)
#define HDA_SD_CTL_DEIE           (1u << 4)
#define HDA_SD_CTL_STRM_SHIFT     20u
#define HDA_SD_CTL_STRM_MASK      (0xFu << 20)

/* Stream Descriptor STS bits */
#define HDA_SD_STS_BCIS           (1u << 2)
#define HDA_SD_STS_FIFOE          (1u << 3)
#define HDA_SD_STS_DESE           (1u << 4)
#define HDA_SD_STS_FIFORDY        (1u << 5)

/* Stream Format (SD_FMT) bitfields */
#define HDA_FMT_BASE_44K1         (1u << 14)
#define HDA_FMT_MULT_SHIFT        11u
#define HDA_FMT_MULT_MASK         0x7u
#define HDA_FMT_DIV_SHIFT         8u
#define HDA_FMT_DIV_MASK          0x7u
#define HDA_FMT_BITS_SHIFT        4u
#define HDA_FMT_BITS_MASK         0x7u
#define HDA_FMT_CHAN_MASK         0xFu

#define HDA_FMT_BITS_8            0u
#define HDA_FMT_BITS_16           1u
#define HDA_FMT_BITS_20           2u
#define HDA_FMT_BITS_24           3u
#define HDA_FMT_BITS_32           4u

/* HDA Codec Verb IDs (12-bit and 4-bit forms) */
#define HDA_VERB_GET_PARAMETER            0xF00u
#define HDA_VERB_GET_CONN_SELECT          0xF01u
#define HDA_VERB_SET_CONN_SELECT          0x701u
#define HDA_VERB_GET_CONN_LIST            0xF02u
#define HDA_VERB_GET_PROC_STATE           0xF03u
#define HDA_VERB_SET_PROC_STATE           0x703u
#define HDA_VERB_GET_POWER_STATE          0xF05u
#define HDA_VERB_SET_POWER_STATE          0x705u
#define HDA_VERB_GET_CONV                 0xF06u
#define HDA_VERB_SET_CHANNEL_STREAMID     0x706u
#define HDA_VERB_GET_PIN_WIDGET_CTL       0xF07u
#define HDA_VERB_SET_PIN_WIDGET_CTL       0x707u
#define HDA_VERB_GET_UNSOL_ENABLE         0xF08u
#define HDA_VERB_SET_UNSOL_ENABLE         0x708u
#define HDA_VERB_GET_PIN_SENSE            0xF09u
#define HDA_VERB_SET_PIN_SENSE            0x709u
#define HDA_VERB_GET_EAPD_BTL             0xF0Cu
#define HDA_VERB_SET_EAPD_BTL             0x70Cu
#define HDA_VERB_GET_DIGI_CONV            0xF0Du
#define HDA_VERB_GET_CONFIG_DEFAULT       0xF1Cu
#define HDA_VERB_SET_CONFIG_DEFAULT_0     0x71Cu
#define HDA_VERB_SET_CONFIG_DEFAULT_1     0x71Du
#define HDA_VERB_SET_CONFIG_DEFAULT_2     0x71Eu
#define HDA_VERB_SET_CONFIG_DEFAULT_3     0x71Fu
#define HDA_VERB_GET_STRIPE_CTL           0xF24u
#define HDA_VERB_SET_STRIPE_CTL           0x724u
#define HDA_VERB_FUNCTION_RESET           0x7FFu

/* 4-bit verb IDs (bits 19:16 of command) */
#define HDA_VERB4_GET_CONV_FMT            0xAu
#define HDA_VERB4_SET_CONV_FMT            0x2u
#define HDA_VERB4_GET_AMP_GAIN_MUTE       0xBu
#define HDA_VERB4_SET_AMP_GAIN_MUTE       0x3u

/* Parameter IDs for GET_PARAMETER (0xF00) */
#define HDA_PARAM_VENDOR_ID               0x00u
#define HDA_PARAM_REV_ID                  0x02u
#define HDA_PARAM_SUB_NODE_COUNT          0x04u
#define HDA_PARAM_FUNC_GROUP_TYPE         0x05u
#define HDA_PARAM_AUDIO_FG_CAPS           0x08u
#define HDA_PARAM_AUDIO_WIDGET_CAPS       0x09u
#define HDA_PARAM_PCM_RATES_SIZES         0x0Au
#define HDA_PARAM_STREAM_FORMATS          0x0Bu
#define HDA_PARAM_PIN_CAPS                0x0Cu
#define HDA_PARAM_AMP_IN_CAPS             0x0Du
#define HDA_PARAM_CONN_LIST_LEN           0x0Eu
#define HDA_PARAM_POWER_STATES            0x0Fu
#define HDA_PARAM_PROC_CAPS               0x10u
#define HDA_PARAM_GPIO_COUNT              0x11u
#define HDA_PARAM_AMP_OUT_CAPS            0x12u
#define HDA_PARAM_VOL_KNOB_CAPS           0x13u

/* Supported PCM rates/sizes bits (HDA 1.0a 7.3.4.7) */
#define HDA_PCM_RATE_44100                (1u << 5)
#define HDA_PCM_RATE_48000                (1u << 6)
#define HDA_PCM_RATE_96000                (1u << 8)
#define HDA_PCM_SIZE_16                   (1u << 17)
#define HDA_PCM_SIZE_24                   (1u << 19)
#define HDA_PCM_SIZE_32                   (1u << 20)

/* Buffer Descriptor List (BDL) Entry — 16 bytes in Guest RAM */
typedef struct __attribute__((packed)) {
    uint64_t addr;
    uint32_t length;
    uint32_t ioc;
} HdaBdlEntry;

#endif /* NT_HDA_DEFS_H */
