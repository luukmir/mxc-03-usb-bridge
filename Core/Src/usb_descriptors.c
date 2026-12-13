/**
 * @file usb_descriptors.c
 * @brief UAC 1.0 Speaker + Explicit Feedback USB descriptors for STM32F411
 *        USB-I2S Bridge.
 */

#include "usb_descriptors.h"
#include "stm32f4xx.h"
#include "tusb.h"
#include <string.h>

//--------------------------------------------------------------------+
// Device Descriptor
//--------------------------------------------------------------------+
static tusb_desc_device_t const desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor = 0x0483,  // STMicroelectronics VID (development)
    .idProduct = 0x5740, // USB-I2S_Bridge PID (distinct from MXC-03 Main 0x5731)
    .bcdDevice = 0x0300, // Rev 3.00 (TinyUSB stack)

    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,

    .bNumConfigurations = 0x01,
};

uint8_t const *tud_descriptor_device_cb(void) {
  return (uint8_t const *)&desc_device;
}

//--------------------------------------------------------------------+
// Configuration Descriptor (UAC 1.0 Speaker + Explicit Feedback)
//--------------------------------------------------------------------+
#define BRIDGE_UAC1_AC_ENTITIES_LEN \
  (TUD_AUDIO10_DESC_INPUT_TERM_LEN + \
   TUD_AUDIO10_DESC_FEATURE_UNIT_LEN(BRIDGE_USB_AUDIO_N_CHANNELS_RX) + \
   TUD_AUDIO10_DESC_OUTPUT_TERM_LEN)

#define BRIDGE_UAC1_AUDIO_DESC_LEN \
  (TUD_AUDIO10_DESC_STD_AC_LEN + \
   TUD_AUDIO10_DESC_CS_AC_LEN(1) + \
   BRIDGE_UAC1_AC_ENTITIES_LEN + \
   /* Interface 1: Speaker AS Alt 0 + Alt 1 (OUT + Feedback IN) */ \
   TUD_AUDIO10_DESC_STD_AS_LEN + \
   TUD_AUDIO10_DESC_STD_AS_LEN + \
   TUD_AUDIO10_DESC_CS_AS_INT_LEN + \
   TUD_AUDIO10_DESC_TYPE_I_FORMAT_LEN(1) + \
   TUD_AUDIO10_DESC_STD_AS_ISO_EP_LEN + \
   TUD_AUDIO10_DESC_CS_AS_ISO_EP_LEN + \
   TUD_AUDIO10_DESC_STD_AS_ISO_SYNC_EP_LEN)

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + BRIDGE_UAC1_AUDIO_DESC_LEN)

static uint8_t const desc_configuration[] = {
    // Configuration Descriptor (Bus Powered, 100 mA)
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

    //---------------- AudioControl Interface (ITF 0) ----------------//
    TUD_AUDIO10_DESC_STD_AC(ITF_NUM_AUDIO_CONTROL, 0x00, 0x00),
    TUD_AUDIO10_DESC_CS_AC(0x0100, BRIDGE_UAC1_AC_ENTITIES_LEN,
                           ITF_NUM_AUDIO_STREAMING_SPK),

    // Speaker Path: USB Streaming (0x01) -> Feature Unit (0x02) -> Speaker Out (0x03)
    TUD_AUDIO10_DESC_INPUT_TERM(
        UAC1_ENTITY_SPK_INPUT_TERMINAL,
        AUDIO_TERM_TYPE_USB_STREAMING,
        0x00,
        BRIDGE_USB_AUDIO_N_CHANNELS_RX,
        AUDIO10_CHANNEL_CONFIG_LEFT_FRONT | AUDIO10_CHANNEL_CONFIG_RIGHT_FRONT,
        0x00, 0x00),
    TUD_AUDIO10_DESC_FEATURE_UNIT(
        UAC1_ENTITY_SPK_FEATURE_UNIT,
        UAC1_ENTITY_SPK_INPUT_TERMINAL,
        0x00,
        (AUDIO10_FU_CONTROL_BM_MUTE | AUDIO10_FU_CONTROL_BM_VOLUME),
        (AUDIO10_FU_CONTROL_BM_MUTE | AUDIO10_FU_CONTROL_BM_VOLUME),
        (AUDIO10_FU_CONTROL_BM_MUTE | AUDIO10_FU_CONTROL_BM_VOLUME)),
    TUD_AUDIO10_DESC_OUTPUT_TERM(
        UAC1_ENTITY_SPK_OUTPUT_TERMINAL,
        AUDIO_TERM_TYPE_OUT_DESKTOP_SPEAKER,
        0x00,
        UAC1_ENTITY_SPK_FEATURE_UNIT,
        0x00),

    //---------------- Speaker AudioStreaming (ITF 1) ----------------//
    // Alt 0: Zero Bandwidth
    TUD_AUDIO10_DESC_STD_AS_INT(ITF_NUM_AUDIO_STREAMING_SPK, 0x00, 0x00, 0x00),
    // Alt 1: Operational (48 kHz / 16-bit / Stereo, Async OUT + Explicit Feedback IN)
    TUD_AUDIO10_DESC_STD_AS_INT(ITF_NUM_AUDIO_STREAMING_SPK, 0x01, 0x02, 0x00),
    TUD_AUDIO10_DESC_CS_AS_INT(UAC1_ENTITY_SPK_INPUT_TERMINAL, 0x01,
                               AUDIO10_DATA_FORMAT_TYPE_I_PCM),
    TUD_AUDIO10_DESC_TYPE_I_FORMAT(BRIDGE_USB_AUDIO_N_CHANNELS_RX,
                                   BRIDGE_USB_AUDIO_BYTES_PER_SAMPLE_RX,
                                   BRIDGE_USB_AUDIO_BITS_PER_SAMPLE_RX,
                                   BRIDGE_USB_AUDIO_SAMPLE_RATE),
    TUD_AUDIO10_DESC_STD_AS_ISO_EP(
        EPNUM_AUDIO_OUT,
        (uint8_t)((uint8_t)TUSB_XFER_ISOCHRONOUS |
                  (uint8_t)TUSB_ISO_EP_ATT_ASYNCHRONOUS),
        CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX,
        0x01,
        EPNUM_AUDIO_FB),
    TUD_AUDIO10_DESC_CS_AS_ISO_EP(AUDIO10_CS_AS_ISO_DATA_EP_ATT_SAMPLING_FRQ,
                                  AUDIO10_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_UNDEFINED,
                                  0x0000),
    // bRefresh = 0 (1 ms) required by TinyUSB DWC2 driver so interval matches bInterval=1.
    TUD_AUDIO10_DESC_STD_AS_ISO_SYNC_EP(EPNUM_AUDIO_FB, 0x00),
};

TU_VERIFY_STATIC(sizeof(desc_configuration) == CONFIG_TOTAL_LEN,
                 "Configuration descriptor length mismatch");

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
  (void)index;
  return desc_configuration;
}

//--------------------------------------------------------------------+
// String Descriptors (with unique 96-bit STM32 UID serial)
//--------------------------------------------------------------------+
static char const *string_desc_arr[] = {
    (const char[]){0x09, 0x04}, // 0: English (0x0409)
    "MXC Project",              // 1: Manufacturer
    "MXC-03 Sub",               // 2: Product
};

static uint16_t desc_str[32 + 1];

static size_t format_uid_serial_utf16(uint16_t *dst) {
  static char const hex_digits[] = "0123456789ABCDEF";
  uint32_t const *uid = (uint32_t const *)UID_BASE;
  size_t pos = 0U;

  for (size_t word = 0U; word < 3U; ++word) {
    uint32_t v = uid[word];
    for (int shift = 28; shift >= 0; shift -= 4) {
      dst[pos++] = (uint16_t)hex_digits[(v >> shift) & 0x0FU];
    }
  }
  return pos; // 24 UTF-16 code units
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void)langid;
  size_t chr_count;

  if (index == 0U) {
    memcpy(&desc_str[1], string_desc_arr[0], 2);
    chr_count = 1U;
  } else if (index == 3U) {
    chr_count = format_uid_serial_utf16(&desc_str[1]);
  } else {
    if (index >= (sizeof(string_desc_arr) / sizeof(string_desc_arr[0]))) {
      return NULL;
    }

    const char *str = string_desc_arr[index];
    chr_count = strlen(str);
    size_t const max_count = (sizeof(desc_str) / sizeof(desc_str[0])) - 1U;
    if (chr_count > max_count) {
      chr_count = max_count;
    }

    for (size_t i = 0; i < chr_count; ++i) {
      desc_str[1 + i] = (uint16_t)str[i];
    }
  }

  desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2U * chr_count + 2U));
  return desc_str;
}
