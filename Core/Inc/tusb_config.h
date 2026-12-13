/**
 * @file tusb_config.h
 * @brief TinyUSB configuration for USB-I2S_Bridge (STM32F411CEU6, UAC 1.0
 *        Speaker + Explicit Feedback on OTG_FS PHY).
 */

#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "usb_descriptors.h"

//--------------------------------------------------------------------
// Common Configuration
//--------------------------------------------------------------------
#define CFG_TUSB_MCU              OPT_MCU_STM32F4
#define CFG_TUSB_OS               OPT_OS_NONE
#define CFG_TUSB_DEBUG            0

// STM32F411 has a single OTG_FS peripheral (PA11/PA12), mapped to rhport 0.
#define CFG_TUSB_RHPORT0_MODE     (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN        __attribute__((aligned(4)))

//--------------------------------------------------------------------
// Device Configuration
//--------------------------------------------------------------------
#define CFG_TUD_ENABLED           1
#define CFG_TUD_MAX_SPEED         OPT_MODE_FULL_SPEED
#define CFG_TUD_ENDPOINT0_SIZE    64

// VBUS sensing pin (PA9) is not connected on BlackPill / bridge hardware.
#define CFG_TUD_VBUS_DETECT_HW    0

//--------------------------------------------------------------------
// Class Configuration
//--------------------------------------------------------------------
#define CFG_TUD_AUDIO             1
#define CFG_TUD_CDC               0
#define CFG_TUD_MSC               0
#define CFG_TUD_HID               0
#define CFG_TUD_MIDI              0
#define CFG_TUD_VENDOR            0

//--------------------------------------------------------------------
// Audio Class Configuration (UAC 1.0 Speaker + Explicit Feedback)
//--------------------------------------------------------------------
#define CFG_TUD_AUDIO_CTRL_BUF_SZ                       64

#define CFG_TUD_AUDIO_ENABLE_EP_OUT                     1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP                1
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX \
  TUD_AUDIO_EP_SIZE(false, BRIDGE_USB_AUDIO_SAMPLE_RATE, \
                    BRIDGE_USB_AUDIO_BYTES_PER_SAMPLE_RX, \
                    BRIDGE_USB_AUDIO_N_CHANNELS_RX)
// 4x max packet size for jitter absorption (784 B).
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ           (4 * CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX)

#define CFG_TUD_AUDIO_ENABLE_EP_IN                      0
#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP               0

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
