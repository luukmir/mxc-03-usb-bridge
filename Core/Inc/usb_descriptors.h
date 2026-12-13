/**
 * @file usb_descriptors.h
 * @brief UAC 1.0 Speaker + Explicit Feedback descriptor definitions for
 *        STM32F411 USB-I2S Bridge.
 */

#ifndef USB_DESCRIPTORS_H_
#define USB_DESCRIPTORS_H_

#ifdef __cplusplus
extern "C" {
#endif

//--------------------------------------------------------------------+
// Interface & Endpoint Assignments
//--------------------------------------------------------------------+
enum {
  ITF_NUM_AUDIO_CONTROL = 0,
  ITF_NUM_AUDIO_STREAMING_SPK,
  ITF_NUM_TOTAL
};

#define EPNUM_AUDIO_OUT 0x01U // Speaker ISO OUT
#define EPNUM_AUDIO_FB  0x81U // Speaker Explicit Feedback ISO IN (10.14, 3 bytes)

//--------------------------------------------------------------------+
// UAC 1.0 Audio Control Entity IDs
//--------------------------------------------------------------------+
#define UAC1_ENTITY_SPK_INPUT_TERMINAL  0x01U
#define UAC1_ENTITY_SPK_FEATURE_UNIT    0x02U
#define UAC1_ENTITY_SPK_OUTPUT_TERMINAL 0x03U

//--------------------------------------------------------------------+
// Audio Format Constants (48 kHz / 16-bit / Stereo)
//--------------------------------------------------------------------+
#define BRIDGE_USB_AUDIO_SAMPLE_RATE         48000U
#define BRIDGE_USB_AUDIO_N_CHANNELS_RX       2U
#define BRIDGE_USB_AUDIO_BYTES_PER_SAMPLE_RX 2U
#define BRIDGE_USB_AUDIO_BITS_PER_SAMPLE_RX  16U

#ifdef __cplusplus
}
#endif

#endif /* USB_DESCRIPTORS_H_ */
