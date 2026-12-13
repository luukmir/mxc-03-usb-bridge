/**
 * @file usb_audio_app.hpp
 * @brief TinyUSB UAC 1.0 Speaker + Explicit Feedback control state, audio
 *        streaming hooks, and Live Expressions diagnostics for STM32F411.
 */

#pragma once

#include "volume_curve.hpp"

#include <cstdint>

namespace UsbAudio {
constexpr uint32_t RingBufferSamples{2048U}; // 1024 stereo frames (~21.3 ms)

constexpr int16_t VolumeMinDb256{VolumeCurve::MinDb256}; // -80.0 dB (1/256 dB)
constexpr int16_t VolumeMaxDb256{VolumeCurve::MaxDb256}; //  +6.0 dB (1/256 dB)
constexpr int16_t VolumeResDb256{128};                   //   0.5 dB

/** @brief Diagnostic snapshot for STM32CubeIDE Live Expressions. */
struct DebugState {
  // USB device & UAC control state
  volatile uint32_t mounted{0U};
  volatile uint32_t suspended{0U};
  volatile uint32_t mountCnt{0U};
  volatile uint32_t umountCnt{0U};
  volatile uint32_t spkAlt{0U};
  volatile uint32_t setItfCnt{0U};
  volatile uint32_t closeEpCnt{0U};
  volatile uint32_t ctrlGetCnt{0U};
  volatile uint32_t ctrlSetCnt{0U};
  volatile uint32_t ctrlUnsupportedCnt{0U};
  volatile uint8_t lastUnsupportedEntity{0U};
  volatile uint8_t lastUnsupportedSel{0U};
  volatile uint8_t lastUnsupportedReq{0U};
  volatile uint8_t spkMuteMaster{0U};
  volatile int16_t spkVolMasterDb256{0};
  volatile uint32_t currentSampleRate{48000U};

  // Speaker playback (ISO OUT) & Explicit Feedback (ISO IN 10.14)
  volatile uint32_t rxPacketCnt{0U};
  volatile uint32_t rxNonZeroPacketCnt{0U};
  volatile uint32_t rxZlpCnt{0U};
  volatile uint32_t rxBytesTotal{0U};
  volatile uint32_t rxAvailFrames{0U};
  volatile uint32_t rxOverrunCnt{0U};
  volatile uint32_t rxUnderrunCnt{0U};
  volatile uint32_t tim3Diff32ms{0U};
  volatile uint32_t measuredHz{48000U};
  volatile uint32_t fbValueQ16{48U << 16};
  volatile int32_t fbTrimQ16{0};
};

/** @brief Query whether Speaker (OUT) interface is active (Alt 1). */
bool isSpeakerStreaming();

/** @brief Query effective Speaker mute state (master or both channels muted). */
bool isSpeakerMuted();

/** @brief Get Speaker master volume in 1/256 dB units. */
int16_t getSpeakerVolumeDb256();

/** @brief Get precomputed Q15 gain for Speaker Left channel (32768 = 0 dB). */
uint32_t getSpeakerGainLeftQ15();

/** @brief Get precomputed Q15 gain for Speaker Right channel (32768 = 0 dB). */
uint32_t getSpeakerGainRightQ15();

/**
 * @brief Update I2S LinkSync lock state from Priority-2 I2S TX DMA ISR.
 * @param locked true when H723 READY lock is active; false drops RX writes.
 */
void setLinkLocked(bool locked);

/**
 * @brief Reset RX ring buffer and ASRC state on LinkSync disconnect.
 *        Must be called after setLinkLocked(false) so Priority-1 USB ISR
 *        does not write concurrently during reset.
 */
void resetRxPath();

/**
 * @brief Consume one 1 ms stereo speaker block through AudioResampler
 *        (bit-exact bypass for PC/Apple hosts, 16-tap Kaiser polyphase FIR
 *        ASRC for Feedback-ignoring console hosts). Outputs silence when the
 *        USB speaker stream is inactive.
 * @param outInterleaved Destination buffer (numFrames * 2 int16 samples).
 * @param numFrames Number of stereo frames to generate (e.g. 48).
 */
void processSpeakerBlock(int16_t *outInterleaved, uint32_t numFrames);
} // namespace UsbAudio

/** @brief Global diagnostic variable for STM32CubeIDE Live Expressions. */
extern UsbAudio::DebugState gUsbAudioDbg;
