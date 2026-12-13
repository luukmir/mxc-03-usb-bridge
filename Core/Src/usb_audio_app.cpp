/**
 * @file usb_audio_app.cpp
 * @brief TinyUSB UAC 1.0 Speaker control callbacks, ISO OUT playback path,
 *        TIM3-referenced Explicit Feedback synchronization, and ASRC integration.
 */

#include "usb_audio_app.hpp"
#include "audio_resampler.hpp"
#include "audio_ring_buffer.hpp"
#include "stm32f4xx_hal.h"
#include "tusb.h"
#include "usb_descriptors.h"

#include <atomic>
#include <cstring>

#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define USB_HOT_FN __attribute__((optimize("O2")))
#else
#define USB_HOT_FN
#endif

UsbAudio::DebugState gUsbAudioDbg{};

namespace {
constexpr uint8_t ChannelCountWithMaster{3U}; // 0: Master, 1: Left, 2: Right
constexpr uint32_t BytesPerStereoFrame{BRIDGE_USB_AUDIO_N_CHANNELS_RX *
                                       BRIDGE_USB_AUDIO_BYTES_PER_SAMPLE_RX};
constexpr size_t MaxRxPacketSamples{CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX /
                                    sizeof(int16_t)};

// Explicit feedback constants (16.16 fixed-point; TinyUSB converts to 10.14
// 3-byte format automatically for UAC 1.0 Full-Speed).
constexpr uint32_t FeedbackNominalQ16{
    (BRIDGE_USB_AUDIO_SAMPLE_RATE / 1000U) << 16};
constexpr uint32_t FeedbackMinQ16{
    ((BRIDGE_USB_AUDIO_SAMPLE_RATE / 1000U) - 1U) << 16};
constexpr uint32_t FeedbackMaxQ16{
    ((BRIDGE_USB_AUDIO_SAMPLE_RATE / 1000U) + 1U) << 16};

// TIM3 counts external I2S1 LRCLK (48 kHz) on TI1FP1. Measure over 32 RX frames.
constexpr uint32_t Tim3MeasureWindowFrames{32U};
constexpr uint16_t Tim3DiffMinValid{1408U}; // ~44 kHz
constexpr uint16_t Tim3DiffMaxValid{1664U}; // ~52 kHz

// Target ring buffer fill level matches AudioRingBuffer::read() ready threshold
// (RingBufferSamples / 2 samples = RingBufferSamples / 4 stereo frames = 512).
constexpr int32_t RxTargetFrames{
    static_cast<int32_t>(UsbAudio::RingBufferSamples / 4U)};
constexpr int32_t RxFineZoneFrames{32};
constexpr int32_t TrimCoarseClampQ16{16384}; // +/-0.25 samples/ms
constexpr int32_t TrimFineClampQ16{64};      // +/-0.001 samples/ms

struct FeatureUnitState {
  uint8_t mute[ChannelCountWithMaster]{0U, 0U, 0U};
  int16_t volumeDb256[ChannelCountWithMaster]{0, 0, 0};
};

struct FeedbackState {
  uint32_t baseRateQ16{FeedbackNominalQ16};
  int32_t trimQ16{0};
  uint16_t lastTim3Cnt{0U};
  uint32_t windowCnt{0U};
  bool tim3Initialized{false};
};

FeatureUnitState spkFeature{};
FeedbackState fbState{};
AudioRingBuffer<int16_t, UsbAudio::RingBufferSamples> usbRxBuffer{};
AudioResampler::Controller usbResampler{};
uint32_t currentSampleRate{BRIDGE_USB_AUDIO_SAMPLE_RATE};

std::atomic<bool> spkStreaming{false};
std::atomic<bool> linkLocked{false};
uint8_t activeSpkAlt{0U};
uint8_t suspendedSpkAlt{0U};

// Precomputed Q15 gains updated in Thread mode (EP0 control) and read in
// Priority-2 I2S TX DMA ISR (32-bit aligned single-instruction LDR/STR).
volatile uint32_t spkGainLeftQ15{VolumeCurve::Q15Unity};
volatile uint32_t spkGainRightQ15{VolumeCurve::Q15Unity};

int16_t clampVolumeDb256(int16_t vol) {
  if (vol < UsbAudio::VolumeMinDb256) {
    return UsbAudio::VolumeMinDb256;
  }
  if (vol > UsbAudio::VolumeMaxDb256) {
    return UsbAudio::VolumeMaxDb256;
  }
  return vol;
}

uint32_t computeChannelGainQ15(const FeatureUnitState &fu, uint8_t chIndex) {
  if (fu.mute[0] != 0U || fu.mute[chIndex] != 0U) {
    return 0U;
  }

  const int32_t totalDb256 = static_cast<int32_t>(fu.volumeDb256[0]) +
                             static_cast<int32_t>(fu.volumeDb256[chIndex]);
  int16_t clampedDb256 = 0;
  if (totalDb256 <= UsbAudio::VolumeMinDb256) {
    return 0U;
  }
  if (totalDb256 >= UsbAudio::VolumeMaxDb256) {
    clampedDb256 = UsbAudio::VolumeMaxDb256;
  } else {
    clampedDb256 = static_cast<int16_t>(totalDb256);
  }
  return VolumeCurve::db256ToQ15(clampedDb256);
}

void updateFeatureGains() {
  spkGainLeftQ15 = computeChannelGainQ15(spkFeature, 1U);
  spkGainRightQ15 = computeChannelGainQ15(spkFeature, 2U);
}

void syncDebugMirror() {
  gUsbAudioDbg.spkMuteMaster = spkFeature.mute[0];
  gUsbAudioDbg.spkVolMasterDb256 = spkFeature.volumeDb256[0];
  gUsbAudioDbg.currentSampleRate = currentSampleRate;
}

void resetFeatureState() {
  spkFeature = FeatureUnitState{};
  updateFeatureGains();
  syncDebugMirror();
}

void recordUnsupported(uint8_t entityOrEp, uint8_t ctrlSel, uint8_t bRequest) {
  ++gUsbAudioDbg.ctrlUnsupportedCnt;
  gUsbAudioDbg.lastUnsupportedEntity = entityOrEp;
  gUsbAudioDbg.lastUnsupportedSel = ctrlSel;
  gUsbAudioDbg.lastUnsupportedReq = bRequest;
}

void resetFeedbackState() {
  fbState.baseRateQ16 = FeedbackNominalQ16;
  fbState.trimQ16 = 0;
  fbState.lastTim3Cnt = static_cast<uint16_t>(TIM3->CNT);
  fbState.windowCnt = 0U;
  fbState.tim3Initialized = false;

  gUsbAudioDbg.tim3Diff32ms = 0U;
  gUsbAudioDbg.measuredHz = BRIDGE_USB_AUDIO_SAMPLE_RATE;
  gUsbAudioDbg.fbValueQ16 = FeedbackNominalQ16;
  gUsbAudioDbg.fbTrimQ16 = 0;
}

void stopSpeakerStream() {
  // Clear streaming flag first so Priority-2 I2S DMA ISR stops reading and
  // Priority-1 USB RX ISR stops writing before Thread mode resets state.
  spkStreaming.store(false, std::memory_order_release);
  __DMB();
  usbRxBuffer.reset();
  usbResampler.requestReset();
  fbState.trimQ16 = 0;
  fbState.tim3Initialized = false;
  fbState.windowCnt = 0U;

  activeSpkAlt = 0U;
  gUsbAudioDbg.spkAlt = 0U;
  gUsbAudioDbg.rxAvailFrames = 0U;
  gUsbAudioDbg.fbTrimQ16 = 0;
}

void startSpeakerStream(uint8_t alt) {
  spkStreaming.store(false, std::memory_order_release);
  __DMB();
  usbRxBuffer.reset();
  usbRxBuffer.clearStats();
  usbResampler.requestReset();
  resetFeedbackState();

  // Prime Feedback EP immediately so AppleUSBAudio receives valid feedback on
  // the very first polling opportunity (prevents silent first-playback quirk).
  tud_audio_fb_set(FeedbackNominalQ16);

  activeSpkAlt = alt;
  gUsbAudioDbg.spkAlt = alt;
  gUsbAudioDbg.rxAvailFrames = 0U;
  gUsbAudioDbg.rxOverrunCnt = 0U;
  gUsbAudioDbg.rxUnderrunCnt = 0U;

  spkStreaming.store(true, std::memory_order_release);
}

uint32_t clampFeedbackQ16(int32_t fbQ16) {
  if (fbQ16 < static_cast<int32_t>(FeedbackMinQ16)) {
    return FeedbackMinQ16;
  }
  if (fbQ16 > static_cast<int32_t>(FeedbackMaxQ16)) {
    return FeedbackMaxQ16;
  }
  return static_cast<uint32_t>(fbQ16);
}

USB_HOT_FN void updateFeedbackOnRxPacket() {
  // 1. Hardware I2S1 LRCLK rate measurement via TIM3 over 32 USB RX frames.
  const uint16_t currentTim3Cnt = static_cast<uint16_t>(TIM3->CNT);
  if (!fbState.tim3Initialized) {
    fbState.lastTim3Cnt = currentTim3Cnt;
    fbState.windowCnt = 0U;
    fbState.tim3Initialized = true;
  } else {
    ++fbState.windowCnt;
    if (fbState.windowCnt >= Tim3MeasureWindowFrames) {
      const uint16_t diff =
          static_cast<uint16_t>(currentTim3Cnt - fbState.lastTim3Cnt);
      if (diff >= Tim3DiffMinValid && diff <= Tim3DiffMaxValid) {
        // diff edges in 32 ms -> (diff / 32) << 16 == diff << 11 in 16.16.
        const uint32_t measuredQ16 = static_cast<uint32_t>(diff) << 11;
        fbState.baseRateQ16 =
            ((fbState.baseRateQ16 * 31U) + measuredQ16) >> 5;
      }

      gUsbAudioDbg.tim3Diff32ms = diff;
      gUsbAudioDbg.measuredHz = static_cast<uint32_t>(
          (static_cast<uint64_t>(fbState.baseRateQ16) * 1000ULL) >> 16);

      fbState.lastTim3Cnt = currentTim3Cnt;
      fbState.windowCnt = 0U;
    }
  }

  // 2. Buffer fill level P-trim (active once ring buffer finishes pre-fill).
  const size_t availFrames = usbRxBuffer.getAvailableFrames();
  if (usbRxBuffer.getIsReady()) {
    const int32_t bufferError =
        static_cast<int32_t>(availFrames) - RxTargetFrames;
    int32_t rawTrimQ16 = 0;

    if (bufferError < -RxFineZoneFrames || bufferError > RxFineZoneFrames) {
      rawTrimQ16 = -(bufferError * 96);
      if (rawTrimQ16 > TrimCoarseClampQ16) {
        rawTrimQ16 = TrimCoarseClampQ16;
      } else if (rawTrimQ16 < -TrimCoarseClampQ16) {
        rawTrimQ16 = -TrimCoarseClampQ16;
      }
    } else {
      rawTrimQ16 = -(bufferError * 64) / 128;
      if (rawTrimQ16 > TrimFineClampQ16) {
        rawTrimQ16 = TrimFineClampQ16;
      } else if (rawTrimQ16 < -TrimFineClampQ16) {
        rawTrimQ16 = -TrimFineClampQ16;
      }
    }

    fbState.trimQ16 = (fbState.trimQ16 * 7 + rawTrimQ16) / 8;
  } else {
    fbState.trimQ16 = 0;
  }

  const uint32_t finalFbQ16 = clampFeedbackQ16(
      static_cast<int32_t>(fbState.baseRateQ16) + fbState.trimQ16);
  if (!usbResampler.isFeedbackPollDisabled()) {
    tud_audio_fb_set(finalFbQ16);
  }

  gUsbAudioDbg.rxAvailFrames = static_cast<uint32_t>(availFrames);
  gUsbAudioDbg.rxOverrunCnt = usbRxBuffer.getOverrunCount();
  gUsbAudioDbg.rxUnderrunCnt = usbRxBuffer.getUnderrunCount();
  gUsbAudioDbg.fbValueQ16 = finalFbQ16;
  gUsbAudioDbg.fbTrimQ16 = fbState.trimQ16;
}

bool handleFeatureUnitGet(uint8_t rhport,
                          tusb_control_request_t const *pRequest,
                          FeatureUnitState &fu) {
  const uint8_t rawChannel = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);
  const uint8_t channelNum = (rawChannel == 0xFFU) ? 0U : rawChannel;

  if (channelNum >= ChannelCountWithMaster) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->bRequest == AUDIO10_CS_REQ_GET_CUR) {
      uint8_t muteVal = fu.mute[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &muteVal,
                                                        sizeof(muteVal));
    }
    return false;

  case AUDIO10_FU_CTRL_VOLUME:
    switch (pRequest->bRequest) {
    case AUDIO10_CS_REQ_GET_CUR: {
      int16_t cur = fu.volumeDb256[channelNum];
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest, &cur,
                                                        sizeof(cur));
    }
    case AUDIO10_CS_REQ_GET_MIN: {
      int16_t minVol = UsbAudio::VolumeMinDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &minVol,
                                                        sizeof(minVol));
    }
    case AUDIO10_CS_REQ_GET_MAX: {
      int16_t maxVol = UsbAudio::VolumeMaxDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &maxVol,
                                                        sizeof(maxVol));
    }
    case AUDIO10_CS_REQ_GET_RES: {
      int16_t resVol = UsbAudio::VolumeResDb256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, pRequest,
                                                        &resVol,
                                                        sizeof(resVol));
    }
    default:
      return false;
    }

  default:
    return false;
  }
}

bool handleFeatureUnitSet(tusb_control_request_t const *pRequest,
                          uint8_t const *pBuff, FeatureUnitState &fu) {
  const uint8_t rawChannel = TU_U16_LOW(pRequest->wValue);
  const uint8_t ctrlSel = TU_U16_HIGH(pRequest->wValue);
  const uint8_t channelNum = (rawChannel == 0xFFU) ? 0U : rawChannel;

  if (channelNum >= ChannelCountWithMaster ||
      pRequest->bRequest != AUDIO10_CS_REQ_SET_CUR) {
    return false;
  }

  switch (ctrlSel) {
  case AUDIO10_FU_CTRL_MUTE:
    if (pRequest->wLength != 1U) {
      return false;
    }
    fu.mute[channelNum] = (pBuff[0] != 0U) ? 1U : 0U;
    if (rawChannel == 0xFFU) {
      fu.mute[1] = 0U;
      fu.mute[2] = 0U;
    }
    updateFeatureGains();
    syncDebugMirror();
    return true;

  case AUDIO10_FU_CTRL_VOLUME:
    if (pRequest->wLength != 2U) {
      return false;
    }
    fu.volumeDb256[channelNum] =
        clampVolumeDb256(static_cast<int16_t>(tu_unaligned_read16(pBuff)));
    if (rawChannel == 0xFFU) {
      fu.volumeDb256[1] = 0;
      fu.volumeDb256[2] = 0;
    }
    updateFeatureGains();
    syncDebugMirror();
    return true;

  default:
    return false;
  }
}
} // namespace

namespace UsbAudio {
bool isSpeakerStreaming() {
  return spkStreaming.load(std::memory_order_acquire);
}

bool isSpeakerMuted() {
  return (spkFeature.mute[0] != 0U) ||
         (spkFeature.mute[1] != 0U && spkFeature.mute[2] != 0U);
}

int16_t getSpeakerVolumeDb256() { return spkFeature.volumeDb256[0]; }

uint32_t getSpeakerGainLeftQ15() { return spkGainLeftQ15; }

uint32_t getSpeakerGainRightQ15() { return spkGainRightQ15; }

void setLinkLocked(bool locked) {
  linkLocked.store(locked, std::memory_order_release);
}

void resetRxPath() {
  linkLocked.store(false, std::memory_order_release);
  __DMB();
  usbRxBuffer.reset();
  usbResampler.requestReset();
}

USB_HOT_FN void processSpeakerBlock(int16_t *outInterleaved,
                                    uint32_t numFrames) {
  if (!spkStreaming.load(std::memory_order_acquire)) {
    std::memset(outInterleaved, 0,
                static_cast<size_t>(numFrames) * 2U * sizeof(int16_t));
    return;
  }
  usbResampler.processBlock(usbRxBuffer, outInterleaved, numFrames);
}
} // namespace UsbAudio

//--------------------------------------------------------------------+
// TinyUSB Device & Audio Class Callbacks (C Linkage)
//--------------------------------------------------------------------+
extern "C" {

void tud_mount_cb(void) {
  suspendedSpkAlt = 0U;
  resetFeatureState();
  gUsbAudioDbg.mounted = 1U;
  gUsbAudioDbg.suspended = 0U;
  ++gUsbAudioDbg.mountCnt;
}

void tud_umount_cb(void) {
  suspendedSpkAlt = 0U;
  stopSpeakerStream();
  resetFeatureState();
  gUsbAudioDbg.mounted = 0U;
  ++gUsbAudioDbg.umountCnt;
}

void tud_suspend_cb(bool remote_wakeup_en) {
  (void)remote_wakeup_en;
  // Remember active alternate setting so Resume works even if the host does
  // not re-issue SET_INTERFACE(1, 1) after USB Selective Suspend / sleep.
  suspendedSpkAlt = activeSpkAlt;
  stopSpeakerStream();
  gUsbAudioDbg.suspended = 1U;
}

void tud_resume_cb(void) {
  gUsbAudioDbg.suspended = 0U;
  if (suspendedSpkAlt != 0U) {
    const uint8_t alt = suspendedSpkAlt;
    suspendedSpkAlt = 0U;
    startSpeakerStream(alt);
  }
}

bool tud_audio_set_itf_cb(uint8_t rhport,
                          tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  const uint8_t alt = tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.setItfCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    suspendedSpkAlt = 0U;
    if (alt != 0U) {
      startSpeakerStream(alt);
    } else {
      stopSpeakerStream();
    }
  }
  return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport,
                                   tusb_control_request_t const *p_request) {
  (void)rhport;
  const uint8_t itf = tu_u16_low(p_request->wIndex);
  (void)tu_u16_low(p_request->wValue);

  ++gUsbAudioDbg.closeEpCnt;
  if (itf == ITF_NUM_AUDIO_STREAMING_SPK) {
    stopSpeakerStream();
  }
  return true;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request,
                             uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
      p_request->wLength == 3U) {
    const uint32_t requestedRate =
        static_cast<uint32_t>(pBuff[0]) |
        (static_cast<uint32_t>(pBuff[1]) << 8) |
        (static_cast<uint32_t>(pBuff[2]) << 16);
    if (requestedRate == BRIDGE_USB_AUDIO_SAMPLE_RATE) {
      currentSampleRate = requestedRate;
      syncDebugMirror();
      return true;
    }
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport,
                             tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  if (ctrlSel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
      p_request->bRequest == AUDIO10_CS_REQ_GET_CUR) {
    uint8_t freq[3] = {
        static_cast<uint8_t>(currentSampleRate & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 8) & 0xFFU),
        static_cast<uint8_t>((currentSampleRate >> 16) & 0xFFU),
    };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, freq,
                                                      sizeof(freq));
  }

  recordUnsupported(TU_U16_LOW(p_request->wIndex), ctrlSel,
                    p_request->bRequest);
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request,
                                 uint8_t *pBuff) {
  (void)rhport;
  ++gUsbAudioDbg.ctrlSetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  if (entityId == UAC1_ENTITY_SPK_FEATURE_UNIT &&
      handleFeatureUnitSet(p_request, pBuff, spkFeature)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport,
                                 tusb_control_request_t const *p_request) {
  ++gUsbAudioDbg.ctrlGetCnt;

  const uint8_t entityId = TU_U16_HIGH(p_request->wIndex);
  if (entityId == UAC1_ENTITY_SPK_FEATURE_UNIT &&
      handleFeatureUnitGet(rhport, p_request, spkFeature)) {
    return true;
  }

  recordUnsupported(entityId, TU_U16_HIGH(p_request->wValue),
                    p_request->bRequest);
  return false;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf,
                                  audio_feedback_params_t *feedback_param) {
  (void)func_id;
  (void)alt_itf;
  // Manual feedback via tud_audio_fb_set(): combines TIM3 LRCLK measurement
  // with usbRxBuffer fill-level trim in tud_audio_rx_done_isr().
  feedback_param->method = AUDIO_FEEDBACK_METHOD_DISABLED;
  feedback_param->sample_freq = currentSampleRate;
}

bool tud_audio_fb_done_isr(uint8_t func_id, bool success) {
  (void)func_id;
  if (!spkStreaming.load(std::memory_order_acquire)) {
    return true;
  }

  if (success) {
    usbResampler.onUsbFbAck();
    return true;
  }

  usbResampler.onUsbFbIncomplete();
  // Once confirmed that the host never polls Feedback EP 0x81 (e.g. Switch),
  // stop re-arming ep_fb to eliminate useless DWC2 IISOIXFR retries/disables.
  return !usbResampler.isFeedbackPollDisabled();
}

void dcd_dwc2_iso_out_incomplete_cb(uint8_t rhport, uint8_t epnum) {
  (void)rhport;
  if (epnum == (EPNUM_AUDIO_OUT & 0x0FU) &&
      spkStreaming.load(std::memory_order_acquire)) {
    usbResampler.onUsbIsoOutIncomplete();
  }
}

USB_HOT_FN bool tud_audio_rx_done_isr(uint8_t rhport, uint16_t n_bytes_received,
                                      uint8_t func_id, uint8_t ep_out,
                                      uint8_t cur_alt_setting) {
  (void)rhport;
  (void)func_id;
  (void)ep_out;

  ++gUsbAudioDbg.rxPacketCnt;

  const bool active =
      (cur_alt_setting != 0U) && spkStreaming.load(std::memory_order_acquire);
  const bool canWriteRing =
      active && linkLocked.load(std::memory_order_acquire);

  if (n_bytes_received == 0U) {
    ++gUsbAudioDbg.rxZlpCnt;
    if (active) {
      updateFeedbackOnRxPacket();
    }
    return true;
  }

  int16_t rxPacketBuf[MaxRxPacketSamples];
  bool hasNonZero = false;
  bool wroteAudioPacket = false;

  while (true) {
    const uint16_t availBytes = tud_audio_available();
    const uint16_t alignedBytes =
        static_cast<uint16_t>(availBytes & ~(BytesPerStereoFrame - 1U));
    if (alignedBytes == 0U) {
      break;
    }

    const uint16_t chunkBytes =
        (alignedBytes > sizeof(rxPacketBuf))
            ? static_cast<uint16_t>(sizeof(rxPacketBuf))
            : alignedBytes;
    const uint16_t bytesRead = tud_audio_read(rxPacketBuf, chunkBytes);
    const size_t sampleCount = bytesRead / sizeof(int16_t);
    if (sampleCount == 0U) {
      break;
    }

    gUsbAudioDbg.rxBytesTotal += bytesRead;

    if (canWriteRing) {
      usbRxBuffer.write(rxPacketBuf, sampleCount);
      wroteAudioPacket = true;

      if (!hasNonZero) {
        for (size_t i = 0U; i < sampleCount; ++i) {
          if (rxPacketBuf[i] != 0) {
            hasNonZero = true;
            break;
          }
        }
      }
    }
  }

  // Discard any unexpected sub-frame residual bytes (< 4 bytes) to preserve
  // stereo int16 alignment across packets.
  const uint16_t residualBytes = tud_audio_available();
  if (residualBytes > 0U && residualBytes < BytesPerStereoFrame) {
    uint8_t trash[BytesPerStereoFrame];
    (void)tud_audio_read(trash, residualBytes);
  }

  if (hasNonZero) {
    ++gUsbAudioDbg.rxNonZeroPacketCnt;
  }

  if (wroteAudioPacket) {
    usbResampler.onUsbRxPacket();
  }

  if (active) {
    updateFeedbackOnRxPacket();
  }

  return true;
}

} // extern "C"
