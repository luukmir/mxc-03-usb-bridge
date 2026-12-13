/**
 * @file audio_resampler.hpp
 * @brief Lightweight software ASRC with 2-stage USB Feedback auto-detection.
 *
 * Designed to be hardware/USB-stack independent so the same module can be
 * reused on both mxc-03-usb-bridge (STM32F411) and mxc-03-dsp (STM32H723).
 *
 * The interpolation kernel is isolated in AudioResampler::Kernel (Stage 2:
 * 16-tap Kaiser-windowed polyphase sinc FIR, 64 phases + linear interpolation)
 * cleanly decoupled from the PI loop and 2-stage Feedback mode detector.
 */

#pragma once

#include "audio_ring_buffer.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define ASRC_CTRL_HOT_FN __attribute__((optimize("O2")))
#else
#define ASRC_CTRL_HOT_FN
#endif

namespace AudioResampler {

/** @brief Operating mode of the USB-to-I2S clock synchronization controller. */
enum class SyncMode : uint8_t {
  Detecting = 0U,      ///< Initial bypass state; observing host feedback behavior
  FeedbackLocked = 1U, ///< Host honors Explicit Feedback (bit-exact bypass)
  AsrcNoFbPoll = 2U,   ///< Host never polled Feedback EP (ASRC active)
  AsrcFbIgnored = 3U   ///< Host polled Feedback EP but drifted (ASRC active)
};

/**
 * @brief Isolated interpolation kernel interface (Stage 2: 16-tap polyphase FIR).
 *
 * Uses a 16-tap Kaiser-windowed sinc FIR (beta = 8.5, 64 phases + inter-phase
 * linear interpolation, 4,160 B Flash). Phase 0 is an exact Kronecker delta
 * aligned with CenterTapOffset so Bypass -> ASRC is bit-exact and clickless.
 */
namespace Kernel {
constexpr size_t TapCount{16U};     ///< 16-tap polyphase windowed-sinc FIR (Stage 2)
constexpr size_t HistorySize{16U};  ///< Power of 2 == TapCount
constexpr size_t HistoryMask{HistorySize - 1U};
/// Center tap offset from writeIdx (8-sample constant delay) so Bypass and
/// ASRC(mu=0) align bit-for-bit.
constexpr size_t CenterTapOffset{(TapCount / 2U) + 1U};

/**
 * @brief Interpolate one channel sample at fractional offset mu in [0.0f, 1.0f).
 * @param ring Circular history buffer of size HistorySize.
 * @param writeIdx Monotonic write index (writeIdx - 1 is newest sample).
 * @param mu Fractional position between center taps [0.0f, 1.0f).
 * @return Interpolated sample in int16 scale (not yet clamped).
 */
float interpolate(const float (&ring)[HistorySize], size_t writeIdx, float mu);
/**
 * @brief Interpolate one stereo frame at fractional offset mu in [0.0f, 1.0f).
 *
 * Shares phase lookup and FIR coefficient loads across L/R channels for ~2x
 * throughput over separate mono calls.
 */
void interpolateStereo(const float (&ringL)[HistorySize],
                       const float (&ringR)[HistorySize], size_t writeIdx,
                       float mu, float &outL, float &outR);
} // namespace Kernel

/** @brief Diagnostic snapshot for STM32CubeIDE Live Expressions. */
struct DebugState {
  volatile uint8_t mode{0U};           ///< Cast of SyncMode (0..3)
  volatile uint8_t asrcActive{0U};     ///< 0: bit-exact bypass, 1: ASRC running
  volatile uint32_t rxPacketCnt{0U};   ///< USB Audio OUT packets since stream start
  volatile uint32_t fbAckCnt{0U};      ///< Feedback EP 0x81 DataIn completions
  volatile uint32_t fbIncCnt{0U};      ///< Feedback EP 0x81 IsoINIncomplete events
  volatile uint32_t isoOutIncCnt{0U};  ///< Audio OUT EP 0x01 IsoOutIncomplete events
  volatile uint32_t driftExceedMs{0U}; ///< Consecutive ms with |err| > threshold
  volatile int32_t bufAvailFrames{0};  ///< Latest ring buffer fill (frames)
  volatile int32_t bufErrorFrames{0};  ///< Latest (avail - target) in frames
  volatile uint32_t ratioPpm{1000000U};///< Current step ratio * 1e6 (1000000 = 1.0)
  volatile uint32_t overrunCnt{0U};    ///< Ring buffer write overruns
  volatile uint32_t underrunCnt{0U};   ///< Ring buffer read underruns
};

/**
 * @brief Stateful stereo ASRC + 2-stage Feedback host auto-detector.
 *
 * Threading model:
 * - onUsbRxPacket() / onUsbFbAck() / onUsbFbIncomplete() / requestReset()
 *   are wait-free and safe to call from USB ISR or Thread context.
 * - processBlock() runs exclusively in the 1 ms I2S/SAI audio DMA ISR.
 */
class Controller {
public:
  Controller() = default;

  /** @brief Notify that one non-empty USB audio OUT packet was queued. */
  void onUsbRxPacket();

  /** @brief Notify that the host polled/ACKed Feedback EP (DataIn). */
  void onUsbFbAck();

  /** @brief Notify that Feedback EP missed a frame (IsoINIncomplete). */
  void onUsbFbIncomplete();

  /** @brief Notify that Audio OUT EP missed a frame (IsoOutIncomplete). */
  void onUsbIsoOutIncomplete();

  /** @brief Request a safe reset of detector/resampler state on stream change. */
  void requestReset();

  /** @brief Query current synchronization mode. */
  SyncMode getMode() const {
    return static_cast<SyncMode>(modeMirror_.load(std::memory_order_relaxed));
  }

  /** @brief True once confirmed host never polls Feedback EP 0x81. */
  bool isFeedbackPollDisabled() const {
    return getMode() == SyncMode::AsrcNoFbPoll;
  }

  /**
   * @brief Produce one stereo block of output frames from the USB ring buffer.
   * @tparam RingSize Capacity of AudioRingBuffer in int16 samples.
   * @param rxBuffer Source SPSC ring buffer (interleaved stereo int16).
   * @param outInterleaved Destination buffer (numFrames * 2 int16 samples).
   * @param numFrames Number of stereo output frames to generate (e.g. 48).
   */
  template <size_t RingSize>
  ASRC_CTRL_HOT_FN void
  processBlock(AudioRingBuffer<int16_t, RingSize> &rxBuffer,
               int16_t *outInterleaved, uint32_t numFrames) {
    constexpr int32_t TargetFrames{static_cast<int32_t>(RingSize / 4U)};

    syncResetIfRequested();

    const uint32_t rxPkts = usbRxPackets_.load(std::memory_order_relaxed);
    const uint32_t fbAcks = usbFbAckPackets_.load(std::memory_order_relaxed);
    const uint32_t fbIncs = usbFbIncPackets_.load(std::memory_order_relaxed);
    const uint32_t outIncs = usbIsoOutIncPackets_.load(std::memory_order_relaxed);

    const int32_t availFrames =
        static_cast<int32_t>(rxBuffer.getAvailableFrames());
    const int32_t errFrames = availFrames - TargetFrames;

    // Wait for ring buffer pre-fill threshold (Size / 2 samples = TargetFrames).
    if (!rxBuffer.getIsReady() && availFrames < TargetFrames) {
      if (wasStreamingAudio_) {
        // Host paused packet delivery (Alt 1 kept open) -> clear FIR history,
        // prevent PI integrator windup, and prepare clickless fade-out/in.
        onUnderrunPause();
      }
      renderFadeOutTail(outInterleaved, numFrames);
      updateDebug(rxPkts, fbAcks, fbIncs, outIncs, availFrames, errFrames,
                  rxBuffer.getOverrunCount(), rxBuffer.getUnderrunCount());
      return;
    }

    wasStreamingAudio_ = true;
    fadeOutRemaining_ = 0U;
    updateMode(rxPkts, fbAcks, errFrames);

    if (mode_ == SyncMode::AsrcNoFbPoll || mode_ == SyncMode::AsrcFbIgnored) {
      updatePiRatio(errFrames);
      renderAsrcBlock(rxBuffer, outInterleaved, numFrames);
    } else {
      ratio_ = 1.0f;
      phase_ = 0.0f;
      integrator_ = 0.0f;
      renderBypassBlock(rxBuffer, outInterleaved, numFrames);
    }

    if (resumeFadeRemaining_ > 0U) {
      applyResumeFadeIn(outInterleaved, numFrames);
    }

    if (numFrames > 0U) {
      lastOutL_ = outInterleaved[(numFrames - 1U) * 2U];
      lastOutR_ = outInterleaved[(numFrames - 1U) * 2U + 1U];
    }

    const int32_t postAvail =
        static_cast<int32_t>(rxBuffer.getAvailableFrames());
    updateDebug(rxPkts, fbAcks, fbIncs, outIncs, postAvail,
                postAvail - TargetFrames, rxBuffer.getOverrunCount(),
                rxBuffer.getUnderrunCount());
  }

private:
  // Auto-detection thresholds (1 block = 1 ms)
  static constexpr uint32_t NoFbPollDetectPackets{200U}; // ~200 ms without ACK
  static constexpr uint32_t FbLockMinAcks{4U};           // >=4 Feedback ACKs
  static constexpr int32_t DriftTriggerFrames{224};      // +/-4.67 ms drift
  static constexpr uint32_t DriftWindowMs{100U};         // 100 ms convergence window
  static constexpr int32_t DriftRecoveryMarginFrames{8}; // >=8 frames/100ms = converging
  static constexpr uint32_t DriftTriggerMs{400U};        // 400 ms non-converging drift

  // Critically damped PI gains (wn ~ 3.14 rad/s, zeta = 1.0 at 48 kHz / 1 ms).
  // Clamp widened to +/-1.5% (+/-15,000 ppm) to give ample headroom over
  // measured Switch-vs-H723 clock offset (~+6,250 ppm).
  static constexpr float PiKp{1.3e-4f};
  static constexpr float PiKiPerBlock{2.0e-7f};
  static constexpr float RatioMin{0.985f}; // -15,000 ppm
  static constexpr float RatioMax{1.015f}; // +15,000 ppm
  static constexpr float IntegratorClamp{0.015f};
  static constexpr float ProportionalClamp{0.005f};

  void syncResetIfRequested();
  void clearInternalState();
  void onUnderrunPause();
  void renderFadeOutTail(int16_t *outInterleaved, uint32_t numFrames);
  void applyResumeFadeIn(int16_t *outInterleaved, uint32_t numFrames);
  void updateMode(uint32_t rxPkts, uint32_t fbAcks, int32_t errFrames);
  void updatePiRatio(int32_t errFrames);
  void pushHistoryFrame(int16_t left, int16_t right);
  static int16_t floatToInt16Saturated(float sample);
  void updateDebug(uint32_t rxPkts, uint32_t fbAcks, uint32_t fbIncs,
                   uint32_t outIncs, int32_t availFrames, int32_t errFrames,
                   uint32_t overruns, uint32_t underruns);

  static constexpr uint32_t MaxBatchInputFrames{64U};
  static constexpr uint32_t PauseFadeFrames{192U}; // 4 ms @ 48 kHz

  template <size_t RingSize>
  ASRC_CTRL_HOT_FN void
  renderBypassBlock(AudioRingBuffer<int16_t, RingSize> &rxBuffer,
                    int16_t *outInterleaved, uint32_t numFrames) {
    int16_t inBuf[MaxBatchInputFrames * 2U];
    const uint32_t frames =
        (numFrames <= MaxBatchInputFrames) ? numFrames : MaxBatchInputFrames;
    rxBuffer.read(inBuf, frames * 2U);

    // Keep the circular history warm so switching to ASRC at phase_=0 is
    // bit-exact and clickless (constant 8-sample delay for 16-tap FIR).
    for (uint32_t f = 0U; f < frames; ++f) {
      pushHistoryFrame(inBuf[f * 2U], inBuf[f * 2U + 1U]);

      const size_t centerIdx =
          (histWr_ - Kernel::CenterTapOffset) & Kernel::HistoryMask;
      outInterleaved[f * 2U] = static_cast<int16_t>(histL_[centerIdx]);
      outInterleaved[f * 2U + 1U] = static_cast<int16_t>(histR_[centerIdx]);
    }
  }

  template <size_t RingSize>
  ASRC_CTRL_HOT_FN void
  renderAsrcBlock(AudioRingBuffer<int16_t, RingSize> &rxBuffer,
                  int16_t *outInterleaved, uint32_t numFrames) {
    // Pre-calculate exact input frames consumed in this block so we perform
    // only ONE atomic SPSC read() instead of 48 per-frame calls.
    float simPhase = phase_;
    uint32_t neededFrames = 0U;
    for (uint32_t f = 0U; f < numFrames; ++f) {
      simPhase += ratio_;
      while (simPhase >= 1.0f) {
        simPhase -= 1.0f;
        ++neededFrames;
      }
    }

    int16_t inBuf[MaxBatchInputFrames * 2U];
    if (neededFrames > MaxBatchInputFrames) {
      neededFrames = MaxBatchInputFrames;
    }
    if (neededFrames > 0U) {
      rxBuffer.read(inBuf, neededFrames * 2U);
    }

    // Advance phase & consume integer steps BEFORE interpolating so the very
    // first ASRC frame after Bypass (which output hist[W - CenterTapOffset] at
    // phase_=0) lands at exact continuous position t = (N - delay) + ratio_.
    uint32_t inIdx = 0U;
    for (uint32_t f = 0U; f < numFrames; ++f) {
      phase_ += ratio_;
      while (phase_ >= 1.0f) {
        phase_ -= 1.0f;
        if (inIdx < neededFrames) {
          pushHistoryFrame(inBuf[inIdx * 2U], inBuf[inIdx * 2U + 1U]);
          ++inIdx;
        }
      }

      float outL = 0.0f;
      float outR = 0.0f;
      Kernel::interpolateStereo(histL_, histR_, histWr_, phase_, outL, outR);
      outInterleaved[f * 2U] = floatToInt16Saturated(outL);
      outInterleaved[f * 2U + 1U] = floatToInt16Saturated(outR);
    }
  }

  // Wait-free atomic counters written by USB ISR / reset callers
  std::atomic<uint32_t> usbRxPackets_{0U};
  std::atomic<uint32_t> usbFbAckPackets_{0U};
  std::atomic<uint32_t> usbFbIncPackets_{0U};
  std::atomic<uint32_t> usbIsoOutIncPackets_{0U};
  std::atomic<uint32_t> resetSeq_{0U};
  std::atomic<uint8_t> modeMirror_{static_cast<uint8_t>(SyncMode::Detecting)};

  // Audio DMA ISR-only state
  uint32_t lastResetSeq_{0U};
  SyncMode mode_{SyncMode::Detecting};
  uint32_t driftExceedMs_{0U};
  uint32_t driftWindowMs_{0U};
  int32_t driftWindowStartAbsErr_{0};
  float phase_{0.0f};
  float ratio_{1.0f};
  float integrator_{0.0f};
  size_t histWr_{0U};
  float histL_[Kernel::HistorySize]{};
  float histR_[Kernel::HistorySize]{};
  bool wasStreamingAudio_{false};
  uint32_t fadeOutRemaining_{0U};
  uint32_t resumeFadeRemaining_{0U};
  int16_t lastOutL_{0};
  int16_t lastOutR_{0};
};

} // namespace AudioResampler

/** @brief Global diagnostic variable for STM32CubeIDE Live Expressions. */
extern AudioResampler::DebugState gAsrcDbg;
