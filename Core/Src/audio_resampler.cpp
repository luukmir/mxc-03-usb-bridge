/**
 * @file audio_resampler.cpp
 * @brief Stage 1 isolated 4-point Hermite kernel, PI loop, and 2-stage
 * Feedback host auto-detection.
 */

#include "audio_resampler.hpp"

#include <cstring>

AudioResampler::DebugState gAsrcDbg{};

namespace AudioResampler {

namespace Kernel {
float interpolate(const float (&ring)[HistorySize], size_t writeIdx, float mu) {
  // 4-point, 3rd-order Hermite (Catmull-Rom) spline.
  // At mu = 0.0f this returns exact y1 = ring[(writeIdx - 3) & HistoryMask],
  // matching Bypass output bit-for-bit on mode transition.
  const float y0 = ring[(writeIdx - 4U) & HistoryMask];
  const float y1 = ring[(writeIdx - 3U) & HistoryMask];
  const float y2 = ring[(writeIdx - 2U) & HistoryMask];
  const float y3 = ring[(writeIdx - 1U) & HistoryMask];

  const float c0 = y1;
  const float c1 = 0.5f * (y2 - y0);
  const float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
  const float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);

  return ((c3 * mu + c2) * mu + c1) * mu + c0;
}
} // namespace Kernel

void Controller::onUsbRxPacket() {
  usbRxPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbFbAck() {
  usbFbAckPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbFbIncomplete() {
  usbFbIncPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbIsoOutIncomplete() {
  usbIsoOutIncPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::requestReset() {
  usbRxPackets_.store(0U, std::memory_order_relaxed);
  usbFbAckPackets_.store(0U, std::memory_order_relaxed);
  usbFbIncPackets_.store(0U, std::memory_order_relaxed);
  usbIsoOutIncPackets_.store(0U, std::memory_order_relaxed);
  modeMirror_.store(static_cast<uint8_t>(SyncMode::Detecting),
                    std::memory_order_release);
  resetSeq_.fetch_add(1U, std::memory_order_release);
}

void Controller::syncResetIfRequested() {
  const uint32_t seq = resetSeq_.load(std::memory_order_acquire);
  if (seq != lastResetSeq_) {
    lastResetSeq_ = seq;
    clearInternalState();
  }
}

void Controller::clearInternalState() {
  mode_ = SyncMode::Detecting;
  modeMirror_.store(static_cast<uint8_t>(mode_), std::memory_order_relaxed);
  driftExceedMs_ = 0U;
  driftWindowMs_ = 0U;
  driftWindowStartAbsErr_ = 0;
  phase_ = 0.0f;
  ratio_ = 1.0f;
  integrator_ = 0.0f;
  histWr_ = 0U;
  std::memset(histL_, 0, sizeof(histL_));
  std::memset(histR_, 0, sizeof(histR_));
}

void Controller::updateMode(uint32_t rxPkts, uint32_t fbAcks,
                            int32_t errFrames) {
  switch (mode_) {
  case SyncMode::Detecting:
    if (fbAcks >= FbLockMinAcks) {
      mode_ = SyncMode::FeedbackLocked;
      driftExceedMs_ = 0U;
      driftWindowMs_ = 0U;
      driftWindowStartAbsErr_ = 0;
    } else if (rxPkts >= NoFbPollDetectPackets && fbAcks == 0U) {
      // Stage 1 detection: host never polled Feedback EP 0x81.
      mode_ = SyncMode::AsrcNoFbPoll;
      phase_ = 0.0f;
      ratio_ = 1.0f;
      integrator_ = 0.0f;
    }
    break;

  case SyncMode::FeedbackLocked: {
    // Stage 2 fallback: host polled Feedback EP, but ring buffer is drifting
    // persistently and NOT converging back toward target despite Feedback trim.
    const int32_t absErr = (errFrames >= 0) ? errFrames : -errFrames;
    if (absErr > DriftTriggerFrames) {
      if (driftWindowMs_ == 0U && driftExceedMs_ == 0U) {
        driftWindowStartAbsErr_ = absErr;
      }
      ++driftWindowMs_;
      if (driftWindowMs_ >= DriftWindowMs) {
        // Compliant Feedback hosts pull back at ~25 frames / 100 ms; require
        // non-convergence across 4 consecutive 100 ms windows before switching.
        const bool isConverging =
            (absErr + DriftRecoveryMarginFrames) < driftWindowStartAbsErr_;
        driftWindowMs_ = 0U;
        driftWindowStartAbsErr_ = absErr;

        if (isConverging) {
          driftExceedMs_ = 0U;
        } else {
          driftExceedMs_ += DriftWindowMs;
          if (driftExceedMs_ >= DriftTriggerMs) {
            mode_ = SyncMode::AsrcFbIgnored;
            phase_ = 0.0f;
            ratio_ = 1.0f;
            integrator_ = 0.0f;
          }
        }
      }
    } else {
      driftWindowMs_ = 0U;
      driftWindowStartAbsErr_ = 0;
      driftExceedMs_ = 0U;
    }
    break;
  }

  case SyncMode::AsrcNoFbPoll:
  case SyncMode::AsrcFbIgnored:
    // Stay in ASRC mode until stream stop / USB reset / LinkSync reset.
    break;
  }

  modeMirror_.store(static_cast<uint8_t>(mode_), std::memory_order_relaxed);
}

void Controller::updatePiRatio(int32_t errFrames) {
  const float err = static_cast<float>(errFrames);

  float pTerm = PiKp * err;
  if (pTerm > ProportionalClamp) {
    pTerm = ProportionalClamp;
  } else if (pTerm < -ProportionalClamp) {
    pTerm = -ProportionalClamp;
  }

  integrator_ += PiKiPerBlock * err;
  if (integrator_ > IntegratorClamp) {
    integrator_ = IntegratorClamp;
  } else if (integrator_ < -IntegratorClamp) {
    integrator_ = -IntegratorClamp;
  }

  float nextRatio = 1.0f + pTerm + integrator_;
  if (nextRatio > RatioMax) {
    nextRatio = RatioMax;
  } else if (nextRatio < RatioMin) {
    nextRatio = RatioMin;
  }
  ratio_ = nextRatio;
}

void Controller::pushHistoryFrame(int16_t left, int16_t right) {
  const size_t idx = histWr_ & Kernel::HistoryMask;
  histL_[idx] = static_cast<float>(left);
  histR_[idx] = static_cast<float>(right);
  ++histWr_;
}

int16_t Controller::floatToInt16Saturated(float sample) {
  // Round to nearest integer without calling slow libm roundf().
  const float rounded = (sample >= 0.0f) ? (sample + 0.5f) : (sample - 0.5f);
  if (rounded >= 32767.0f) {
    return 32767;
  }
  if (rounded <= -32768.0f) {
    return -32768;
  }
  return static_cast<int16_t>(rounded);
}

void Controller::updateDebug(uint32_t rxPkts, uint32_t fbAcks, uint32_t fbIncs,
                             uint32_t outIncs, int32_t availFrames,
                             int32_t errFrames, uint32_t overruns,
                             uint32_t underruns) {
  gAsrcDbg.mode = static_cast<uint8_t>(mode_);
  gAsrcDbg.asrcActive =
      (mode_ == SyncMode::AsrcNoFbPoll || mode_ == SyncMode::AsrcFbIgnored)
          ? 1U
          : 0U;
  gAsrcDbg.rxPacketCnt = rxPkts;
  gAsrcDbg.fbAckCnt = fbAcks;
  gAsrcDbg.fbIncCnt = fbIncs;
  gAsrcDbg.isoOutIncCnt = outIncs;
  gAsrcDbg.driftExceedMs = driftExceedMs_;
  gAsrcDbg.bufAvailFrames = availFrames;
  gAsrcDbg.bufErrorFrames = errFrames;
  gAsrcDbg.ratioPpm = static_cast<uint32_t>(ratio_ * 1000000.0f + 0.5f);
  gAsrcDbg.overrunCnt = overruns;
  gAsrcDbg.underrunCnt = underruns;
}

} // namespace AudioResampler
