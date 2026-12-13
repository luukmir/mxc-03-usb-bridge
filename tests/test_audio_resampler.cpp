/**
 * @file test_audio_resampler.cpp
 * @brief Unit tests for AudioResampler (2-stage Feedback detection, Hermite ASRC, PI loop).
 */

#include "audio_resampler.hpp"
#include "test_framework.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {
constexpr size_t TestRingSize{2048U}; // 1024 stereo frames (target = 512 frames)
constexpr uint32_t BlockFrames{48U};

void pushStereoBlock(AudioRingBuffer<int16_t, TestRingSize> &rb,
                     uint32_t frames, int16_t startL, int16_t startR) {
  std::vector<int16_t> buf(frames * 2U);
  for (uint32_t f = 0U; f < frames; ++f) {
    buf[f * 2U] = static_cast<int16_t>(startL + static_cast<int16_t>(f));
    buf[f * 2U + 1U] = static_cast<int16_t>(startR - static_cast<int16_t>(f));
  }
  rb.write(buf.data(), buf.size());
}

void primeBufferToTarget(AudioRingBuffer<int16_t, TestRingSize> &rb,
                         AudioResampler::Controller &ctrl,
                         uint32_t targetFrames = 512U) {
  uint32_t pushed = 0U;
  while (pushed < targetFrames) {
    const uint32_t chunk =
        (targetFrames - pushed >= BlockFrames) ? BlockFrames : (targetFrames - pushed);
    pushStereoBlock(rb, chunk, 0, 0);
    ctrl.onUsbRxPacket();
    pushed += chunk;
  }
}
} // namespace

TEST_CASE(resampler_feedback_locked_bit_exact_bypass) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  std::vector<int16_t> src(512U * 2U);
  for (size_t f = 0U; f < 512U; ++f) {
    src[f * 2U] = static_cast<int16_t>(f * 10);
    src[f * 2U + 1U] = static_cast<int16_t>(-static_cast<int>(f) * 10);
  }
  rb.write(src.data(), src.size());
  for (int i = 0; i < 6; ++i) {
    ctrl.onUsbRxPacket();
    ctrl.onUsbFbAck();
  }

  ctrl.processBlock(rb, out.data(), BlockFrames);
  CHECK(ctrl.getMode() == AudioResampler::SyncMode::FeedbackLocked);
  CHECK(!ctrl.isFeedbackPollDisabled());
  CHECK(gAsrcDbg.asrcActive == 0U);

  CHECK(out[0] == 0);
  CHECK(out[2] == 0);
  for (size_t f = 2U; f < BlockFrames; ++f) {
    CHECK(out[f * 2U] == src[(f - 2U) * 2U]);
    CHECK(out[f * 2U + 1U] == src[(f - 2U) * 2U + 1U]);
  }
}

TEST_CASE(resampler_stage1_no_fb_poll_triggers_asrc) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  primeBufferToTarget(rb, ctrl, 512U);
  for (int ms = 0; ms < 210; ++ms) {
    pushStereoBlock(rb, BlockFrames, 1000, -1000);
    ctrl.onUsbRxPacket();
    ctrl.processBlock(rb, out.data(), BlockFrames);
  }

  CHECK(ctrl.getMode() == AudioResampler::SyncMode::AsrcNoFbPoll);
  CHECK(ctrl.isFeedbackPollDisabled());
  CHECK(gAsrcDbg.asrcActive == 1U);
}

TEST_CASE(resampler_stage2_burst_converging_does_not_false_trigger) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  primeBufferToTarget(rb, ctrl, 512U);
  for (int i = 0; i < 10; ++i) {
    ctrl.onUsbFbAck();
  }
  ctrl.processBlock(rb, out.data(), BlockFrames);
  CHECK(ctrl.getMode() == AudioResampler::SyncMode::FeedbackLocked);

  pushStereoBlock(rb, 360U, 0, 0);
  for (int ms = 0; ms < 500; ++ms) {
    const uint32_t inFrames = ((ms % 8) == 0) ? 47U : 48U;
    pushStereoBlock(rb, inFrames, 0, 0);
    ctrl.onUsbRxPacket();
    ctrl.onUsbFbAck();
    ctrl.processBlock(rb, out.data(), BlockFrames);
  }

  CHECK(ctrl.getMode() == AudioResampler::SyncMode::FeedbackLocked);
  CHECK(gAsrcDbg.asrcActive == 0U);
}

TEST_CASE(resampler_stage2_sustained_non_converging_drift_triggers_asrc) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  primeBufferToTarget(rb, ctrl, 512U);
  for (int i = 0; i < 10; ++i) {
    ctrl.onUsbFbAck();
  }
  ctrl.processBlock(rb, out.data(), BlockFrames);
  CHECK(ctrl.getMode() == AudioResampler::SyncMode::FeedbackLocked);

  pushStereoBlock(rb, 260U, 0, 0);
  for (int ms = 0; ms < 450; ++ms) {
    pushStereoBlock(rb, BlockFrames, 0, 0);
    ctrl.onUsbRxPacket();
    ctrl.onUsbFbAck();
    ctrl.processBlock(rb, out.data(), BlockFrames);
  }

  CHECK(ctrl.getMode() == AudioResampler::SyncMode::AsrcFbIgnored);
  CHECK(gAsrcDbg.asrcActive == 1U);
}

TEST_CASE(resampler_bypass_to_asrc_clickless_continuity) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  constexpr double TwoPi = 6.28318530717958647692;
  constexpr double FreqHz = 1000.0;
  constexpr double Fs = 48000.0;
  uint64_t sampleIdx = 0U;

  auto pushSineFrames = [&](uint32_t frames) {
    std::vector<int16_t> buf(frames * 2U);
    for (uint32_t f = 0U; f < frames; ++f) {
      const double s = std::sin(TwoPi * FreqHz * static_cast<double>(sampleIdx) / Fs);
      const int16_t pcm = static_cast<int16_t>(s * 20000.0);
      buf[f * 2U] = pcm;
      buf[f * 2U + 1U] = static_cast<int16_t>(-pcm);
      ++sampleIdx;
    }
    rb.write(buf.data(), buf.size());
  };

  pushSineFrames(512U);
  for (int i = 0; i < 11; ++i) {
    ctrl.onUsbRxPacket();
  }

  int16_t prevOutL = 0;
  bool transitioned = false;
  int maxStepAtTransition = 0;

  for (int ms = 0; ms < 220; ++ms) {
    const auto modeBefore = ctrl.getMode();
    pushSineFrames(BlockFrames);
    ctrl.onUsbRxPacket();
    ctrl.processBlock(rb, out.data(), BlockFrames);

    if (modeBefore == AudioResampler::SyncMode::Detecting &&
        ctrl.getMode() == AudioResampler::SyncMode::AsrcNoFbPoll) {
      transitioned = true;
      maxStepAtTransition = std::abs(static_cast<int>(out[0]) - static_cast<int>(prevOutL));
    }
    prevOutL = out[(BlockFrames - 1U) * 2U];
  }

  CHECK(transitioned);
  CHECK(maxStepAtTransition < 3000);
}

TEST_CASE(resampler_tracks_switch_plus_6250ppm_drift_without_overrun) {
  AudioRingBuffer<int16_t, TestRingSize> rb;
  AudioResampler::Controller ctrl;
  std::array<int16_t, BlockFrames * 2U> out{};

  double hostFrameAccum = 0.0;
  constexpr double HostFramesPerMs = 48.3; // +6,250 ppm

  pushStereoBlock(rb, 512U, 0, 0);
  for (int i = 0; i < 11; ++i) {
    ctrl.onUsbRxPacket();
  }

  for (int ms = 0; ms < 5000; ++ms) {
    hostFrameAccum += HostFramesPerMs;
    const uint32_t sendFrames = static_cast<uint32_t>(hostFrameAccum);
    hostFrameAccum -= static_cast<double>(sendFrames);

    pushStereoBlock(rb, sendFrames, 500, -500);
    ctrl.onUsbRxPacket();
    ctrl.processBlock(rb, out.data(), BlockFrames);
  }

  CHECK(ctrl.getMode() == AudioResampler::SyncMode::AsrcNoFbPoll);
  CHECK(rb.getOverrunCount() == 0U);
  CHECK(rb.getUnderrunCount() == 0U);
  CHECK_NEAR(gAsrcDbg.ratioPpm, 1006250.0, 500.0);
  CHECK_NEAR(gAsrcDbg.bufErrorFrames, -48.0, 20.0);

  ctrl.requestReset();
  ctrl.processBlock(rb, out.data(), BlockFrames);
  CHECK(ctrl.getMode() == AudioResampler::SyncMode::Detecting);
}
