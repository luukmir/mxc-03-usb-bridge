/**
 * @file test_link_sync_and_volume.cpp
 * @brief Unit tests for F411 LinkSync TX state machine and UAC VolumeCurve.
 */

#include "link_sync.hpp"
#include "test_framework.hpp"
#include "volume_curve.hpp"
#include <array>

TEST_CASE(linksync_tx_dummy_pattern_lock_and_disconnect) {
  std::array<int16_t, 16U> buf{};
  LinkSync::fillDummyPattern(buf.data(), 0U, static_cast<uint32_t>(buf.size()));
  for (size_t i = 0U; i < buf.size(); i += 2U) {
    CHECK(buf[i] == LinkSync::PatternWordLeft);
    CHECK(buf[i + 1U] == LinkSync::PatternWordRight);
  }

  LinkSync::State st{};
  bool shouldReset = false;

  // Before H723 asserts READY: unlocked, retry triggers DMA restart after 32 chunks
  CHECK(!LinkSync::updateLockState(st, false, shouldReset));
  CHECK(!shouldReset);
  for (uint32_t i = 0U; i < LinkSync::RetryChunksBeforeRestart - 1U; ++i) {
    LinkSync::onDummyChunkRendered(st);
    CHECK(!LinkSync::consumeTxRestartRequest(st));
  }
  LinkSync::onDummyChunkRendered(st);
  CHECK(LinkSync::consumeTxRestartRequest(st));
  CHECK(!LinkSync::consumeTxRestartRequest(st));

  // H723 asserts READY -> stream lock acquired
  CHECK(LinkSync::updateLockState(st, true, shouldReset));
  CHECK(!shouldReset);
  CHECK(st.streamLockAcquired == 1U);

  // H723 drops READY -> unlock, request RX reset & TX restart
  CHECK(!LinkSync::updateLockState(st, false, shouldReset));
  CHECK(shouldReset);
  CHECK(st.streamLockAcquired == 0U);
  CHECK(LinkSync::consumeTxRestartRequest(st));
}

TEST_CASE(volume_curve_monotonic_and_q15_saturation) {
  const uint32_t minGain = VolumeCurve::db256ToQ15(VolumeCurve::MinDb256);
  const uint32_t midGain = VolumeCurve::db256ToQ15(-5120); // -20 dB
  const uint32_t zeroDbGain = VolumeCurve::db256ToQ15(0);
  const uint32_t maxGain = VolumeCurve::db256ToQ15(VolumeCurve::MaxDb256);

  // Clamping beyond endpoints matches endpoint values
  CHECK(VolumeCurve::db256ToQ15(-32000) == minGain);
  CHECK(VolumeCurve::db256ToQ15(10000) == maxGain);

  // Strictly monotonic across volume range
  CHECK(minGain < midGain);
  CHECK(midGain < zeroDbGain);
  CHECK(zeroDbGain < maxGain);
  CHECK(maxGain <= VolumeCurve::Q15Max);

  // Q15 unity scaling and positive/negative saturation
  CHECK(VolumeCurve::scaleAndSaturateQ15(12345, VolumeCurve::Q15Unity) == 12345);
  CHECK(VolumeCurve::scaleAndSaturateQ15(-12345, VolumeCurve::Q15Unity) == -12345);
  CHECK(VolumeCurve::scaleAndSaturateQ15(20000, 0U) == 0);
  CHECK(VolumeCurve::scaleAndSaturateQ15(30000, VolumeCurve::Q15Max) ==
        VolumeCurve::AudioSampleMax);
  CHECK(VolumeCurve::scaleAndSaturateQ15(-30000, VolumeCurve::Q15Max) ==
        VolumeCurve::AudioSampleMin);
}
