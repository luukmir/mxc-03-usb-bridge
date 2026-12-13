/**
 * @file volume_curve.cpp
 * @brief UAC 1.0 volume curve calculation and Q15 PCM sample scaling.
 */

#include "volume_curve.hpp"

#include <cmath>

#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define VOL_HOT_FN __attribute__((optimize("O2")))
#else
#define VOL_HOT_FN
#endif

namespace VolumeCurve {
namespace {
float clamp01(float v) {
  if (v < 0.0f) {
    return 0.0f;
  }
  if (v > 1.0f) {
    return 1.0f;
  }
  return v;
}
} // namespace

uint32_t db256ToQ15(int16_t volDb256) {
  int16_t clampedDb256 = volDb256;
  if (clampedDb256 < MinDb256) {
    clampedDb256 = MinDb256;
  } else if (clampedDb256 > MaxDb256) {
    clampedDb256 = MaxDb256;
  }

  const float rawDb = static_cast<float>(clampedDb256) / 256.0f;
  const float normalized = (rawDb - MinDb) / (MaxDb - MinDb);
  const float shaped = powf(clamp01(normalized), LiftGamma);
  const float effectiveDb = MinDb + (MaxDb - MinDb) * shaped;

  const float gain = powf(10.0f, effectiveDb / 20.0f);
  int32_t gainQ15 =
      static_cast<int32_t>(gain * static_cast<float>(Q15Unity) + 0.5f);

  if (gainQ15 < 0) {
    gainQ15 = 0;
  } else if (gainQ15 > static_cast<int32_t>(Q15Max)) {
    gainQ15 = static_cast<int32_t>(Q15Max);
  }

  return static_cast<uint32_t>(gainQ15);
}

VOL_HOT_FN int16_t scaleAndSaturateQ15(int16_t sample, uint32_t gainQ15) {
  int32_t scaled =
      (static_cast<int32_t>(sample) * static_cast<int32_t>(gainQ15) +
       Q15RoundOffset) >>
      Q15Shift;

  if (scaled > AudioSampleMax) {
    scaled = AudioSampleMax;
  } else if (scaled < AudioSampleMin) {
    scaled = AudioSampleMin;
  }

  return static_cast<int16_t>(scaled);
}
} // namespace VolumeCurve
