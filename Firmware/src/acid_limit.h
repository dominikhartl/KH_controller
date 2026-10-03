#pragma once
#include <cmath>
static constexpr float MEASUREMENT_MAX_DKH = 12.0f;
// Sep 27 100-uL curves needed up to 2.105 dKH-equivalent beyond
// equivalence. Round up to 2.2 and allow one dose for endpoint crossing.
// This is an empirical completion allowance, not extra reportable KH.
inline float acidLimitML(float sampleML, float molarity, float correction,
                         float doseUL, bool gran) {
  if (!std::isfinite(sampleML) || sampleML <= 0 ||
      !std::isfinite(molarity) || molarity <= 0 ||
      !std::isfinite(correction) || correction <= 0 ||
      !std::isfinite(doseUL) || doseUL <= 0) return NAN;
  return (MEASUREMENT_MAX_DKH + (gran ? 2.2f : 0.0f)) * sampleML /
         (2800.0f * molarity * correction) + doseUL / 1000.0f;
}
inline int boundedAcidStep(int requested, int used, int limit) {
  if (requested <= 0 || used < 0 || used >= limit) return 0;
  return requested < limit - used ? requested : limit - used;
}

inline bool khWithinMeasurementRange(float kh) {
  return std::isfinite(kh) && kh >= 0 && kh <= MEASUREMENT_MAX_DKH;
}
