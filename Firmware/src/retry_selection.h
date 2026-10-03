#pragma once
#include <cmath>
// Choose an observation, never synthesize/average one. Ties retain the first.
inline int closestKH(float expected, float first, bool firstValid, float second, bool secondValid) {
  firstValid = firstValid && std::isfinite(first);
  secondValid = secondValid && std::isfinite(second);
  if (!firstValid) return secondValid ? 1 : -1;
  if (!secondValid || !std::isfinite(expected)) return 0;
  return std::fabs(second-expected) < std::fabs(first-expected) ? 1 : 0;
}
