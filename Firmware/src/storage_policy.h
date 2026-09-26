#pragma once
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <string>
// Shared production policies also exercised by the standalone host harness.
inline bool historyCutoff(uint32_t ts, uint32_t days, uint32_t& cutoff) {
  if (ts < 1700000000UL || days > ts / 86400UL) return false;
  cutoff = ts - days * 86400UL; return true;
}
inline bool validCalibrationVoltage(float mv, float spread, float temperature) {
  return std::isfinite(mv) && mv > 0 && mv < 4096 &&
         std::isfinite(spread) && spread <= 4.0f &&
         std::isfinite(temperature) && temperature >= 0 && temperature <= 40;
}
struct TitrationCalibration { uint32_t magic; int32_t units; float volume; };
template<class Store> bool readTitrationCalibration(Store& store, TitrationCalibration& pair) {
  return store.getBytes("tit_pair", &pair, sizeof(pair)) == sizeof(pair) &&
    pair.magic == 0x4B485431 && pair.units >= 100 &&
    std::isfinite(pair.volume) && pair.volume >= 1 && pair.volume <= 100;
}
template<class Store> bool writeTitrationCalibration(Store& store, int units, float volume) {
  if(units < 100 || !std::isfinite(volume) || volume < 1 || volume > 100) return false;
  const TitrationCalibration pair{0x4B485431, units, volume};
  return store.putBytes("tit_pair", &pair, sizeof(pair)) == sizeof(pair);
}
