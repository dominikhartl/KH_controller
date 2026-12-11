#pragma once
#include <cstdint>
#include <cmath>
struct Observation {
 enum : uint8_t { Raw=1, Flagged=2, HardwareFault=4, SensorTemperature=8 };
 uint32_t magic=0x4b484f31, runId=0, sampleTimestamp=0, completedTimestamp=0;
 float kh=NAN, samplePH=NAN, temperature=NAN;
 uint8_t flags=0;
 bool valid() const { return magic==0x4b484f31 && std::isfinite(kh) && kh>0 && kh<=12 && !(flags&(Raw|Flagged|HardwareFault)); }
};
struct ObservationState {
 Observation accepted{}, latest{};
 void recordAttempt(const Observation& o){latest=o;}
 bool accept(Observation o){if(!o.valid())return false;accepted=o;return true;}
 bool stale(uint32_t now,uint32_t maximumAge) const {
  return !accepted.valid() || accepted.completedTimestamp<1700000000U || now<accepted.completedTimestamp || now-accepted.completedTimestamp>maximumAge;
 }
};
