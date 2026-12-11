#pragma once
#include <stdint.h>
#include <math.h>
enum class TemperatureState : uint8_t { Discovering, Converting, Healthy, Retrying, Backoff };
struct TemperatureSnapshot {
  TemperatureState state=TemperatureState::Discovering;
  float value=NAN;
  uint32_t lastGoodMs=0, ageMs=0, sequence=0, failures=0, recoveries=0;
  bool valid=false, parasitePower=false;
};
void initTemperature();
void serviceTemperature(uint32_t nowMs,bool busWorkAllowed,uint32_t budgetMs=UINT32_MAX);
TemperatureSnapshot copyTemperatureStatus();
inline const char* temperatureStateName(TemperatureState s){
  switch(s){case TemperatureState::Discovering:return "discovering";case TemperatureState::Converting:return "converting";case TemperatureState::Healthy:return "healthy";case TemperatureState::Retrying:return "retrying";default:return "backoff";}
}
bool acquireTemperature(uint32_t maxAgeMs,uint32_t budgetMs,float& outC);
// All ordinary readers are cached; only the owner task services/acquires hardware.
float getWaterTemperatureC();
float getCachedWaterTemperatureC();
float getMeasurementTemperatureC();
bool hasTemperatureSensor();
void freezeMeasurementTemperature(float value);
void unfreezeMeasurementTemperature();
struct MeasurementTemperatureScope {
  explicit MeasurementTemperatureScope(float t){freezeMeasurementTemperature(t);}
  ~MeasurementTemperatureScope(){unfreezeMeasurementTemperature();}
};
