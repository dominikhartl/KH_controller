#pragma once
#include "fault_store.h"
#include "temperature.h"
inline void fillRecoveryPayload(JsonObject doc,const RecoveryStatus& s,const TemperatureSnapshot& t,float fallback,bool legacy){
  doc["problem"]=s.motorFault||s.measurementFailed||s.storageFault||!t.valid;
  doc["motor_fault_reason"]=motorFaultName(s.first.code);
  doc["motor_fault"]=s.motorFault;doc["measurement_failed"]=s.measurementFailed;
  doc["storage_fault"]=s.storageFault;doc["recovering"]=s.recovering;
  doc["temperature_fallback"]=!t.valid;doc["temperature_source"]=t.valid?"sensor":"configured fallback";
  doc["temperature_state"]=temperatureStateName(t.state);
  doc["temperature_age_s"]=t.sequence?(int64_t)(t.ageMs/1000):-1;
  if(t.valid)doc["water_temp"]=t.value;else doc["water_temp"]=nullptr;
  doc["fallback_c"]=fallback;doc["last_error"]=s.lastError;
  doc["error_sequence"]=s.errorSequence;doc["last_error_timestamp"]=s.lastErrorTimestamp;
  doc["unmonitored_driver"]=legacy;
}
