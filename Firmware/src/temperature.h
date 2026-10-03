#ifndef TEMPERATURE_H
#define TEMPERATURE_H

void initTemperature();
// Raw sensor reading; NAN when absent or failed. Valid readings are not clamped.
float getWaterTemperatureC();
// Atomic snapshot for other tasks; NAN until read or after failure. No hardware I/O.
float getCachedWaterTemperatureC();
// Absent or failed sensor uses the configured manual fallback temperature.
float getMeasurementTemperatureC();
bool hasTemperatureSensor();

#endif // TEMPERATURE_H
