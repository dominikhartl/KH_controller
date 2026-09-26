#include "temperature.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include "pins.h"
#include "config.h"
#include "config_store.h"
#include <math.h>
#include <atomic>

extern void publishMessage(const char* message);

static OneWire* oneWire = nullptr;
static DallasTemperature* sensors = nullptr;
static bool sensorFound = false;


// HTTP diagnostics may read this from AsyncTCP; never access OneWire there.
static std::atomic<float> cachedWaterTemperatureC{NAN};
static float cacheTemperature(float value) {
  cachedWaterTemperatureC.store(value, std::memory_order_relaxed);
  return value;
}
float getCachedWaterTemperatureC() {
  return cachedWaterTemperatureC.load(std::memory_order_relaxed);
}

void initTemperature() {
  oneWire = new OneWire(TEMP_SENSOR_PIN);
  if (!oneWire) { Serial.println("FATAL: OneWire alloc failed"); return; }
  sensors = new DallasTemperature(oneWire);
  if (!sensors) { Serial.println("FATAL: DallasTemp alloc failed"); return; }
  constexpr int kBootProbeAttempts = 5;
  constexpr unsigned long kBootProbeDelayMs = 200;
  for (int attempt = 1; attempt <= kBootProbeAttempts; ++attempt) {
    sensors->begin();
    if (sensors->getDeviceCount() > 0) {
      sensorFound = true;
      if (attempt > 1) {
        Serial.printf("DS18B20 detected on attempt %d/%d\n", attempt, kBootProbeAttempts);
      }
      break;
    }
    if (attempt < kBootProbeAttempts) {
      Serial.printf("DS18B20 not found on attempt %d/%d, retrying...\n", attempt, kBootProbeAttempts);
      delay(kBootProbeDelayMs);
    }
  }
  if (sensorFound) {
    sensors->setResolution(12);  // 0.0625°C precision
    sensors->setWaitForConversion(true);
    sensors->requestTemperatures();
    float t = sensors->getTempCByIndex(0);
    // 85.0°C is the DS18B20 power-on reset default — discard it
    if (t == 85.0f) {
      delay(800);  // 12-bit conversion takes ~750ms
      sensors->requestTemperatures();
      t = sensors->getTempCByIndex(0);
    }
    Serial.printf("DS18B20 temperature sensor found: %.2f °C (12-bit)\n", t);
    publishMessage("Temperature sensor detected");
  } else {
    Serial.println("No temperature sensor found; configured manual temperature will be used");
    publishMessage("No temperature sensor; using configured manual temperature");
  }
}

float getWaterTemperatureC() {
  if (!sensors) return cacheTemperature(NAN);
  if (!sensorFound) {
    static unsigned long lastReprobeMs = 0;
    unsigned long now = millis();
    if (lastReprobeMs == 0 || now - lastReprobeMs >= 30000UL) {
      lastReprobeMs = now;
      sensors->begin();
      if (sensors->getDeviceCount() > 0) {
        sensorFound = true;
        sensors->setResolution(12);
        sensors->setWaitForConversion(true);
        Serial.println("DS18B20 temperature sensor detected (recovered)");
        publishMessage("Temperature sensor detected (recovered)");
      }
    }
    if (!sensorFound) return cacheTemperature(NAN);
  }
  sensors->requestTemperatures();
  float t = sensors->getTempCByIndex(0);
  if (!isfinite(t) || t < -55.0f || t > 125.0f || t == 85.0f) return cacheTemperature(NAN);
  return cacheTemperature(t);
}

bool hasTemperatureSensor() {
  return sensorFound;
}

float getMeasurementTemperatureC() {
  float measured = getWaterTemperatureC();
  return sensorFound ? measured : configStore.getMeasTempC();
}
