#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>
#include "config_store.h"

class Scheduler {
public:
  // Return false when busy so a due slot can retry within its time window.
  typedef bool (*MeasurementCallback)();

  void begin();
  void loop();
  bool isTimeSynced();
  uint32_t freshnessLimitSeconds();
  void onMeasurementDue(MeasurementCallback cb);
  void resetDailyFlags();

  // Compute effective time slots for interval mode
  uint8_t computeIntervalSlots(uint16_t* outSlots, uint8_t maxSlots);

  // Get formatted time strings for dashboard
  String getNextMeasurementTime();
  String getCurrentTime();

  // Get next N scheduled measurement timestamps as Unix seconds (for prediction chart)
  uint8_t getNextScheduledTimestamps(uint32_t* outTimestamps, uint8_t maxCount);

private:
  MeasurementCallback callback = nullptr;
  bool timeSynced = false;

  // Fallback interval-based scheduling
  unsigned long lastMeasurementTime = 0;
  unsigned long bootTime = 0;
  bool hasMeasured = false;
  static const unsigned long FALLBACK_INTERVAL_MS = 21600000; // 6 hours

  // Schedule state (24 slots max for 1h interval mode)
  bool alreadyRanToday[24] = {};
  uint8_t lastDay = 0;

  // Build effective slot list based on current mode
  uint8_t buildEffectiveSlots(uint16_t* slots, uint8_t maxSlots);
};

extern Scheduler scheduler;

#endif // SCHEDULER_H
