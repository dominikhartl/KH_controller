#pragma once
#include <stdint.h>
#include <time.h>
namespace MotorSchedulePolicy {
inline bool moveCompleted(int result, bool aborted, bool timeout, bool shutdown, int64_t emitted, int64_t requested) {
  return result == 0 && !aborted && !timeout && !shutdown && emitted == requested;
}
inline bool driverShutdown(uint32_t status) { return (status & 0x3eU) != 0; }
inline time_t civilSlot(const tm& today, int dayOffset, uint16_t minutes) {
  tm slot = today;
  slot.tm_mday += dayOffset; slot.tm_hour=minutes/60; slot.tm_min=minutes%60;
  slot.tm_sec=0; slot.tm_isdst=-1;
  time_t epoch = mktime(&slot);
  // A spring-forward missing civil minute is skipped, matching loop().
  if (slot.tm_hour != minutes/60 || slot.tm_min != minutes%60) return (time_t)-1;
  return epoch;
}
}
