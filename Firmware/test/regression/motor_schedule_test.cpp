#include <initializer_list>

#include "motor_schedule_policy.h"
#include <cassert>
#include <cstdlib>
#include <cstdio>
using namespace MotorSchedulePolicy;
int main(int argc, char**) {
  if (argc == 1) {
    assert(moveCompleted(0,false,false,false,100,100));
    assert(!moveCompleted(-1,false,false,false,100,100));
    assert(!moveCompleted(0,false,false,false,0,100));
    assert(moveCompleted(0,false,false,false,-100,-100));
    assert(!moveCompleted(0,false,false,false,100,-100));
    assert(!moveCompleted(0,true,false,false,100,100));
    assert(!moveCompleted(0,false,true,false,100,100));
    assert(!moveCompleted(0,false,false,true,100,100));
    assert(!driverShutdown(1)); // OTPW warning is not shutdown
    assert(!driverShutdown(0xc0)); // Open-load is not reliable in standstill
    for (int bit=1; bit<=5; ++bit) assert(driverShutdown(1U<<bit));
  } else {
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1); tzset();
    for (int month : {3,10}) {
      tm date{}; date.tm_year=126; date.tm_mon=month-1; date.tm_mday=month==3?28:24; date.tm_hour=12; date.tm_isdst=-1;
      time_t noon=mktime(&date); localtime_r(&noon,&date);
      time_t slot=civilSlot(date,1,8*60); tm out{}; localtime_r(&slot,&out);
      assert(out.tm_hour==8 && out.tm_min==0 && out.tm_mday==date.tm_mday+1);
    }
    tm missing{}; missing.tm_year=126; missing.tm_mon=2; missing.tm_mday=29;
    missing.tm_hour=12; missing.tm_isdst=-1;
    time_t epoch=mktime(&missing); localtime_r(&epoch,&missing);
    assert(civilSlot(missing,0,150)==(time_t)-1); // 02:30 does not exist
  }
  puts("motor/schedule policy PASS");
}
