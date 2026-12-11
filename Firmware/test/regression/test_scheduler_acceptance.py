"""Run the production scheduler loop with rejected/accepted callbacks."""
import pathlib
import subprocess
import tempfile
import unittest
ROOT = pathlib.Path(__file__).resolve().parents[2]
class SchedulerAcceptanceTests(unittest.TestCase):
    def test_rejected_due_measurement_retries(self):
        source = (ROOT/'src/scheduler.cpp').read_text()
        body = source[source.index('void Scheduler::loop()'):source.index('uint32_t Scheduler::freshnessLimitSeconds()')]
        code = r'''
#include <cassert>
#include <cstring>
#include <ctime>
#include <cstdint>
unsigned long nowMs=600000;
unsigned long millis(){return nowMs;}
bool getLocalTime(tm* t){memset(t,0,sizeof(*t)); t->tm_hour=12; t->tm_mday=3; return true;}
struct { void println(const char*){} void printf(const char*,...){} } Serial;
struct {int getScheduleMode(){return 0;} int getIntervalHours(){return 6;}} configStore;
constexpr time_t MIN_VALID_EPOCH=1700000000;
struct Scheduler{
  bool (*callback)()=nullptr;
  bool timeSynced=true, alreadyRanToday[24]={};
  uint8_t lastDay=3;
  unsigned long lastMeasurementTime=1,bootTime=0;
  bool hasMeasured=false;
  static const unsigned long FALLBACK_INTERVAL_MS=21600000;
  int buildEffectiveSlots(uint16_t* s,int){s[0]=720; return 1;}
  void loop();
};
''' + body + r'''
bool accept=false; int calls=0;
bool callback(){++calls; return accept;}
int main(){Scheduler s; s.callback=callback;
 s.loop(); assert(calls==1); assert(!s.alreadyRanToday[0]); assert(s.lastMeasurementTime==1);
 accept=true; s.loop(); assert(calls==2); assert(s.alreadyRanToday[0]); assert(s.lastMeasurementTime==nowMs);
 s.loop(); assert(calls==2);
}
'''
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d); (p/'test.cpp').write_text(code)
            subprocess.run(['c++','-std=c++11',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
            subprocess.run([str(p/'test')],check=True)
if __name__=='__main__': unittest.main()
