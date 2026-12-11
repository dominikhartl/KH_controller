"""Exercise production scheduling with a fake clock, including boot and delayed dispatch."""
from pathlib import Path
import subprocess,tempfile,os
root=Path(__file__).resolve().parents[2]
s=(root/'src/scheduler.cpp').read_text()
if os.getenv('KH_REVIEW_BASELINE'):
 s=subprocess.check_output(['git','show','dca70a0:Firmware/src/scheduler.cpp'],cwd=root,text=True)
def fn(signature):
 a=s.index(signature);b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
code=r'''
#include <cassert>
#include <cstring>
#include <ctime>
#include <cstdint>
unsigned long nowMs=1000;unsigned long millis(){return nowMs;}
time_t epoch=1800000000;time_t fakeTime(time_t*){return epoch;}
#define time fakeTime
int minute=0;bool getLocalTime(tm* t){memset(t,0,sizeof(*t));t->tm_hour=12;t->tm_min=minute;t->tm_mday=3;return true;}
void configTzTime(const char*,const char*,const char*){}
struct {void println(const char*){}void printf(const char*,...){} } Serial;
struct {int mode=1;int getScheduleMode(){return mode;}int getIntervalHours(){return 1;}const char* getTimezone(){return "UTC";}}configStore;
constexpr time_t MIN_VALID_EPOCH=1700000000;
struct Scheduler{
 bool (*callback)()=nullptr;bool timeSynced=false,alreadyRanToday[24]={},hasMeasured=false;
 uint8_t lastDay=0;unsigned long lastMeasurementTime=0,bootTime=0;
 static const unsigned long FALLBACK_INTERVAL_MS=21600000;
 int buildEffectiveSlots(uint16_t* s,int){s[0]=720;return 1;}
 void begin();void loop();
};
'''+fn('void Scheduler::begin()')+fn('void Scheduler::loop()')+r'''
int calls=0;bool accepted=true;bool callback(){++calls;return accepted;}
int main(){
 Scheduler s;s.callback=callback;s.begin();s.loop();assert(calls==1); // boot is not a measurement
 s.loop();assert(calls==1);
 Scheduler delayed;delayed.callback=callback;delayed.begin();accepted=false;delayed.loop();assert(calls==2);
 minute=10;nowMs+=600000;accepted=true;delayed.loop();assert(calls==3); // busy slot remains due
 epoch=0;Scheduler offline;offline.callback=callback;offline.begin();nowMs+=3599999;offline.loop();assert(calls==3);
 ++nowMs;offline.loop();assert(calls==4); // configured one-hour fallback, not six hours
 configStore.mode=2;nowMs+=3600000;offline.loop();assert(calls==4);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17',str(p),'-o',d+'/test'],check=True)
 subprocess.run([d+'/test'],check=True)
print('PASS startup, busy catch-up, unsynced interval, never mode')
