"""Compile the production service with a fake clock and OneWire device."""
from pathlib import Path
import unittest,subprocess,tempfile,re
ROOT=Path(__file__).resolve().parents[2]
class TemperatureTests(unittest.TestCase):
 def test_recovery_and_freshness(self):
  source=re.sub(r'^#include .*\n','',(ROOT/'src/temperature.cpp').read_text(),flags=re.M)
  prefix=r'''
#include <cassert>
#include <cmath>
#include <atomic>
#include <cstdio>
#include <cstdint>
#include "temperature.h"
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
uint32_t clockMs=100;unsigned long millis(){return clockMs;}void delay(unsigned long n){clockMs+=n;}
void esp_task_wdt_reset(){} bool isAbortRequested(){return false;}
const int TEMP_SENSOR_PIN=1;bool present=false,parasite=false;float sensorValue=24;int begins=0,conversions=0;uint32_t requestDelay=0,requestedAt=0;
struct OneWire {OneWire(int){}void begin(int){++begins;}};
struct DallasTemperature {DallasTemperature(OneWire*){}void begin(){}int getDeviceCount(){return present?1:0;}void setResolution(int){}bool isParasitePowerMode(){return parasite;}void setWaitForConversion(bool){}void requestTemperatures(){++conversions;clockMs+=requestDelay;requestedAt=clockMs;if(parasite)delay(750);}float getTempCByIndex(int){assert(parasite || (uint32_t)(clockMs-requestedAt)>=750);return present?sensorValue:-127;}};
struct Config {float getMeasTempC(){return 23;}}configStore;
struct Log {void println(const char*){}template<class...T>void printf(const char*,T...){} } Serial;
void publishMessage(const char*){}void recordRecoveryEvent(const char*){}
'''
  tests=r'''
int main(){
 initTemperature();assert(!hasTemperatureSensor());assert(getMeasurementTemperatureC()==23);
 auto start=clockMs;int n=conversions;serviceTemperature(clockMs,false);assert(conversions==n);
 present=true;clockMs=start+30000;serviceTemperature(clockMs,true);clockMs+=750;serviceTemperature(clockMs,true);assert(getWaterTemperatureC()==24);
 auto sequence=copyTemperatureStatus().sequence;assert(sequence>0);
 freezeMeasurementTemperature(24);sensorValue=26;clockMs+=10000;serviceTemperature(clockMs,true);clockMs+=750;serviceTemperature(clockMs,true);assert(getMeasurementTemperatureC()==24);unfreezeMeasurementTemperature();assert(getMeasurementTemperatureC()==26);
 sensorValue=85;clockMs+=10000;
 for(int i=0;i<8;i++){serviceTemperature(clockMs,true);clockMs+=750;}
 assert(!hasTemperatureSensor());assert(conversions<=n+5);assert(getMeasurementTemperatureC()==23);
 for(int cycle=0;cycle<4;cycle++){clockMs+=30000;for(int i=0;i<8;i++){serviceTemperature(clockMs,true);clockMs+=750;}}
 assert(begins==1);assert(copyTemperatureStatus().state==TemperatureState::Backoff);
 sensorValue=25;clockMs+=60000;serviceTemperature(clockMs,true);clockMs+=750;serviceTemperature(clockMs,true);assert(getWaterTemperatureC()==25);
 clockMs+=120001;assert(!hasTemperatureSensor());assert(isnan(getCachedWaterTemperatureC()));
 requestDelay=100;clockMs+=10000;serviceTemperature(clockMs,true);auto seq=copyTemperatureStatus().sequence;clockMs+=650;serviceTemperature(clockMs,true);assert(copyTemperatureStatus().sequence==seq);clockMs+=100;serviceTemperature(clockMs,true);assert(copyTemperatureStatus().sequence>seq);requestDelay=0;
 // Wrap-safe sample/conversion scheduling.
 clockMs=0xfffffff0;initTemperature();serviceTemperature(clockMs,true);clockMs+=750;serviceTemperature(clockMs,true);assert(hasTemperatureSensor());
 // Rediscovery may reveal parasite power; a short acquisition must not start a blocking conversion.
 present=false;parasite=false;initTemperature();clockMs+=30000;present=true;parasite=true;
 float fresh=NAN;start=clockMs;n=conversions;assert(!acquireTemperature(10000,500,fresh));assert(clockMs-start<=500);assert(conversions==n);
 start=clockMs;assert(acquireTemperature(10000,3000,fresh));assert(fresh==25);assert(clockMs-start<=3000);
 // A calibration freshness request must obtain a distinct sample once the cache exceeds 10 seconds.
 clockMs+=10001;sequence=copyTemperatureStatus().sequence;sensorValue=27;assert(acquireTemperature(10000,3000,fresh));assert(fresh==27);assert(copyTemperatureStatus().sequence>sequence);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(prefix+source+tests)
   subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__':unittest.main()
