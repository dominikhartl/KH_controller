from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parents[2]
s=(r/'src/measurement.cpp').read_text(); a=s.index('void updateNernstTempCorrection('); b=s.index('// Convert voltage',a)
t=(r/'src/temperature.cpp').read_text(); c=t.index('float getWaterTemperatureC()'); d=t.index('bool hasTemperatureSensor()',c)
code='''#include <cmath>
#include <atomic>
#include <cstdio>
#include <initializer_list>
using namespace std;
struct Config {float getCalTempC(){return 25;} float getMeasTempC(){return 23;}} configStore;
float nernstTempFactor;
'''+s[a:b]+'''
struct Sensors {float value=15; int failures=0,reads=0,count=0; void begin(){} int getDeviceCount(){return count;} void setResolution(int){} void setWaitForConversion(bool){} void requestTemperatures(){} float getTempCByIndex(int){++reads;if(failures>0){--failures;return -127;}return value;}} sensor;
Sensors* sensors=&sensor; bool sensorFound=true;
const float SENSOR_ERROR_FALLBACK_C=21,DEVICE_DISCONNECTED_C=-127;
unsigned long clockMs=100; unsigned long millis(){return clockMs;}
struct Log {void println(const char*){}} Serial;
void publishMessage(const char*){}
void delay(unsigned long){}
'''+t[t.index('static std::atomic<float>'):t.index('void initTemperature()')]+t[c:]+'''
int fails=0;void check(bool ok,const char* s){if(!ok){printf("FAIL: %s\\n",s);fails++;}}
int main(){
for(float temp:{15.f,21.f,25.f,30.f}){
 updateNernstTempCorrection(temp);
 float mv=3*59.16f*(temp+273.15f)/298.15f;
 check(fabs(7-mv/59.16f*nernstTempFactor-4)<1e-5,"acid pH 4 at varied temperature");
 check(fabs(7+mv/59.16f*nernstTempFactor-10)<1e-5,"base pH 10 at varied temperature");
}
check(getWaterTemperatureC()==15,"15 C preserved");
check(getCachedWaterTemperatureC()==15,"cache reflects last valid sensor read");
sensor.value=30;check(getWaterTemperatureC()==30,"30 C preserved");
sensor.failures=2;sensor.reads=0;check(getWaterTemperatureC()==30,"two transient failures recovered");check(sensor.reads==3,"three attempts bounded");
sensor.value=-127;check(getMeasurementTemperatureC()==23,"failed sensor uses configured fallback");check(isnan(getWaterTemperatureC()),"disconnect explicit");
check(isnan(getCachedWaterTemperatureC()),"cache invalidated on failure");
sensor.value=85;check(isnan(getWaterTemperatureC()),"POR explicit");
sensorFound=false;check(isnan(getWaterTemperatureC()),"absence explicit");
sensor.count=1;sensor.value=24;clockMs=31000;check(getMeasurementTemperatureC()==24,"sensor redetected after failure");
check(hasTemperatureSensor(),"healthy status restored");
sensors=nullptr;check(getMeasurementTemperatureC()==23,"initialization failure uses fallback");
return fails?1:0;}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
print('PASS: production temperature and Nernst regression tests')
