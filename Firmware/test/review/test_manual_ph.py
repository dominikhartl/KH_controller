"""Manual chamber measurement must not publish the sample-pH topic."""
from pathlib import Path
import subprocess,tempfile
s=(Path(__file__).resolve().parents[2]/'src/main.cpp').read_text();a=s.index("    case 'p': {");b=s.index("    case 'f': {",a)
code=r'''#include <cmath>
#include <cstdio>
#include <cstring>
#include <cassert>
using namespace std;
float pH=4,currentMeasurementTemperatureC;
bool ezo=false;float getMeasurementTemperatureC(){return 25;}bool hasTemperatureSensor(){return true;}bool isEZOActive(){return ezo;}bool isExternalADCActive(){return true;}
void updateNernstTempCorrection(float){}void resetADCFilter(){}void startStirrer(){}void stopStirrer(){}void delay(int){}void esp_task_wdt_reset(){}void broadcastState(){}void publishError(const char*){}void publishMessage(const char*){}
void recordChamberPHTimestamp(){}bool isAbortRequested(){return false;}
const int STIRRER_WARMUP_MS=1;float ezoReadPH(float){return 4;}void measurePH(int){pH=4;}
struct Log{template<class...T>void printf(const char*,T...) {}}Serial;
const char* MQstartpH="sample";int samplePublications=0;
struct M{void publish(const char* topic,const char*,bool){if(!strcmp(topic,"sample"))++samplePublications;}}mqttManager;
void command(){switch('p'){
'''+s[a:b]+r'''}}
int main(){command();ezo=true;command();assert(samplePublications==0);}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++17',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
