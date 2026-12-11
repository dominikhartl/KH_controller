from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parents[2];s=(r/'src/measurement.cpp').read_text()
a=s.index('  if (ezoActive()) {',s.index('static void waitForStabilization()'))
b=s.index('\n  if (!adsActive())',a)
x=s.index('  if (ezoActive()) {',s.index('static void measurePHCore('));y=s.index('  } else {',x)
core=s[x:y]+'  }'
code='''#include <cmath>
#include <cstdio>
using namespace std;
float inputs[30];int ix=0,len=0;unsigned long tick=0;
float ezoStabReadings[10];int ezoStabCount=0;
bool isAbortRequested(){return false;}
bool lastStabTimedOut=false;int stabTimeoutCount=0;
unsigned long lastStabilizationMs=0,stabTotalMs=0;
int stabilizationTimeoutMs=100;
const float EZO_STAB_THRESHOLD=.025f;
void (*stabYieldCallback)()=nullptr;
float temperature=25,pH=0,voltage=0;
bool ezoActive(){return true;}float getMeasurementTemperatureC(){return temperature;}
bool hasTemperatureSensor(){return true;}float getWaterTemperatureC(){return 25;}
struct C {float getMeasTempC(){return 25;}} configStore;
unsigned long millis(){return tick++;}void esp_task_wdt_reset(){}
float ezoReadPH(float){return ix<len?inputs[ix++]:NAN;}
void run(){
'''+s[a:b]+'''}
void core(int nreadings){float pHReadings[100];int validReadings=0,requestedReadings=0;
'''+core+'''
pH=validReadings?pHReadings[0]:NAN;}
int main(){
float seq[]={4.15f,4.02f,4.01f,4.00f};len=4;for(int i=0;i<len;i++) inputs[i]=seq[i];run();
if(ezoStabCount!=3 || fabs(ezoStabReadings[0]-4.02f)>.0001){puts("FAIL: only three proven stable samples may survive");return 1;}
ix=0;len=0;run();if(ezoStabCount!=0){puts("FAIL: failure must clear cached stable samples");return 1;}
ezoStabCount=3;for(int i=0;i<3;i++)ezoStabReadings[i]=4;temperature=NAN;core(7);
if(!isnan(pH)||ezoStabCount){puts("FAIL: new temperature failure must invalidate cached pH");return 1;}
puts("PASS: stable EZO tail and failed-read cache invalidation");}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
