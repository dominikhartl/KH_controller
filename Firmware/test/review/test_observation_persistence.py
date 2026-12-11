from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2];s=(root/'src/web_server.cpp').read_text()
def fn(sig):
 a=s.index(sig);b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
# Support the old void signature so the test observes the behavioral failure.
sig='bool acceptKHObservation(' if 'bool acceptKHObservation(' in s else 'void acceptKHObservation('
code=r'''
#include "observation_state.h"
#include <cassert>
struct KHResult{uint32_t runId=2,sampleTimestamp=1800000100,completedTimestamp=1800000200;float khValue=9,startPH=8.2,measurementTemp=25;bool rawRun=false,suspect=false,hardwareFault=false,temperatureFromSensor=true;};
ObservationState observations;float kh=8,sample=8;uint32_t khTime=1800000000,sampleTime=1799999900;int errors=0;
struct Store{Observation durable;bool fail=true;bool saveObservation(const Observation& o,bool){if(fail)return false;durable=o;return true;}}configStore;
void publishError(const char*){++errors;}void markEvidenceStorageFault(){}
void updateCachedKH(float v,uint32_t t){kh=v;khTime=t;}void updateCachedLastStartPH(float p){sample=p;}void recordSamplePHTimestamp(uint32_t t){sampleTime=t;}
'''+fn('static Observation observationFrom(')+fn(sig)+r'''
int main(){
 observations.accepted.runId=1;observations.accepted.kh=8;observations.accepted.completedTimestamp=khTime;configStore.durable=observations.accepted;
 KHResult r;acceptKHObservation(r);
 assert(errors==1);assert(kh==8);assert(observations.accepted.runId==1);assert(observations.accepted.completedTimestamp==configStore.durable.completedTimestamp);
 configStore.fail=false;acceptKHObservation(r);assert(kh==9);assert(khTime==r.completedTimestamp);assert(sampleTime==r.sampleTimestamp);assert(configStore.durable.runId==2);
 observations.accepted=configStore.durable;assert(observations.accepted.kh==kh); // reboot/reconnect snapshot is identical
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'t.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17','-I',str(root/'src'),str(p),'-o',d+'/t'],check=True)
 subprocess.run([d+'/t'],check=True)
print('PASS failed persistence preserves accepted value/time through reconnect and reboot')
