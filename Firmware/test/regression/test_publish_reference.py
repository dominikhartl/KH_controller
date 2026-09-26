"""Compile actual publishKHResult with host boundary fakes; run from any directory."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[2] / 'src/main.cpp').read_text()
start = source.index('static void publishKHResult(')
end = source.index('\n}\n', start) + 3
production = source[start:end]
confidence_start = source.index('static float computeConfidence(')
confidence_end = source.index('\n}\n', confidence_start) + 3
confidence = source[confidence_start:confidence_end]
prefix = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <cstring>
using std::min; using std::max; using std::isfinite; using std::isnan;
bool isEZOActive(){return false;} bool isExternalADCActive(){return true;}
struct KHResult {
 bool rawRun=false,suspect=false,hardwareFault=false,usedGran=true;
 float khValue=8,startPH=8,confidence=1,granR2=1,hclUsed=2,endpointPH=4;
 float khGran=8,khEndpoint=8,probeNoiseMv=1,khCI=0,granWinLow=0,granWinHigh=0;
 int phReversals=0;
 float granSlopeRatio=.56f,crossValDiff=.2f;
};
struct Store {
 float base=1, cv=.1f, kh=0; uint32_t baseTs=1,titrCal=0,phCal=0; int writes=0;
 void setLastKH(float v){kh=v;++writes;} void setLastStartPH(float){++writes;}
 float getCrossValEMA(){return cv;} void setCrossValEMA(float v){cv=v;++writes;}
 uint32_t getTitrationCalTimestamp(){return titrCal;} uint32_t getCalTimestamp(){return phCal;}
 float getSlopeRatioBase(){return base;} uint32_t getSlopeRatioBaseTs(){return baseTs;}
 void setSlopeRatioBase(float v){base=v;++writes;} void setSlopeRatioBaseTs(uint32_t v){baseTs=v;++writes;}
 float getDropVolumeUL(){return 20;} float getGranBurstRPM(){return 100;}
 float getKHEMAAlpha(){return .2f;} float getKHEMA(){return NAN;} void setKHEMA(float){++writes;}
} configStore;
struct Mqtt { int published=0; template<class... T> void publish(T...){++published;} } mqttManager;
struct SerialType { template<class... T> void printf(T...){} } Serial;
const char *MQkhValue="",*MQstartpH="",*MQconfidence="",*MQgranR2="",*MQkhSmooth="",*MQkhSlope="";
float lastConfidence=0; int g_titrProgramLen=0; bool g_titrProgramTrunc=false; void* g_titrProgram=nullptr;
void storeLastKHResult(const KHResult&){} void updateCachedKH(float){} void updateCachedLastStartPH(float){}
template<class... T> void appendHistory(T...){} template<class... T> void appendGranHistory(T...){}
void saveTitrationProgram(void*,int){} float getAcidEfficiency(){return 1;}
float computeKHSlope(){return NAN;} void computePredictionCurve(){} void broadcastState(){}
'''
tests = r'''
bool near(float a,float b){return std::fabs(a-b)<1e-6f;}
int main(){
 KHResult r;
 const float score=computeConfidence(.999f,true,20,0,"Good",.2f,1,0,20,1.f);
 assert(near(score,computeConfidence(.999f,true,20,0,"Good",.2f,1,0,20,.56f)));
 // An accepted .56 observation refreshes a pre-calibration reference after EITHER calibration.
 for(int calibration=0;calibration<2;++calibration){
   configStore=Store{};
   if(calibration==0) configStore.titrCal=2; else configStore.phCal=2;
   publishKHResult(r);
   assert(near(configStore.base,.56f)); assert(configStore.baseTs>2);
   assert(near(configStore.cv,.12f)); assert(near(configStore.kh,8));
 }
 // A reference established after both calibrations remains stable.
 configStore=Store{}; configStore.baseTs=4; configStore.titrCal=2;configStore.phCal=3;
 publishKHResult(r); assert(near(configStore.base,1)); assert(near(configStore.cv,.12f));
 // Fresh reference absent: accepted positive observation establishes it even outside old absolute band.
 configStore=Store{}; configStore.base=NAN; publishKHResult(r); assert(near(configStore.base,.56f));
 // Invalid ratio does not establish a reference; it does not suppress accepted cross-val EMA.
 for(float ratio : {0.f,-1.f,NAN,INFINITY}){
   configStore=Store{}; configStore.titrCal=2; r.granSlopeRatio=ratio;
   publishKHResult(r); assert(near(configStore.base,1));assert(near(configStore.cv,.12f));
 }
 // Raw, suspect, faulted, or nonfinite observations cannot mutate calibration or control state.
 for(int rejected=0;rejected<5;++rejected){
   configStore=Store{}; configStore.titrCal=2; mqttManager.published=0;r=KHResult{};
   if(rejected==0)r.rawRun=true; if(rejected==1)r.suspect=true;
   if(rejected==2)r.hardwareFault=true; if(rejected==3)r.khValue=NAN; if(rejected==4)r.khValue=INFINITY;
   publishKHResult(r); assert(configStore.writes==0);assert(mqttManager.published==0);
 }
 puts("publish reference regression PASS");
}
'''
with tempfile.TemporaryDirectory(prefix='kh-publish-test-') as directory:
    cpp=Path(directory)/'test.cpp'; binary=Path(directory)/'test'
    def run(body):
        cpp.write_text(prefix+body+confidence+tests)
        subprocess.run(['c++','-std=c++11','-Wall','-Wextra','-Werror',str(cpp),'-o',str(binary)],check=True)
        return subprocess.run([str(binary)],capture_output=True,text=True)
    result=run(production)
    assert result.returncode==0, result.stderr
    print(result.stdout.strip())
    # Mutations confirm both the old band restriction and missing raw-run guard are detected.
    mutants=[production.replace('r.granSlopeRatio > 0)', 'r.granSlopeRatio > 0.75f)'),
             production.replace('r.rawRun || ', '')]
    for mutant in mutants:
        assert mutant != production
        result=run(mutant)
        assert result.returncode!=0, 'Regression did not catch deliberate faulty policy'
    print('Both deliberate policy mutations rejected')
