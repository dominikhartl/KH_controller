"""Exercise the production retry orchestration with simulated measurements (no hardware)."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
s=(root/'src/main.cpp').read_text()
a=s.index('static bool usableKH(');b=s.index('\nvoid measureKHWithValidation()',a)
code=r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>
#include <new>
#include <vector>
#include "retry_selection.h"
using std::isfinite;
struct KHResult{float khValue=8;bool rawRun=false,hardwareFault=false,suspect=false;};
struct KHPrediction{float predicted=8;};
struct TitrationPoint{int id;};struct TitrationStep{int id;};
constexpr int MAX_TITRATION_POINTS=3,MAX_PROGRAM_STEPS=3,KH_OUTLIER_HISTORY_COUNT=3;
int measurementActivity=0;struct ActivityScope{ActivityScope(int){}};
bool rawMeasurementActive=false,aborted=false;int calls=0,curve=0,records=0;
TitrationStep steps[3];TitrationStep* g_titrProgram=steps;int g_titrProgramLen=1;bool g_titrProgramTrunc=false;
std::vector<KHResult> input;std::vector<float> published;
void markMeasurementFailed(){}
void publishMessage(const char*){}void publishError(const char*){}void broadcastState(){}
int getRecentKHValuesWithTime(uint32_t*,float*,int){return 1;}
KHPrediction predictKH(uint32_t*,float*,int,uint32_t){return {};}
KHResult measureKH(){curve=++calls;steps[0].id=calls;return input.at(calls-1);}
bool hasMotorFault(){return false;}bool isAbortRequested(){return aborted;}
bool isSuspect(const KHResult&r,const KHPrediction&p,char*,size_t){return std::isfinite(p.predicted)&&fabs(r.khValue-p.predicted)>.3f;}
void recordAttempt(const KHResult&){++records;}
int copyAnalysisPoints(TitrationPoint*p,int){p[0].id=curve;return 1;}
void storeAnalysisPoints(const TitrationPoint*p,int){curve=p[0].id;}
void publishKHResult(const KHResult&r,uint32_t=0){assert(!r.suspect);published.push_back(r.khValue);}
void publishDeviationAlert(const KHResult&,const KHPrediction&){}
constexpr int PRECISION_TEST_COUNT=3;
unsigned long millis(){return 1000*calls;}
void broadcastProgress(int){}

'''
tests=r'''
void reset(float a,float b){calls=records=0;published.clear();input={{a},{b}};aborted=false;}
int main(){
 reset(8.1,9);runSingleKH(false);assert(calls==1&&records==1&&published[0]==8.1f);
 reset(9,8.2);runSingleKH(false);assert(calls==2&&records==2&&published[0]==8.2f&&curve==2&&steps[0].id==2);
 reset(9,10);runSingleKH(false);assert(calls==2&&records==2&&published[0]==9&&curve==2&&steps[0].id==1);
 reset(9,NAN);runSingleKH(false);assert(calls==2&&published[0]==9&&curve==2);
 reset(9,8);input[1].hardwareFault=true;runSingleKH(false);assert(calls==2&&published.empty());
 reset(9,8);input[0].hardwareFault=true;runSingleKH(false);assert(calls==1&&published.empty());
 reset(9,8);runSingleKH(true);assert(calls==1&&published.empty());
 reset(NAN,8);runSingleKH(false);assert(calls==1&&published.empty());
 reset(9,8);input.push_back({8.5});measureKHPrecisionTest();assert(calls==3&&records==3&&published.size()==3);assert(published[0]==9&&published[1]==8&&published[2]==8.5f);
 reset(9,8);aborted=true;runSingleKH(false);assert(calls==1&&published.empty());
}
'''
with tempfile.TemporaryDirectory() as d:
 pa=s.index('static void measureKHPrecisionTest()');pb=s.index('  broadcastProgress(100);',pa)
 p=Path(d)/'test.cpp';p.write_text(code+s[a:b]+s[pa:pb]+'}\n'+tests)
 subprocess.run(['c++','-std=c++17','-I'+str(root/'src'),str(p),'-o',d+'/test'],check=True)
 subprocess.run([d+'/test'],check=True)
print('Production retry flow: selection, latest curve and selected program, faults, abort, raw and failed runs PASS')
