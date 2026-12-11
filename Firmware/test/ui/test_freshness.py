"""Compile the production cache boundary; publication must not re-date sample acquisition."""
from pathlib import Path
import tempfile,subprocess
source=(Path(__file__).resolve().parents[2]/'src/web_server.cpp').read_text()
body=source[source.index('static float cachedKH ='):source.index('// Last measurement result (for diagnostics download)')]
prefix='''#include <cstdint>
#include <ctime>
#include <cassert>
#include "observation_state.h"
float pH=8;
std::time_t clockNow=1700000000;
std::time_t fakeTime(std::time_t*) {return clockNow;}
#define time fakeTime
struct Store {Observation getObservation(bool){Observation o;o.kh=8;o.completedTimestamp=1699990000;o.sampleTimestamp=1699989000;return o;}float getLastKH(){return 8;} float getLastStartPH(){return 8.4;} float getHClVolume(){return 500;} float getMeasTempC(){return 23;}} configStore;
int getRecentKHValuesWithTime(uint32_t* ts,float* value,int){ts[0]=1699990000;value[0]=8;return 1;}
'''
test='''int main(){initBroadcastCache();assert(acceptedKHTs==1699990000);assert(samplePHTs==1699989000);
recordSamplePHTimestamp(clockNow);updateCachedLastStartPH(8.4);assert(samplePHTs==1700000000);
clockNow+=1800;updateCachedLastStartPH(8.4);updateCachedKH(8.8,1700000100);
assert(samplePHTs==1700000000);assert(acceptedKHTs==1700000100);}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.cpp';p.write_text(prefix+body+test)
 subprocess.run(['c++','-std=c++17','-I',str(Path(__file__).resolve().parents[2]/'src'),str(p),'-o',d+'/test'],check=True)
 subprocess.run([d+'/test'],check=True)
print('PASS acquisition timestamp survives publication')
