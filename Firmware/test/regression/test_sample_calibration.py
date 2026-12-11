"""Run the real calibration transaction and pump-run completion code with fake hardware."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
config = (root / 'src/config_store.cpp').read_text()
main = (root / 'src/main.cpp').read_text()

def function(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]

methods = ['int ConfigStore::getPendingSampleCalRevolutions',
           'void ConfigStore::setPendingSampleCalRevolutions',
           'bool ConfigStore::savePendingSampleCalibration',
           'void ConfigStore::setSampleCalRevolutions']
code = r'''
#include <cassert>
const char* motorFailureMessage(const char* m){return m;}
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <algorithm>
#include <ctime>
using std::max;
int clampi(int v,int lo,int hi){return std::max(lo,std::min(v,hi));}
static int pendingSampleRevolutions = 0;
struct Preferences {
 int revs=350; float factor=4.55f;
 size_t putInt(const char*,int v){revs=v;return sizeof(v);}
 size_t putFloat(const char*,float v){factor=v;return sizeof(v);}
};
struct ConfigStore {
 Preferences prefs; uint32_t timestamp=0;
 int getPendingSampleCalRevolutions();
 void setPendingSampleCalRevolutions(int);
 bool savePendingSampleCalibration(float);
 void setSampleCalRevolutions(int);
 int getSampleCalRevolutions(){return prefs.revs;}
 float getSampleCalRevsPerML(){return prefs.factor;}
 void setSampleCalTimestamp(uint32_t v){timestamp=v;}
 float getSamplePumpRPM(){return 50;}
 int getNumWashes(){return 2;}
 bool getScavengeEnabled(){return false;}
} configStore;
bool aborted=false, fault=false; int washes=0,failAt=0;
bool isAbortRequested(){return aborted;}
bool hasMotorFault(){return fault;}
void broadcastProgress(int){} void publishMessage(const char*){} void publishError(const char*){}
void setMultiWashContext(int){} void clearMultiWashContext(){} void delay(int){}
bool washSampleVol(int,int,float,int){++washes;return washes!=failAt;}
'''
code += '\n'.join(function(config, method) for method in methods)
code += '\n' + function(main, 'void calibrateSamplePump() {')
code += r'''
int main(){
 assert(!configStore.savePendingSampleCalibration(70));
 configStore.setPendingSampleCalRevolutions(350);
 failAt=1;calibrateSamplePump();
 assert(configStore.getPendingSampleCalRevolutions()==0);
 assert(!configStore.savePendingSampleCalibration(20));
 assert(configStore.timestamp==0 && configStore.prefs.factor==4.55f);
 washes=0;failAt=0;aborted=true;calibrateSamplePump();
 assert(configStore.getPendingSampleCalRevolutions()==0);
 aborted=false;fault=true;calibrateSamplePump();
 assert(configStore.getPendingSampleCalRevolutions()==0);
 fault=false;calibrateSamplePump();
 assert(configStore.getPendingSampleCalRevolutions()==350);
 assert(configStore.timestamp==0);
 assert(!configStore.savePendingSampleCalibration(NAN));
 assert(!configStore.savePendingSampleCalibration(.1f));
 assert(configStore.savePendingSampleCalibration(70));
 assert(configStore.prefs.factor==5 && configStore.timestamp>0);
 assert(!configStore.savePendingSampleCalibration(70));
 calibrateSamplePump();configStore.setSampleCalRevolutions(400);
 assert(!configStore.savePendingSampleCalibration(70));
}
'''
with tempfile.TemporaryDirectory() as directory:
    path=Path(directory)
    (path/'test.cpp').write_text(code)
    subprocess.run(['c++','-std=c++11',str(path/'test.cpp'),'-o',str(path/'test')],check=True)
    subprocess.run([str(path/'test')],check=True)
print('Sample calibration requires a successful run and consumes its captured revolutions')
