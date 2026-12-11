"""Per-point temperatures must not be replaced by the last buffer temperature."""
from pathlib import Path
import subprocess,tempfile
s=(Path(__file__).resolve().parents[2]/'src/measurement.cpp').read_text()
a=s.index('void updateCalibrationBuffers() {');b=s.index('// Fit a linear segment',a)
code='''#include <cmath>
#include <cassert>
bool isExternalADCActive(){return true;}
float getCalibrationReferenceTemperature(){return 25;}
struct Store{float getCalTempC(){return 25;}float getCalibrationPointTemperature(int p,bool){return p==4?20:25;}}configStore;
float calBuf4,calBuf7,calBuf10;
float bufferPHAtTemp(int p,float t){return p+(p==4?.001f:p==7?-.002f:-.01f)*(t-25);}
'''+s[a:b]+'''
int main(){updateCalibrationBuffers();assert(fabs(calBuf4-(7+(3.995-7)*298.15/293.15))<1e-5);assert(calBuf7==7);assert(calBuf10==10);}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++17',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
