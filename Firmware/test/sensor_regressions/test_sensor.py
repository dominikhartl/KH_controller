"""Temperature compensation arithmetic; service/recovery is tested separately."""
from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parents[2]
s=(r/'src/measurement.cpp').read_text();a=s.index('void updateNernstTempCorrection(');b=s.index('// Convert voltage',a)
code='''#include <cmath>
#include <cassert>
#include <initializer_list>
using namespace std;
struct Config {float getCalTempC(){return 25;}float getMeasTempC(){return 23;}}configStore;
float getCalibrationReferenceTemperature(){return 25;}
float nernstTempFactor;
'''+s[a:b]+'''
int main(){for(float t:{15.f,21.f,25.f,30.f}){updateNernstTempCorrection(t);float mv=3*59.16f*(t+273.15f)/298.15f;assert(fabs(7-mv/59.16f*nernstTempFactor-4)<1e-5);assert(fabs(7+mv/59.16f*nernstTempFactor-10)<1e-5);}}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
print('PASS: production Nernst temperature compensation')
