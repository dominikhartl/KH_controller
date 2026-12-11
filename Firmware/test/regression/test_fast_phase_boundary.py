"""Legacy and new fast thresholds cannot enter the Gran/endpoint region."""
from pathlib import Path
import re
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
source=(root/'src/config_store.cpp').read_text()
methods='\n'.join(re.findall(r'(?:float|void) ConfigStore::(?:getFastTitrationPH|setFastTitrationPH)\([^\n]+',source))
code='''#include <cassert>
constexpr float FAST_TITRATION_PH_DEFAULT=5.5f, GRAN_REGION_PH=5.0f;
float clampf(float v,float lo,float hi){return v<lo?lo:v>hi?hi:v;}
struct Prefs {float value=4;float getFloat(const char*,float){return value;}void putFloat(const char*,float v){value=v;}};
struct ConfigStore {Prefs prefs;float getFastTitrationPH();void setFastTitrationPH(float);};
'''+methods+'''
int main(){ConfigStore c;assert(c.getFastTitrationPH()==5);c.setFastTitrationPH(4);assert(c.prefs.value==5);c.setFastTitrationPH(5.5);assert(c.getFastTitrationPH()==5.5);c.setFastTitrationPH(7);assert(c.getFastTitrationPH()==7);}
'''
with tempfile.TemporaryDirectory() as directory:
 path=Path(directory);(path/'test.cpp').write_text(code)
 subprocess.run(['c++', '-std=c++11',str(path/'test.cpp'),'-o',str(path/'test')],check=True)
 subprocess.run([str(path/'test')],check=True)
print('Fast phase stops no lower than the Gran boundary, including legacy saved settings')
