import pathlib,re,subprocess,tempfile
root=pathlib.Path(__file__).resolve().parents[2]
s=(root/'src/config_store.cpp').read_text()
bodies='\n'.join(re.findall(r'(?:int|void) ConfigStore::(?:getMixDelay|setMixDelay)\([^\n]+',s))
code='''#include <cassert>
const int TITRATION_MIX_DELAY_GRAN_MS=3500;
int clampi(int v,int l,int h){return v<l?l:v>h?h:v;}
struct Prefs { int v=3500; int getInt(const char*,int){return v;} void putInt(const char*,int n){v=n;} };
struct ConfigStore { Prefs prefs; int getMixDelay(); void setMixDelay(int); };
'''+bodies+'''
int main(){ ConfigStore c; assert(c.getMixDelay()==3500); c.setMixDelay(10000); assert(c.getMixDelay()==10000); c.setMixDelay(5000); assert(c.getMixDelay()==5000); c.setMixDelay(0); assert(c.getMixDelay()==500); c.setMixDelay(20000); assert(c.getMixDelay()==10000); }
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d); (p/'test.cpp').write_text(code)
 subprocess.run(['c++',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
assert 'id="cfg-mix_delay" step="100" min="500" max="10000"' in (root/'data/www/index.html').read_text()
print('Mix delay limits and persistence pass')
