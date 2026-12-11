from pathlib import Path
import subprocess,tempfile
s=(Path(__file__).resolve().parents[2]/'src/web_server.cpp').read_text()
b=s[s.index('float computeKHSlope() {'):s.index('  uint32_t now =',s.index('float computeKHSlope() {'))]
code='''#include <cmath>
#include <cassert>
float cachedKHSlope=1,cachedKHIntercept=8,cachedSlopeCI=.2;
unsigned cachedSlopeT0=123;int cachedSlopeNPts=4;
struct {bool exists(const char*){return false;}} LittleFS;
'''+b+'''return NAN;} int main(){assert(std::isnan(computeKHSlope()));assert(std::isnan(cachedKHSlope));assert(cachedSlopeNPts==0);assert(cachedSlopeT0==0);}'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17',str(p),'-o',d+'/test'],check=True)
 subprocess.run([d+'/test'],check=True)
print('PASS missing history clears previously valid trend')
