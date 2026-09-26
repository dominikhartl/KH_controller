"""Execute production abort exits/cleanup with no-op hardware boundary doubles."""
from pathlib import Path
import subprocess,tempfile
r=Path(__file__).resolve().parents[2];s=(r/'src/main.cpp').read_text();s=s[s.index('KHResult measureKH() {'):s.index('// --- MQTT callback ---')]
start=s.index('if (abortRequested) { abortRequested = false; stopStirrer();') if 'if (abortRequested) { abortRequested = false; stopStirrer();' in s else s.index('if (abortRequested) { stopStirrer();')
end=s.index('\n',start);early=s[start:end]
a=s.index('  publishMessage(doneBuf);');b=s.index('  return result;',a)+len('  return result;');late=s[a:b]
code='''#include <cmath>
#include <cstdio>
using namespace std;
bool abortRequested=true,isMeasuringKH=true;
struct KHResult {float khValue=8;bool hardwareFault=false;unsigned long elapsedSec=0;};
void stopStirrer(){}void digitalWrite(int,int){}void clearMultiWashContext(){}void publishError(const char*){}void setMeasPhase(int){}void publishMessage(const char*){}void setStabNoiseCaptureEnabled(bool){}
bool hasMotorFault(){return false;}unsigned long millis(){return 1000;}
const int EN_PIN2=1,HIGH=1;
KHResult early(){KHResult result;'''+early+'''return result;}
KHResult late(){KHResult result;const char* doneBuf="";unsigned long measStartMs=0;
'''+late+'''}
int main(){early();if(!abortRequested){puts("FAIL: early abort erased before experiment loop observes it");return 1;}
abortRequested=true;auto r=late();if(!abortRequested||!isnan(r.khValue)){puts("FAIL: cleanup abort must survive and invalidate KH");return 1;}
puts("PASS: early and cleanup cancellation persist to caller");}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
 subprocess.run([str(p/'t')],check=True)
