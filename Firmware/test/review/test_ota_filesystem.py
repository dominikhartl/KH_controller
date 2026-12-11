from pathlib import Path
import subprocess,tempfile
s=(Path(__file__).resolve().parents[2]/'src/main.cpp').read_text()
def callback(signature):
 a=s.index(signature);b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[b+1:i-1]
code=r'''
#include <cassert>
const int U_SPIFFS=100,OTA_AUTH_ERROR=1,OTA_BEGIN_ERROR=2,OTA_CONNECT_ERROR=3,OTA_RECEIVE_ERROR=4,OTA_END_ERROR=5;
bool available=true,filesystemOTAInProgress=false;
void setFilesystemAvailable(bool ready){available=ready;}void initFaultStore(bool ready){available=ready;}
struct FS{bool mounted=true,mountSucceeds=true;void end(){mounted=false;}bool begin(bool format){assert(!format);mounted=mountSucceeds;return mounted;}}LittleFS;
struct {int getCommand(){return U_SPIFFS;}}ArduinoOTA;
struct {void println(const char*){}void printf(const char*,...){} }Serial;
void start(){
'''+callback('ArduinoOTA.onStart([]() {')+'}\nvoid fail(int error){'+callback('ArduinoOTA.onError([](ota_error_t error) {')+r'''}
int main(){start();assert(!available);assert(!LittleFS.mounted);fail(OTA_RECEIVE_ERROR);assert(available&&LittleFS.mounted);
 start();LittleFS.mountSucceeds=false;fail(OTA_END_ERROR);assert(!available&&!LittleFS.mounted);}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'t.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17',str(p),'-o',d+'/t'],check=True)
 subprocess.run([d+'/t'],check=True)
print('PASS failed filesystem OTA restores mount or reports unavailable without formatting')
