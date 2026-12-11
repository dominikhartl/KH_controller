"""Exercise production journal IO with torn writes, reboot, and full storage."""
from pathlib import Path
import unittest,subprocess,tempfile,re
ROOT=Path(__file__).resolve().parents[2]
class StoreTests(unittest.TestCase):
 def test_durable_evidence(self):
  src=re.sub(r'^#include .*\n','',(ROOT/'src/fault_store.cpp').read_text(),flags=re.M)
  code=r'''
#include "fault_store.h"
#include <cassert>
#include <atomic>
#include <ctime>
#include <map>
#include <string>
#include <cstring>
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
uint32_t clockMs=100;uint32_t millis(){return clockMs;}int esp_reset_reason(){return 1;}
struct Log{void println(const char*){}}Serial;
std::map<std::string,std::string> files;bool failWrite=false;int writes=0;
struct File{std::string name;bool valid=false;operator bool()const{return valid;}size_t size(){return files[name].size();}size_t read(uint8_t* p,size_t n){if(files[name].size()<n)return 0;memcpy(p,files[name].data(),n);return n;}size_t write(const uint8_t* p,size_t n){++writes;if(failWrite)n/=2;files[name]=std::string((const char*)p,n);return n;}void close(){}void flush(){}};
struct FS{bool exists(const char* n){return files.count(n)!=0;}File open(const char* name,const char* mode){if(*mode=='w'){files[name]="";return {name,true};}return {name,files.count(name)!=0};}void mkdir(const char*){}}LittleFS;
'''+src+r'''
int main(){
 initFaultStore();recordControllerError("pump UART failure");serviceFaultStore(false);assert(writes==0);
 serviceFaultStore(true);assert(writes==1);
 recordRecoveryEvent("Temperature recovered");clockMs+=5001;serviceFaultStore(true);assert(writes==2);
 status={};journal={};initFaultStore();assert(!strcmp(copyRecoveryStatus().lastError,"pump UART failure"));
 assert(!copyRecoveryStatus().motorFault);
 MotorFaultRecord faultRecord{};faultRecord.code=MotorFaultCode::UartUnavailable;faultRecord.motor=MotorId::Titration;recordMotorFault(faultRecord);
 clockMs+=5001;serviceFaultStore(true);beginFaultAttempt(22);motorRecoverySucceeded();clockMs+=5001;serviceFaultStore(true);
 status={};journal={};initFaultStore();assert(!copyRecoveryStatus().motorFault);
 recordControllerError("independent config error");assert(!strcmp(copyRecoveryStatus().lastError,"independent config error"));
 recordControllerError("second failure");failWrite=true;clockMs+=5001;serviceFaultStore(true);assert(copyRecoveryStatus().storageFault);
 status={};journal={};initFaultStore();assert(strstr(copyRecoveryStatus().lastError,"UART unavailable"));
 failWrite=false;markMeasurementHealthy();clockMs+=5001;serviceFaultStore(true);
 status={};journal={};initFaultStore();assert(!copyRecoveryStatus().measurementFailed);assert(strstr(copyRecoveryStatus().lastError,"UART unavailable"));
 assert(!copyRecoveryStatus().measurementFailed);recordControllerError("configuration rejected");assert(!copyRecoveryStatus().measurementFailed);
 for(int i=0;i<12;i++){char text[30];snprintf(text,sizeof(text),"recovery step %d",i);recordRecoveryEvent(text);}
 JsonDocument doc;addRecoveryJson(doc.to<JsonObject>());assert(doc["events"].size()==8);assert(doc["first_motor_fault"]["cause"]=="UART unavailable");
 // Serialization happens after the snapshot-building function has returned.
 std::string evidence;serializeJson(doc,evidence);assert(evidence.find("recovery step 11")!=std::string::npos);
 assert(sizeof(DiskSnapshot)<8192);
 clockMs+=5001;serviceFaultStore(true);auto sequence=copyRecoveryStatus().errorSequence;
 recordControllerError("new error");clockMs+=5001;serviceFaultStore(true);int count=writes;
 recordControllerError("new error");clockMs+=5001;serviceFaultStore(true);assert(writes==count);
 assert(copyRecoveryStatus().errorSequence==sequence+1);
 // A torn first write is still a file that must be preserved during filesystem uploads.
 files.clear();status={};journal={};fault={};dirty=false;fileMask=0;initFaultStore();
 failWrite=true;recordControllerError("first failure");clockMs+=5001;serviceFaultStore(true);assert(faultFileMask()&1);
 failWrite=false;recordControllerError("Unexpected panic reset (4) interrupted KH measurement; titrate 33 units");markMeasurementFailed();clockMs+=5001;serviceFaultStore(true);
 status={};journal={};initFaultStore();assert(copyRecoveryStatus().measurementFailed);assert(strstr(copyRecoveryStatus().lastError,"panic reset"));
 markMeasurementHealthy();clockMs+=5001;serviceFaultStore(true);status={};journal={};initFaultStore();
 assert(!copyRecoveryStatus().measurementFailed);assert(strstr(copyRecoveryStatus().lastError,"panic reset"));
 initFaultStore(false);assert(!isFaultStoreReady());assert(copyRecoveryStatus().storageFault);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(code)
   subprocess.run(['c++','-std=c++17','-fsanitize=address','-fsanitize-address-use-after-return=always','-fno-omit-frame-pointer','-I',str(ROOT/'src'),'-I',str(ROOT/'.pio/libdeps/serial/ArduinoJson/src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__':unittest.main()
