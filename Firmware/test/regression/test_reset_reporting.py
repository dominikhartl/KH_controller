"""Run the production boot-reset reporting block against error-channel spies."""
from pathlib import Path
import subprocess, tempfile, unittest

ROOT=Path(__file__).resolve().parents[2]

class ResetReportingTests(unittest.TestCase):
    def test_panic_is_retained_and_interrupted_kh_is_failed(self):
        source=(ROOT/'src/main.cpp').read_text()
        start=source.index('    if (reason == ESP_RST_PANIC')
        block=source[start:source.index('    clearMotorCrashHint();',start)]
        code=r'''
#include <cassert>
#include <cstring>
#include <cstdio>
#include <string>
enum {ESP_RST_UNKNOWN,ESP_RST_POWERON,ESP_RST_EXT,ESP_RST_SW,ESP_RST_PANIC,ESP_RST_INT_WDT,ESP_RST_TASK_WDT,ESP_RST_WDT,ESP_RST_DEEPSLEEP,ESP_RST_BROWNOUT};
char lastCrashInfo[64]={};
const char *motor="titrate 33 units",*phase="sched:measure",*fs=nullptr;
const char* getMotorCrashHint(){return motor;}const char* getLoopCrashHint(){return phase;}const char* getFSCrashHint(){return fs;}
int errors=0,failed=0,flushed=0;std::string lastError;
void publishMessage(const char*){}
void publishError(const char* m){++errors;lastError=m;}
void markMeasurementFailed(){++failed;}
bool motorOutputsDisabled(){return true;}
void serviceFaultStore(bool stopped){assert(stopped);++flushed;}
void boot(int reason){
''' + block + r'''
}
int main(){
 boot(ESP_RST_PANIC);assert(errors==1);assert(failed==1);assert(flushed==1);
 assert(lastError.find("panic")!=std::string::npos);assert(lastError.find("titrate 33 units")!=std::string::npos);
 errors=failed=flushed=0;boot(ESP_RST_SW);boot(ESP_RST_POWERON);assert(errors==0&&failed==0&&flushed==0);
 phase="mqtt.loop";motor=nullptr;boot(ESP_RST_PANIC);assert(errors==1&&failed==0);
 errors=failed=flushed=0;phase="kh:measure";boot(ESP_RST_TASK_WDT);assert(errors==1&&failed==1&&flushed==1);
 errors=failed=flushed=0;phase="mqtt.loop";boot(ESP_RST_BROWNOUT);assert(errors==1&&failed==0&&flushed==1);
}
'''
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'t.cpp').write_text(code)
            subprocess.run(['c++','-std=c++17',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
            subprocess.run([str(p/'t')],check=True)

if __name__=='__main__':unittest.main()
