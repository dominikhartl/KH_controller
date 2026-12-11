"""Exercise the production operation boundary before dispatch to hardware bodies."""
from pathlib import Path
import subprocess, tempfile, unittest

ROOT = Path(__file__).resolve().parents[2]

class OperationRecoveryTests(unittest.TestCase):
    def test_failed_preflight_cannot_reuse_calibration_or_old_measurement_curve(self):
        source = (ROOT / 'src/main.cpp').read_text()
        command = source.split('void processPendingCommand() {', 1)[1].split('  switch (cmd)', 1)[0]
        measurement = source.split('KHResult measureKH() {', 1)[1].split('  setMotorOperationContext(result.runId,"measurement prefill");', 1)[0]
        code = r'''
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
bool abortRequested=false,rawMeasurementActive=false,isMeasuringKH=false;
struct Config{int sample=350,titration=6000;void setPendingSampleCalRevolutions(int v){sample=v;}void setPendingTitrationCalUnits(int v){titration=v;}}configStore;
struct Control{char cmd=0;char take(){char c=cmd;cmd=0;return c;}}operationControl;
struct OperationLeaseEnd{};
enum class MotorMask{Sample=1,Titration=2,Both=3};
int stopped=0,preflights=0,contexts=0;uint32_t operationId=0;
uint32_t nextOperationId(){return ++operationId;}
void stopAllMotors(){++stopped;}void serviceFaultStore(bool){}
void setLoopHint(const char*){}
void publishMessage(const char*){}void publishError(const char*){}
const char* motorFailureMessage(const char*){return "UART unavailable";}
bool prepareMotorOperation(uint32_t,MotorMask){++preflights;return false;}
bool hasMotorFault(){return true;}void setMeasPhase(int){}
void setMotorOperationContext(uint32_t,const char*){++contexts;}
int units=123,g_titrProgramLen=9;bool g_titrProgramTrunc=true;
int analysisPoints=15,chartPoints=15;
struct TitrationPoint{};void storeAnalysisPoints(TitrationPoint*,int n){analysisPoints=n;}
void broadcastTitrationStart(uint32_t){chartPoints=0;}
struct KHResult{float khValue,khGran,khEndpoint,khCI,crossValDiff,granSlopeRatio,measurementTemp;uint32_t runId;bool rawRun,hardwareFault=false;};
void processPendingCommand(){
''' + command + r'''
}
KHResult measureKH(){
''' + measurement + r'''
return result;}
int main(){
 operationControl.cmd='S';processPendingCommand();assert(configStore.sample==0);assert(preflights==1&&contexts==0&&stopped==1);
 operationControl.cmd='t';processPendingCommand();assert(configStore.titration==0);assert(preflights==2&&contexts==0&&stopped==2);
 configStore.sample=350;abortRequested=true;operationControl.cmd='S';processPendingCommand();assert(configStore.sample==0&&preflights==2);
 abortRequested=false;auto r=measureKH();assert(r.hardwareFault&&isnan(r.khValue));
 assert(analysisPoints==0&&chartPoints==0&&units==0&&g_titrProgramLen==0&&!g_titrProgramTrunc);
 assert(!isMeasuringKH&&stopped==3);
}
'''
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'t.cpp').write_text(code)
            subprocess.run(['c++','-std=c++17',str(p/'t.cpp'),'-o',str(p/'t')],check=True)
            subprocess.run([str(p/'t')],check=True)

if __name__ == '__main__': unittest.main()
