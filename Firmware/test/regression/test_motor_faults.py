"""Exercise the complete production motor implementation against simulated IO."""
from pathlib import Path
import subprocess,tempfile,unittest,re
ROOT=Path(__file__).resolve().parents[2]
class MotorFaultTests(unittest.TestCase):
 def test_fault_and_recovery(self):
  source=re.sub(r'^#include .*\n','',(ROOT/'src/motors.cpp').read_text(),flags=re.M)
  prefix=r'''
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <climits>
#include <algorithm>
#include "motors.h"
#include "fault_state.h"
#include "motor_schedule_policy.h"
using namespace std;
#define RTC_NOINIT_ATTR
#define LOW 0
#define HIGH 1
uint32_t clockMs=100; unsigned long millis(){return clockMs;}
void delay(unsigned long ms){clockMs+=ms;}
void esp_task_wdt_reset(){}
int pins[40]; void digitalWrite(int p,int v){pins[p]=v;} int digitalRead(int p){return pins[p];}
constexpr int EN_PIN1=1,EN_PIN2=2,STEP_PIN1=3,STEP_PIN2=4,DIR_PIN1=5,DIR_PIN2=6;
constexpr int STEPS_PER_REVOLUTION=1600,MOTOR_STEPS_PER_UNIT=16,MOTOR_TARGET_RPM=100,MOTOR_START_RPM=30,TITRATION_RPM=100,MOTOR_ACCEL_STEPS_S2=10000,MOTOR_ENABLE_DELAY_MS=1,BACKLASH_COMPENSATION_STEPS=10,SAMPLE_PUMP_TIMEOUT_MS=600000,TITRATION_TIMEOUT_MS=180000,MOTOR_HOLD_MS=1,TITRATE_ACCEL_THRESHOLD=10;
struct SerialMock {template<class...T> void printf(const char*,T...){} void println(const char*){}} Serial;
struct MQTT {void setMotorMode(bool){} } mqttManager;
struct FastAccelStepper {int32_t pos=0;int result=0;bool running=false;bool incomplete=false,sticky=false;void setDirectionPin(int){}void setSpeedInHz(int){}void setAcceleration(int){}bool isRunning(){return running;}int32_t getCurrentPosition(){return pos;}void forceStopAndNewPosition(int32_t p){if(!sticky)running=false;pos=p;}int move(int32_t n){if(!result&&!incomplete)pos+=n;return result;}};
struct FastAccelStepperEngine {FastAccelStepper motors[2];int n=0;void init(int){} FastAccelStepper* stepperConnectToPin(int){return &motors[n++];}};
void startStirrer(){}void stopStirrer(){}void publishMessage(const char*){}
bool uartOk=true;uint32_t driverStatus=0;int checks=0,configureCount=0;int failuresRemaining=0;
void refreshMotorDriverModes(){}
bool isTMCDetected(){return true;}bool isMotorUARTRequired(bool){return true;}
bool readMotorDriverStatus(bool,uint32_t& s){++checks;s=driverStatus;if(failuresRemaining>0){--failuresRemaining;return false;}return uartOk;}
bool reconfigureMotorDriver(bool){++configureCount;return uartOk;}
FaultState fstate;struct Status{MotorFaultRecord first;bool motorFault;};Status copyRecoveryStatus(){return {fstate.first,fstate.active};}
void recordMotorFault(const MotorFaultRecord& f){fstate.capture(f);}void beginFaultAttempt(uint32_t n){fstate.beginAttempt(n);}void motorRecoverySucceeded(){fstate.recovered();}void setRecoveryInProgress(bool){}void recordRecoveryEvent(const char*){}
'''
  tests=r'''
int main(){
 pins[1]=pins[2]=HIGH;initMotors();
 assert(prepareMotorOperation(1,MotorMask::Both));
 assert(pins[1]==HIGH&&pins[2]==HIGH);
 uartOk=false;assert(!titrate(10,100,false,0));
 assert(hasMotorFault());assert(fstate.first.code==MotorFaultCode::UartUnavailable);assert(pins[1]==HIGH&&pins[2]==HIGH);
 auto first=fstate.first;assert(!removeSample(5,100));assert(fstate.first.code==first.code&&fstate.first.motor==first.motor);
 uartOk=true;assert(prepareMotorOperation(2,MotorMask::Both));assert(!hasMotorFault());assert(titrate(10,100,false,0));
 titrateStepper->result=-1;assert(!titrate(10,100,false,0));assert(fstate.first.code==MotorFaultCode::CommandRejected);
 titrateStepper->result=0;assert(prepareMotorOperation(3,MotorMask::Titration));
 titrateStepper->incomplete=true;assert(!titrate(10,100,false,0));assert(fstate.first.code==MotorFaultCode::IncompleteSteps);
 titrateStepper->incomplete=false;assert(prepareMotorOperation(4,MotorMask::Both));
 driverStatus=2;assert(!titrate(10,100,false,0));assert(fstate.first.code==MotorFaultCode::DriverShutdown);
 driverStatus=0;failuresRemaining=2;uint32_t before=clockMs;assert(prepareMotorOperation(5,MotorMask::Sample));assert(clockMs-before>=5000);
 uartOk=false;before=clockMs;assert(!prepareMotorOperation(6,MotorMask::Sample));assert(clockMs-before>=5000&&clockMs-before<6000);assert(pins[1]==HIGH&&pins[2]==HIGH);
 uartOk=true;assert(prepareMotorOperation(7,MotorMask::Both));titrateStepper->running=true;titrateStepper->sticky=true;
 assert(!prepareMotorOperation(8,MotorMask::Sample));assert(hasMotorFault());
 titrateStepper->sticky=false;assert(prepareMotorOperation(9,MotorMask::Both));
 driverStatus=2;assert(!verifyTitrationDriver());assert(hasMotorFault());assert(pins[1]==HIGH&&pins[2]==HIGH);
 driverStatus=0;assert(prepareMotorOperation(10,MotorMask::Both));
 setMotorOperationContext(10,"test deadline");titrateStepper->running=true;
 assert(!executeMove(titrateStepper,16,100));assert(fstate.first.code==MotorFaultCode::Timeout);
 assert(fstate.first.deadlineMs==100&&fstate.first.elapsedMs>100&&fstate.first.stepsValid);
 assert(!getMotorCrashHint());assert(prepareMotorOperation(11,MotorMask::Both));
 assert(!titrate(-1,100,false,0));assert(fstate.first.code==MotorFaultCode::InvalidRequest);
 assert(prepareMotorOperation(12,MotorMask::Both));auto* saved=titrateStepper;titrateStepper=nullptr;
 assert(!titrate(1,100,false,0));assert(fstate.first.code==MotorFaultCode::Uninitialized);assert(fstate.first.motor==MotorId::Titration);
 titrateStepper=saved;assert(prepareMotorOperation(13,MotorMask::Both));
 setMotorAbortCallback([](){return true;});assert(!titrate(10,100,false,0));assert(!hasMotorFault());assert(pins[1]==HIGH&&pins[2]==HIGH);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(prefix+source+tests)
   subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__':unittest.main()
