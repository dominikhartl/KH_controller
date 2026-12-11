"""Exercise the production titration function with a network-mode spy."""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

class MotorNetworkTests(unittest.TestCase):
    def test_titration_suppresses_reconnect_and_restores_mode(self):
        source = (ROOT / 'src/motors.cpp').read_text()
        body = source[source.index('bool titrate('):source.index('// Small reverse move')]
        body += source[source.index('void titrationAntiSuckback('):source.index('// Motor ramp test:')]
        code = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
using std::isfinite;
struct MQTT { bool motorMode=false; void setMotorMode(bool v){ motorMode=v; } } mqttManager;
struct Stepper { void setSpeedInHz(int){} void setAcceleration(int){} } stepper;
Stepper* titrateStepper=&stepper;
bool motorFault=false, moveOk=true;
constexpr int MOTOR_STEPS_PER_UNIT=16, EN_PIN2=2, LOW=0, HIGH=1;
constexpr int MOTOR_ENABLE_DELAY_MS=10, TITRATE_ACCEL_THRESHOLD=10;
constexpr int MOTOR_ACCEL_STEPS_S2=100, TITRATION_TIMEOUT_MS=1000, MOTOR_START_RPM=10;
void setCrashHint(const char*){}
int digitalRead(int){return LOW;}
void digitalWrite(int,int){}
void delay(int){}
int rpmToHz(float v){return (int)v;}
struct SerialMock{void println(const char*){}} Serial;
bool (*abortCb)()=nullptr;void stopAllMotors(){}
enum class MotorFaultCode{InvalidRequest,Uninitialized};
enum class MotorId{Sample,Titration};
struct Context{MotorId motor;}moveContext;
void resetMoveEvidence(){}
bool failMotor(Stepper*,MotorFaultCode){motorFault=true;return false;}
bool enableMotorOutput(bool){return true;}
const char* motorFailureMessage(const char*){return "failed";}
bool checkDriver(Stepper*,bool){return true;}
bool executeMove(Stepper*,int,int){ assert(mqttManager.motorMode); return moveOk; }
''' + body + r'''
int main(){
  assert(titrate(10,60,false,0)); assert(!mqttManager.motorMode);
  titrationAntiSuckback(10); assert(!mqttManager.motorMode);
  moveOk=false;
  assert(!titrate(10,60,false,0)); assert(!mqttManager.motorMode);
  titrationAntiSuckback(10); assert(!mqttManager.motorMode);
  assert(!titrate(-1,60,false,0)); assert(!mqttManager.motorMode);
}
'''
        with tempfile.TemporaryDirectory() as d:
            path = pathlib.Path(d)
            (path/'test.cpp').write_text(code)
            subprocess.run(['c++','-std=c++11',str(path/'test.cpp'),'-o',str(path/'test')],check=True)
            subprocess.run([str(path/'test')],check=True)

if __name__ == '__main__': unittest.main()
