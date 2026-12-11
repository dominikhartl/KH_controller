from pathlib import Path
import subprocess,tempfile,re,unittest
ROOT=Path(__file__).resolve().parents[2]
class DriverTests(unittest.TestCase):
 def test_independent_detection_and_required_mode(self):
  source=re.sub(r'^#include .*\n','',(ROOT/'src/tmc_driver.cpp').read_text(),flags=re.M)
  code=r'''
#include <cassert>
#include <cstdint>
#include <atomic>
#include "tmc_driver.h"
#define SERIAL_8N1 0
const int TMC_SERIAL_BAUD=115200,TMC_UART_RX=1,TMC_UART_TX=2,TMC_SAMPLE_ADDR=0,TMC_TITRATE_ADDR=1,TMC_MICROSTEPS=8,TMC_SAMPLE_RMS_MA=700,TMC_TITRATE_RMS_MA=800;const float TMC_R_SENSE=.11,TMC_TITRATE_HOLD_MULT=.4;
struct HardwareSerial{HardwareSerial(int){}void begin(int,int,int,int){}};
struct Config {uint8_t modes[2]={0,0};uint8_t getDriverMode(bool s){return modes[s?0:1];}void setDriverMode(bool s,uint8_t v){modes[s?0:1]=v;}bool getSampleSpreadCycle(){return false;}bool getTitrateSpreadCycle(){return true;}}configStore;
struct S{template<class...T>void printf(const char*,T...){}void println(const char*){}}Serial;
bool present[2]={true,false};bool ack=true;uint32_t statuses[2]={0,0};
struct TMC2209Stepper{int id;bool CRCerror=false;uint8_t count=0;uint32_t gc=0,cc=0,hc=0;TMC2209Stepper(HardwareSerial*,float,int i):id(i){}void begin(){}uint8_t version(){CRCerror=!present[id];return present[id]?0x21:0;}uint32_t DRV_STATUS(){CRCerror=!present[id];return statuses[id];}uint32_t IOIN(){return 0;}uint8_t IFCNT(){return count;}void rms_current(int,float=1){hc=42;if(ack)count+=3;}void microsteps(int){cc=123;if(ack)++count;}void intpol(bool){if(ack)++count;}void en_spreadCycle(bool b){gc=b;if(ack)++count;}uint32_t GCONF(){return gc;}void GCONF(uint32_t v){gc=v;if(ack)++count;}uint32_t CHOPCONF(){return cc;}void CHOPCONF(uint32_t v){cc=v;if(ack)++count;}uint32_t IHOLD_IRUN(){return hc;}void IHOLD_IRUN(uint32_t v){hc=v;if(ack)++count;}};
'''+source+r'''
int main(){initTMCDrivers();assert(configStore.modes[0]==1);assert((sampleDriver->gc&0xc1)==0xc0);assert((sampleDriver->cc&0x1f000000)==0x15000000);assert(isMotorUARTRequired(true));assert(isMotorUARTRequired(false));uint32_t s;assert(!readMotorDriverStatus(false,s));present[1]=true;assert(reconfigureMotorDriver(false));assert(configStore.modes[1]==1);present[0]=false;assert(isMotorUARTRequired(true));assert(!reconfigureMotorDriver(true));configStore.modes[0]=2;refreshMotorDriverModes();assert(!isMotorUARTRequired(true));assert(reconfigureMotorDriver(true));ack=false;assert(!reconfigureMotorDriver(false));ack=true;statuses[1]=2;assert(!reconfigureMotorDriver(false));}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(code)
   subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__':unittest.main()
