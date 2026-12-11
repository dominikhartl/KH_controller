"""Execute production acquisition functions with controlled I2C failures."""
from pathlib import Path
import subprocess, tempfile, unittest
ROOT=Path(__file__).resolve().parents[2]
def extract(name):
 s=(ROOT/'src/measurement.cpp').read_text();a=s.index(name);a=s.rfind('\n',0,a)+1
 b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
def run(code):
 with tempfile.TemporaryDirectory() as d:
  p=Path(d);(p/'t.cpp').write_text(code)
  subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True,capture_output=True)
  r=subprocess.run([str(p/'t')],capture_output=True,text=True)
  assert r.returncode==0,r.stdout+r.stderr
PREFIX='''#include <cmath>
#include <cstdint>
#include <cassert>
#include <algorithm>
using namespace std;
bool cancelled=false;bool isAbortRequested(){return cancelled;}
unsigned tick=0;unsigned millis(){return tick;}void delay(unsigned n){tick+=n;}void esp_task_wdt_reset(){}
'''
class Acquisition(unittest.TestCase):
 def test_mismatched_gain_is_rejected(self):
  run(PREFIX+'''
const uint8_t ADS1115_I2C_ADDR=0x48,ADS_REG_CONFIG=1,ADS_REG_CONVERSION=0;
const uint16_t ADS_CONFIG_SINGLE_A0=0xC320;const float ADS_MV_PER_BIT=.125f;
struct ADCObservation{ADCObservation(uint16_t){}void config(uint16_t,uint16_t){}void complete(int16_t){}};
struct Bus {int n=0;int gain=0xC5;void beginTransmission(uint8_t){}void write(uint8_t){}int endTransmission(){return 0;}int requestFrom(uint8_t,uint8_t){return 2;}int available(){return 2;}int read(){int bytes[]={gain,0x20,0x20,0};return bytes[n++];}}Wire;
'''+extract('readADS1115Once()')+'''
int main(){assert(isnan(readADS1115Once()));Wire.n=0;Wire.gain=0xC3;assert(readADS1115Once()==1024);cancelled=true;Wire.n=0;assert(isnan(readADS1115Once()));}
''')
 def test_sparse_oversampling_is_rejected(self):
  run(PREFIX+'''
const int ADC_OVERSAMPLING=64,ADS_OVERSAMPLING=16;
bool isPHAcquisitionReady(){return true;}bool adsActive(){return true;}
int reads=0,good=1;
float readADS1115MilliVolts(){return reads++<good?1500.f:NAN;}
float analogReadMilliVolts(int){return 1500;}const int PH_PIN=34;
void sortFloats(float* p,int n){sort(p,p+n);}
'''+extract('readADCTrimmed(int')+'''
int main(){assert(isnan(readADCTrimmed(16,0)));reads=0;good=12;assert(readADCTrimmed(16,0)==1500);cancelled=true;reads=0;good=16;assert(isnan(readADCTrimmed(16,0)));}
''')
 def test_missing_external_sensor_is_unavailable(self):
  run(PREFIX+"""
const int PH_SENSOR_INTERNAL=1;int selectedPHSensor=3;
bool ezo=false,ads=false;bool ezoActive(){return ezo;}bool adsActive(){return ads;}
"""+extract('bool isPHAcquisitionReady()')+"""
int main(){assert(!isPHAcquisitionReady());selectedPHSensor=2;assert(!isPHAcquisitionReady());selectedPHSensor=0;assert(!isPHAcquisitionReady());selectedPHSensor=1;assert(isPHAcquisitionReady());selectedPHSensor=3;ezo=true;assert(isPHAcquisitionReady());}
""")
if __name__=='__main__':unittest.main()
