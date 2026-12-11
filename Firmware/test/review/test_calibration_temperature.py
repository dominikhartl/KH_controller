"""Physical electrode round trips at each point's own temperature, including legacy calibration."""
from pathlib import Path
import subprocess,tempfile
s=(Path(__file__).resolve().parents[2]/'src/measurement.cpp').read_text()
def extract(signature):
 a=s.index(signature);b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
code=r'''#include <cmath>
#include <cassert>
using std::isfinite;
float reference=25,temps[]={20,30,15};
bool isExternalADCActive(){return true;}
float getCalibrationReferenceTemperature(){return reference;}
struct Store{float getCalibrationPointTemperature(int p,bool){return temps[p==4?0:p==7?1:2];}}configStore;
float voltage_4PH,voltage_7PH,voltage_10PH,acidSlope,acidOffset,baseSlope,baseOffset,nernstTempFactor;
float calBuf4,calBuf7,calBuf10;
float bufferPHAtTemp(int p,float t){return p+(p==4?.001f:p==7?-.002f:-.01f)*(t-25);}
// Independently model electrode voltage: sensitivity is proportional to absolute temperature.
float electrode(float ph,float t){return 1500-173*((t+273.15f)/298.15f)*(ph-7);}
'''+''.join(extract(sig) for sig in ['void updateCalibrationBuffers()','static bool linearSegment(','void updateCalibrationFit()','void updateNernstTempCorrection(','static inline float voltageToPH('])+r'''
void verify(){
 voltage_4PH=electrode(bufferPHAtTemp(4,temps[0]),temps[0]);
 voltage_7PH=electrode(bufferPHAtTemp(7,temps[1]),temps[1]);
 voltage_10PH=electrode(bufferPHAtTemp(10,temps[2]),temps[2]);
 updateCalibrationFit();
 float voltages[]={voltage_4PH,voltage_7PH,voltage_10PH};int buffers[]={4,7,10};
 for(int i=0;i<3;i++){updateNernstTempCorrection(temps[i]);assert(fabs(voltageToPH(voltages[i])-bufferPHAtTemp(buffers[i],temps[i]))<.0001);}
 for(float t:{15.f,20.f,25.f,30.f})for(float ph:{4.f,5.f,7.f,8.f,10.f}){updateNernstTempCorrection(t);assert(fabs(voltageToPH(electrode(ph,t))-ph)<.0001);}
}
int main(){verify();temps[0]=temps[1]=temps[2]=20;reference=20;verify();reference=25;verify();}
'''
code='#include <initializer_list>\n'+code
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'t.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17',str(p),'-o',d+'/t'],check=True)
 subprocess.run([d+'/t'],check=True)
print('PASS mixed-temperature and migrated-calibration physical round trips')
