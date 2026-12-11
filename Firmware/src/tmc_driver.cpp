#include "tmc_driver.h"
#include <TMCStepper.h>
#include "pins.h"
#include "config.h"
#include "config_store.h"
#include <atomic>

static HardwareSerial tmcSerial(1);
static TMC2209Stepper* sampleDriver=nullptr;
static TMC2209Stepper* titrateDriver=nullptr;
static std::atomic<bool> detected[2];
static std::atomic<bool> requiredUART[2]{{true},{true}};
void refreshMotorDriverModes(){requiredUART[0]=configStore.getDriverMode(true)!=2;requiredUART[1]=configStore.getDriverMode(false)!=2;}
static TMC2209Stepper* driverFor(bool sample){return sample?sampleDriver:titrateDriver;}
bool isMotorUARTRequired(bool sample){return requiredUART[sample?0:1].load();}
bool isTMCDetected(){return detected[0].load() && detected[1].load();}

bool readMotorDriverStatus(bool sample,uint32_t& status){
  auto* d=driverFor(sample);if(!d)return false;
  status=d->DRV_STATUS();return !d->CRCerror;
}
bool reconfigureMotorDriver(bool sample){
  if(!isMotorUARTRequired(sample))return true;
  auto* d=driverFor(sample);if(!d)return false;
  uint8_t version=d->version();if(d->CRCerror||version!=0x21){detected[sample?0:1]=false;return false;}
  uint32_t status=0;if(!readMotorDriverStatus(sample,status)||(status&0x3e))return false;
  uint8_t configuredBefore=d->IFCNT();if(d->CRCerror)return false;
  d->rms_current(sample?TMC_SAMPLE_RMS_MA:TMC_TITRATE_RMS_MA,sample?0.5f:TMC_TITRATE_HOLD_MULT);
  d->microsteps(TMC_MICROSTEPS);d->intpol(true);
  d->en_spreadCycle(sample?configStore.getSampleSpreadCycle():configStore.getTitrateSpreadCycle());
  uint8_t configuredAfter=d->IFCNT();if(d->CRCerror||(uint8_t)(configuredAfter-configuredBefore)!=6)return false;
  // Explicit intended configuration, not a readback used as its own expected value.
  // UART-selected microsteps, digital current scaling, external sense resistor.
  const bool spread=sample?configStore.getSampleSpreadCycle():configStore.getTitrateSpreadCycle();
  const uint32_t g=0x1c0U|(spread?4U:0U);
  unsigned mres=0;for(unsigned n=256/TMC_MICROSTEPS;n>1;n>>=1)++mres;
  const float ma=sample?TMC_SAMPLE_RMS_MA:TMC_TITRATE_RMS_MA;
  const bool highSense=(uint8_t)(32.0f*1.41421f*ma/1000.0f*(TMC_R_SENSE+0.02f)/0.325f-1)<16;
  const uint32_t c=0x10000053U|(mres<<24)|(highSense?(1U<<17):0U);
  uint32_t h=d->IHOLD_IRUN(); // library's intended write-only current/hold value
  uint8_t before=d->IFCNT();if(d->CRCerror)return false;
  d->GCONF(g);d->CHOPCONF(c);d->IHOLD_IRUN(h);
  uint8_t after=d->IFCNT();if(d->CRCerror||(uint8_t)(after-before)!=3)return false;
  uint32_t actualG=d->GCONF();if(d->CRCerror||actualG!=g)return false;
  uint32_t actualC=d->CHOPCONF();if(d->CRCerror||actualC!=c)return false;
  if(!readMotorDriverStatus(sample,status)||(status&0x3e))return false;
  detected[sample?0:1]=true;
  if(configStore.getDriverMode(sample)==0)configStore.setDriverMode(sample,1);
  return true;
}
bool initTMCDrivers(){
  refreshMotorDriverModes();
  tmcSerial.begin(TMC_SERIAL_BAUD,SERIAL_8N1,TMC_UART_RX,TMC_UART_TX);
  if(!sampleDriver)sampleDriver=new TMC2209Stepper(&tmcSerial,TMC_R_SENSE,TMC_SAMPLE_ADDR);
  if(!titrateDriver)titrateDriver=new TMC2209Stepper(&tmcSerial,TMC_R_SENSE,TMC_TITRATE_ADDR);
  for(int i=0;i<2;++i){
    bool sample=i==0;
    auto* d=driverFor(sample);if(!d)continue;d->begin();
    // Auto-detection never falls back to unmonitored operation. Legacy is explicit.
    detected[sample?0:1]=reconfigureMotorDriver(sample)&&isMotorUARTRequired(sample);
  }
  return isTMCDetected();
}
uint32_t getSampleDrvStatus(){return sampleDriver?sampleDriver->DRV_STATUS():0;}
uint32_t getTitrateDrvStatus(){return titrateDriver?titrateDriver->DRV_STATUS():0;}
uint32_t getSampleIOIN(){return sampleDriver?sampleDriver->IOIN():0;}
uint32_t getTitrateIOIN(){return titrateDriver?titrateDriver->IOIN():0;}
