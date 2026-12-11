#include "temperature.h"
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "pins.h"
#include "config_store.h"
#include "fault_store.h"
extern void publishMessage(const char*);
extern bool isAbortRequested();
static OneWire bus(TEMP_SENSOR_PIN);
static DallasTemperature sensor(&bus);
static portMUX_TYPE tempMux=portMUX_INITIALIZER_UNLOCKED;
static TemperatureSnapshot snapshot;
// Hardware/state-machine fields are exclusively owned by loopTask.
static TemperatureSnapshot current;
static bool ready=false, found=false, converting=false, reinitialized=false, waiting=false;
static uint8_t attempts=0, failedCycles=0;
static uint32_t lastAction=0, interval=0;
static bool frozen=false;
static float frozenTemperature=NAN;
void freezeMeasurementTemperature(float t){frozenTemperature=t;frozen=true;}
void unfreezeMeasurementTemperature(){frozen=false;}
static void saveSnapshot(){portENTER_CRITICAL(&tempMux);snapshot=current;portEXIT_CRITICAL(&tempMux);}
TemperatureSnapshot copyTemperatureStatus(){
  portENTER_CRITICAL(&tempMux);auto s=snapshot;portEXIT_CRITICAL(&tempMux);
  s.ageMs=s.sequence?(uint32_t)(millis()-s.lastGoodMs):0;
  s.valid=s.valid&&s.ageMs<=120000;if(!s.valid)s.value=NAN;return s;
}
float getCachedWaterTemperatureC(){return copyTemperatureStatus().value;}
float getWaterTemperatureC(){return getCachedWaterTemperatureC();}
bool hasTemperatureSensor(){return copyTemperatureStatus().valid;}
float getMeasurementTemperatureC(){if(frozen)return frozenTemperature;float t=getWaterTemperatureC();return isfinite(t)?t:configStore.getMeasTempC();}
static bool discover(){
  sensor.begin();found=sensor.getDeviceCount()>0;
  if(found){sensor.setResolution(12);current.parasitePower=sensor.isParasitePowerMode();sensor.setWaitForConversion(current.parasitePower);}
  return found;
}
static void failedCycle(uint32_t now){
  if(failedCycles<255)++failedCycles;
  if(failedCycles>=3&&!reinitialized){bus.begin(TEMP_SENSOR_PIN);reinitialized=true;recordRecoveryEvent("Temperature bus reinitialized after repeated failures");}
  interval=reinitialized?60000:30000;lastAction=now;waiting=true;attempts=0;found=false;
  current.state=TemperatureState::Backoff;saveSnapshot();
}
void initTemperature(){
  ready=true;current={};found=false;converting=false;reinitialized=false;waiting=false;attempts=0;failedCycles=0;interval=0;
  for(int i=0;i<5;++i){if(discover())break;if(i<4)delay(200);}
  if(!found){recordRecoveryEvent("Temperature unavailable; using configured fallback");failedCycle(millis());}
  else {lastAction=millis();saveSnapshot();}
}
void serviceTemperature(uint32_t now,bool allowed,uint32_t budget){
  if(!ready||!allowed)return;
  const uint32_t started=millis();
  if(waiting && (uint32_t)(now-lastAction)<interval)return;
  if(!converting){
    waiting=false;
    if(!found&&!discover()){++current.failures;failedCycle(now);return;}
    // Power mode is only known after discovery. Reserve a full conversion before
    // starting parasite-powered work, including time already spent discovering.
    const uint32_t spent=millis()-started;
    if(current.parasitePower && (spent>=budget || budget-spent<750)){saveSnapshot();return;}
    current.state=attempts?TemperatureState::Retrying:TemperatureState::Converting;
    sensor.requestTemperatures();lastAction=millis();converting=true;saveSnapshot();
    if(!current.parasitePower)return;
    now=millis(); // parasite conversion waited while providing power, only at safe idle points
  }
  if(!current.parasitePower && (uint32_t)(now-lastAction)<750)return;
  float t=sensor.getTempCByIndex(0);converting=false;
  if(isfinite(t)&&t>=-55&&t<=125&&t!=85){
    if(!current.valid){++current.recoveries;recordRecoveryEvent("Temperature sensor reading recovered");publishMessage("Temperature sensor reading recovered");}
    current.value=t;current.valid=true;current.lastGoodMs=now;++current.sequence;current.state=TemperatureState::Healthy;
    attempts=failedCycles=0;reinitialized=false;lastAction=now;interval=10000;waiting=true;saveSnapshot();return;
  }
  if(current.valid){recordRecoveryEvent("Temperature lost; using configured fallback");publishMessage("Temperature lost; using configured fallback");}
  current.valid=false;current.value=NAN;++current.failures;++attempts;found=false;
  if(attempts>=3){failedCycle(now);return;}
  current.state=TemperatureState::Retrying;lastAction=now;interval=50;waiting=true;saveSnapshot();
}
bool acquireTemperature(uint32_t maxAge,uint32_t budget,float& out){
  uint32_t start=millis();
  do {
    if(isAbortRequested())return false;
    auto s=copyTemperatureStatus();if(s.valid&&s.ageMs<=maxAge){out=s.value;return true;}
    // Do not turn a caller's request into a bypass of the outage backoff.
    if(current.state==TemperatureState::Backoff && (uint32_t)(millis()-lastAction)<interval)return false;
    if(s.valid&&s.ageMs>maxAge&&waiting){waiting=false;}
    const uint32_t elapsed=millis()-start;
    if(elapsed>=budget)return false;
    if(current.parasitePower && !converting && budget-elapsed<750)return false;
    serviceTemperature(millis(),true,budget-elapsed);esp_task_wdt_reset();
    // delay yields to WiFi/AsyncTCP (including abort); no synchronous DNS/TCP reconnect here.
    const uint32_t spent=millis()-start;
    if(spent<budget)delay(budget-spent<10?budget-spent:10);
  }while((uint32_t)(millis()-start)<budget);
  auto s=copyTemperatureStatus();if(s.valid&&s.ageMs<=maxAge){out=s.value;return true;}return false;
}
