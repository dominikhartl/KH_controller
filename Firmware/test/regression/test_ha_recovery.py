from pathlib import Path
import unittest,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
class HATests(unittest.TestCase):
 def test_monitoring_payload(self):
  code=r'''
#include "monitoring_payload.h"
#include "observation_state.h"
#include <ctime>
#include <cassert>
#include <cstring>
int main(){
 RecoveryStatus s{};TemperatureSnapshot t{};JsonDocument d;
 fillRecoveryPayload(d.to<JsonObject>(),s,t,23,false);
 assert(d["problem"]==true);assert(d["temperature_fallback"]==true);assert(d["water_temp"].isNull());
 t.valid=true;t.value=24;t.state=TemperatureState::Healthy;t.sequence=1;
 s.motorFault=true;s.errorSequence=7;strcpy(s.lastError,"Titration: UART unavailable");
 fillRecoveryPayload(d.to<JsonObject>(),s,t,23,false);assert(d["motor_fault"]==true);assert(d["temperature_fallback"]==false);assert(d["error_sequence"]==7);
 s.motorFault=false;s.measurementFailed=false;fillRecoveryPayload(d.to<JsonObject>(),s,t,23,false);
 assert(d["problem"]==false);assert(!strcmp(d["last_error"],"Titration: UART unavailable"));
 char payload[700];auto n=serializeJson(d,payload,sizeof(payload));assert(n==measureJson(d));assert(n<640);
 memset(s.lastError,'"',sizeof(s.lastError)-1);s.lastError[sizeof(s.lastError)-1]=0;fillRecoveryPayload(d.to<JsonObject>(),s,t,23,false);assert(measureJson(d)<700);
 s.storageFault=true;fillRecoveryPayload(d.to<JsonObject>(),s,t,23,true);assert(d["problem"]==true);assert(d["unmonitored_driver"]==true);
 s.first.code=MotorFaultCode::UartUnavailable;s.errorSequence=UINT32_MAX;s.lastErrorTimestamp=UINT32_MAX;
 memset(s.lastError,'\x01',sizeof(s.lastError)-1);t.ageMs=UINT32_MAX;
 fillRecoveryPayload(d.to<JsonObject>(),s,t,23,true);assert(measureJson(d)<1450);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(code)
   subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),'-I',str(ROOT/'.pio/libdeps/serial/ArduinoJson/src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
 def test_retained_publish_retry_and_reconnect(self):
  source=(ROOT/'src/ha_discovery.cpp').read_text()
  body=source[source.index('void publishRecoveryMonitoring(bool force)'):]
  code=r'''
#include "monitoring_payload.h"
#include "observation_state.h"
#include <ctime>
#include <cassert>
#include <vector>
#include <string>
#include <cstring>
uint32_t clockMs=100;uint32_t millis(){return clockMs;}bool motorsAreMoving(){return false;}
RecoveryStatus status{};TemperatureSnapshot temperature{};
RecoveryStatus copyRecoveryStatus(){return status;}TemperatureSnapshot copyTemperatureStatus(){return temperature;}
struct Config{float getMeasTempC(){return 23;}int getDriverMode(bool){return 1;}}configStore;
struct Packet{std::string topic,payload;bool retained;};
struct MQTT{bool online=true,ok=true;std::vector<Packet> packets;bool isConnected(){return online;}bool publish(const char* t,const char* p,bool r){packets.push_back({t,p,r});return ok;}}mqttManager;
Observation getAcceptedObservation(){Observation o;o.kh=8;o.completedTimestamp=time(nullptr);return o;}
bool isPHAcquisitionReady(){return true;}const char* getActivePHSensor(){return "ADS1115";}
struct {uint32_t freshnessLimitSeconds(){return 86400;}}scheduler;
char deviceName[]="KHpro",topicRecovery[]="KHpro/health";
'''+body+r'''
int main(){
 temperature.valid=true;temperature.value=24;
 publishRecoveryMonitoring(false);assert(mqttManager.packets.size()==2);assert(mqttManager.packets[0].retained);assert(mqttManager.packets[1].retained);
 mqttManager.online=false;clockMs+=1000;publishRecoveryMonitoring(false);
 mqttManager.online=true;mqttManager.ok=false;clockMs+=1000;publishRecoveryMonitoring(false);auto n=mqttManager.packets.size();
 mqttManager.ok=true;clockMs+=1000;publishRecoveryMonitoring(false);assert(mqttManager.packets.size()==n+2);
 mqttManager.online=false;clockMs+=1000;publishRecoveryMonitoring(false);status.motorFault=true;strcpy(status.lastError,"UART failed");status.errorSequence=1;
 mqttManager.online=true;clockMs+=1000;publishRecoveryMonitoring(false);assert(mqttManager.packets.back().payload=="UART failed");
 status.motorFault=false;clockMs+=1000;publishRecoveryMonitoring(false);JsonDocument doc;deserializeJson(doc,mqttManager.packets[mqttManager.packets.size()-2].payload);assert(doc["problem"]==false);assert(doc["last_error"]=="UART failed");
 memset(status.lastError,'"',sizeof(status.lastError)-1);status.errorSequence=UINT32_MAX;status.lastErrorTimestamp=UINT32_MAX;status.first.code=MotorFaultCode::UartUnavailable;
 n=mqttManager.packets.size();clockMs+=1000;publishRecoveryMonitoring(false);assert(mqttManager.packets.size()==n+2);
 assert(mqttManager.packets[n].payload.size()+strlen(topicRecovery)+7<=2048);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'t.cpp').write_text(code)
   subprocess.run(['c++','-std=c++17','-I',str(ROOT/'src'),'-I',str(ROOT/'.pio/libdeps/serial/ArduinoJson/src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__':unittest.main()
