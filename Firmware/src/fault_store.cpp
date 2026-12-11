#include <atomic>
#include "fault_store.h"
#include <Arduino.h>
#include <LittleFS.h>
#include <time.h>
#include <esp_system.h>
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static FaultState fault;
static RecoveryStatus status;
static FaultJournal journal;
static bool ready=false, dirty=false;
static uint8_t fileMask=0;
void noteTemperatureProvenance(){portENTER_CRITICAL(&mux);fileMask|=4;portEXIT_CRITICAL(&mux);}
uint8_t faultFileMask(){portENTER_CRITICAL(&mux);auto m=fileMask;portEXIT_CRITICAL(&mux);return m;}
static uint32_t persisted=0, lastWriteTry=0;
static int durableSlot=-1;
struct DiskSnapshot { uint32_t magic=0x4b484652, size=sizeof(FaultJournal), checksum=0; FaultJournal data{}; RecoveryStatus state{}; };
static uint32_t diskChecksum(const DiskSnapshot& s){
  uint32_t h=faultChecksum(s.data);const auto* p=reinterpret_cast<const uint8_t*>(&s.state);
  for(size_t i=0;i<sizeof(s.state);++i)h=(h^p[i])*16777619U;return h;
}
static const char* paths[]={"/diagnostics/faults-a.bin","/diagnostics/faults-b.bin"};
static uint32_t epoch(){time_t t=time(nullptr);return t>1600000000?(uint32_t)t:0;}
static void appendLocked(const char* message,const MotorFaultRecord* motor=nullptr){
  if(journal.count && !strcmp(journal.events[journal.count-1].message,message) && !motor)return;
  FaultEvent e{};e.sequence=journal.sequence+1;e.timestamp=epoch();
  snprintf(e.message,sizeof(e.message),"%s",message);
  if(motor)e.motor=*motor;
  journal.append(e);dirty=true;++status.revision;
}
static bool evidenceStorageFault=false;
void markEvidenceStorageFault(){portENTER_CRITICAL(&mux);evidenceStorageFault=true;++status.revision;portEXIT_CRITICAL(&mux);}
RecoveryStatus copyRecoveryStatus(){portENTER_CRITICAL(&mux);auto s=status;s.storageFault=s.storageFault||evidenceStorageFault;portEXIT_CRITICAL(&mux);return s;}
FaultJournal copyFaultHistory(){portENTER_CRITICAL(&mux);auto j=journal;portEXIT_CRITICAL(&mux);return j;}
void recordMotorFault(const MotorFaultRecord& r){
  portENTER_CRITICAL(&mux);
  if(fault.capture(r)){
    status.motorFault=true;status.first=r;
    char text[160];snprintf(text,sizeof(text),"%s: %s (%s)",r.motor==MotorId::Sample?"Sample pump":"Titration pump",motorFaultName(r.code),r.phase);
    snprintf(status.lastError,sizeof(status.lastError),"%s",text);status.lastErrorTimestamp=r.timestamp;++status.errorSequence;
    appendLocked(text,&r);
  }
  portEXIT_CRITICAL(&mux);
}
void recordRecoveryEvent(const char* m){portENTER_CRITICAL(&mux);appendLocked(m);portEXIT_CRITICAL(&mux);}
void recordControllerError(const char* m){
  if(!m || !*m)return;
  portENTER_CRITICAL(&mux);
  if(journal.count && !strcmp(journal.events[journal.count-1].message,m)){
    portEXIT_CRITICAL(&mux);return;
  }
  // Latest controller error and first motor fault have independent lifetimes.
  snprintf(status.lastError,sizeof(status.lastError),"%s",m);status.lastErrorTimestamp=epoch();++status.errorSequence;
  appendLocked(m);portEXIT_CRITICAL(&mux);
}
void setRecoveryInProgress(bool v){portENTER_CRITICAL(&mux);if(status.recovering!=v){status.recovering=v;++status.revision;}portEXIT_CRITICAL(&mux);}
void motorRecoverySucceeded(){portENTER_CRITICAL(&mux);if(status.motorFault)appendLocked("Motor preflight recovered; previous attempt remains invalid");fault.recovered();status.motorFault=false;status.recovering=false;++status.revision;portEXIT_CRITICAL(&mux);}
void beginFaultAttempt(uint32_t id){portENTER_CRITICAL(&mux);fault.beginAttempt(id);portEXIT_CRITICAL(&mux);}
void markMeasurementFailed(){portENTER_CRITICAL(&mux);if(!status.measurementFailed){status.measurementFailed=true;appendLocked("KH measurement failed; control value unchanged");}portEXIT_CRITICAL(&mux);}
void markMeasurementHealthy(){portENTER_CRITICAL(&mux);if(status.measurementFailed){status.measurementFailed=false;appendLocked("Measurement succeeded; active measurement error cleared");}portEXIT_CRITICAL(&mux);}
static bool readSlot(int i,DiskSnapshot& s){
  File f=LittleFS.open(paths[i],"r");if(!f || f.size()!=sizeof(s))return false;
  bool ok=f.read((uint8_t*)&s,sizeof(s))==sizeof(s);f.close();
  return ok && s.magic==0x4b484652 && s.size==sizeof(FaultJournal) && s.data.version==1 && s.data.count<=8 && s.checksum==diskChecksum(s);
}
bool isFaultStoreReady(){return ready;}
void initFaultStore(bool filesystemReady){
  if(!filesystemReady){status.storageFault=true;ready=false;return;}
  DiskSnapshot a,b;bool av=readSlot(0,a),bv=readSlot(1,b);
  fileMask=(LittleFS.exists(paths[0])?1:0)|(LittleFS.exists(paths[1])?2:0)|(LittleFS.exists("/history/attempt_sources.csv")?4:0);
  durableSlot=-1;
  if(av||bv){durableSlot=(!bv||(av&&(int32_t)(a.data.sequence-b.data.sequence)>0))?0:1;const auto& disk=durableSlot==0?a:b;
    portENTER_CRITICAL(&mux);journal=disk.data;persisted=journal.sequence;
    status=disk.state;status.recovering=false;status.storageFault=false;
    fault.active=status.motorFault;fault.first=status.first;
    portEXIT_CRITICAL(&mux);
  }
  status.storageFault=((fileMask&1)&&!av)||((fileMask&2)&&!bv);
  ready=true;
}
static std::atomic<bool> faultFilesLocked{false};
bool tryLockFaultFiles(){bool expected=false;return faultFilesLocked.compare_exchange_strong(expected,true);}
void unlockFaultFiles(){faultFilesLocked.store(false);}
void serviceFaultStore(bool stopped){
  if(!ready||!stopped||!dirty)return;
  if(!tryLockFaultFiles())return;
  struct Unlock{~Unlock(){unlockFaultFiles();}}unlock;
  uint32_t now=millis();if(lastWriteTry && now-lastWriteTry<5000)return;lastWriteTry=now;
  DiskSnapshot s;portENTER_CRITICAL(&mux);s.data=journal;s.state=status;portEXIT_CRITICAL(&mux);s.checksum=diskChecksum(s);
  // Write the alternate slot based on the last durable sequence, not event parity.
  const int nextSlot=durableSlot==0?1:0;
  LittleFS.mkdir("/diagnostics");File f=LittleFS.open(paths[nextSlot],"w");
  if(f){portENTER_CRITICAL(&mux);fileMask|=(1U<<nextSlot);portEXIT_CRITICAL(&mux);}
  bool ok=f && f.write((const uint8_t*)&s,sizeof(s))==sizeof(s);if(f){f.flush();f.close();}
  if(ok){DiskSnapshot check;ok=readSlot(nextSlot,check)&&check.data.sequence==s.data.sequence;}
  portENTER_CRITICAL(&mux);
  status.storageFault=!ok;++status.revision;
  if(ok){persisted=s.data.sequence;dirty=journal.sequence!=persisted;fileMask|=(1U<<nextSlot);durableSlot=nextSlot;}
  portEXIT_CRITICAL(&mux);
  if(!ok)Serial.println("Fault evidence persistence failed; retained in RAM");
}
void addRecoveryJson(JsonObject out){
  portENTER_CRITICAL(&mux);auto s=status;s.storageFault=s.storageFault||evidenceStorageFault;auto j=journal;portEXIT_CRITICAL(&mux);
  out["motor_fault"]=s.motorFault;out["measurement_failed"]=s.measurementFailed;out["recovering"]=s.recovering;out["storage_fault"]=s.storageFault;
  // ArduinoJson treats const char array references as static strings. These
  // snapshots are local: decay to pointers so the document owns copied text.
  out["last_error"]=static_cast<const char*>(s.lastError);out["error_sequence"]=s.errorSequence;out["last_error_timestamp"]=s.lastErrorTimestamp;out["reset_reason"]=(int)esp_reset_reason();
  if(s.first.code!=MotorFaultCode::None){auto first=out["first_motor_fault"].to<JsonObject>();
    first["cause"]=motorFaultName(s.first.code);first["pump"]=s.first.motor==MotorId::Sample?"sample":"titration";
    first["run_id"]=s.first.runId;first["phase"]=static_cast<const char*>(s.first.phase);first["driver_status"]=s.first.driverStatus;first["uart_valid"]=s.first.uartValid;
    first["steps_valid"]=s.first.stepsValid;first["requested_steps"]=s.first.requestedSteps;first["emitted_steps"]=s.first.emittedSteps;
    first["uptime_ms"]=s.first.uptimeMs;first["timestamp"]=s.first.timestamp;first["elapsed_ms"]=s.first.elapsedMs;first["deadline_ms"]=s.first.deadlineMs;first["command_result"]=s.first.commandResult;
  }
  auto events=out["events"].to<JsonArray>();
  for(unsigned i=0;i<j.count;++i){const auto& e=j.events[i];auto v=events.add<JsonObject>();v["sequence"]=e.sequence;v["timestamp"]=e.timestamp;v["message"]=static_cast<const char*>(e.message);
    if(e.motor.code!=MotorFaultCode::None){const auto& r=e.motor;v["cause"]=motorFaultName(r.code);v["pump"]=r.motor==MotorId::Sample?"sample":"titration";v["run_id"]=r.runId;v["phase"]=static_cast<const char*>(r.phase);v["uptime_ms"]=r.uptimeMs;v["elapsed_ms"]=r.elapsedMs;v["deadline_ms"]=r.deadlineMs;v["steps_valid"]=r.stepsValid;v["requested_steps"]=r.requestedSteps;v["emitted_steps"]=r.emittedSteps;v["command_result"]=r.commandResult;v["uart_valid"]=r.uartValid;v["driver_status"]=r.driverStatus;}
  }
}
