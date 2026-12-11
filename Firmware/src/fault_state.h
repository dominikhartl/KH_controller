#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

enum class MotorId : uint8_t { Sample, Titration };
enum class MotorFaultCode : uint8_t { None, Timeout, UartUnavailable, DriverShutdown,
  CommandRejected, IncompleteSteps, InvalidRequest, Uninitialized, Aborted, Blocked, Configuration, QueueNotIdle };
inline const char* motorFaultName(MotorFaultCode c) {
  static const char* names[]={"none","timeout","UART unavailable","driver shutdown",
    "command rejected","incomplete step count","invalid request","motor uninitialized",
    "cancelled","blocked by earlier fault","configuration verification failed","stepper queue not idle"};
  unsigned i=(unsigned)c; return i<sizeof(names)/sizeof(*names)?names[i]:"unknown";
}
struct MotorFaultRecord {
  MotorFaultCode code=MotorFaultCode::None;
  MotorId motor=MotorId::Sample;
  bool stepsValid=false, uartValid=false;
  uint32_t runId=0, uptimeMs=0, timestamp=0, elapsedMs=0, deadlineMs=0, driverStatus=0;
  int32_t requestedSteps=0, emittedSteps=0, commandResult=0;
  char phase[32]={};
};
struct FaultState {
  bool active=false;
  MotorFaultRecord first{};
  bool capture(const MotorFaultRecord& f) {
    if(active || f.code==MotorFaultCode::None || f.code==MotorFaultCode::Aborted || f.code==MotorFaultCode::Blocked) return false;
    first=f; active=true; return true;
  }
  void recovered(){active=false;}
  void beginAttempt(uint32_t run){active=false;first={};first.runId=run;}
};
struct FaultEvent {
  uint32_t sequence=0, timestamp=0;
  MotorFaultRecord motor{};
  char message[160]={};
};
struct FaultJournal {
  uint32_t version=1, sequence=0, count=0;
  FaultEvent events[8]{};
  void append(const FaultEvent& e) {
    if(count==8){for(unsigned i=1;i<8;i++)events[i-1]=events[i]; --count;}
    events[count++]=e; ++sequence;
  }
};
inline uint32_t faultChecksum(const FaultJournal& j) {
  const uint8_t* p=reinterpret_cast<const uint8_t*>(&j); uint32_t h=2166136261U;
  for(size_t i=0;i<sizeof(j);++i)h=(h^p[i])*16777619U;
  return h;
}
