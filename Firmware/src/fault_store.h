#pragma once
#include "fault_state.h"
#include <ArduinoJson.h>
struct RecoveryStatus {
  bool motorFault=false, measurementFailed=false, recovering=false, storageFault=false;
  uint32_t revision=0, errorSequence=0, lastErrorTimestamp=0;
  char lastError[160]={};
  MotorFaultRecord first{};
};
void initFaultStore(bool filesystemReady=true);
bool isFaultStoreReady();
uint8_t faultFileMask();
void noteTemperatureProvenance();
void recordMotorFault(const MotorFaultRecord& record);
void recordRecoveryEvent(const char* message);
void recordControllerError(const char* message);
void setRecoveryInProgress(bool value);
void motorRecoverySucceeded();
void beginFaultAttempt(uint32_t runId);
void markMeasurementHealthy();
void markMeasurementFailed();
RecoveryStatus copyRecoveryStatus();
FaultJournal copyFaultHistory();
void serviceFaultStore(bool outputsStopped);
void addRecoveryJson(JsonObject out);

// Sticky until reboot: a retained record could not be saved. Independent of journal health.
void markEvidenceStorageFault();

bool tryLockFaultFiles();
void unlockFaultFiles();
