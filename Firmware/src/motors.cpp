#include <Arduino.h>
#include <esp_task_wdt.h>
#include <FastAccelStepper.h>
#include "motors.h"
#include "fault_store.h"
#include <time.h>
#include "mqtt_manager.h"
#include "stirrer.h"
#include "tmc_driver.h"
#include "motor_schedule_policy.h"
#include <pins.h>
#include <config.h>

extern void publishMessage(const char* message);

// RTC memory survives a panic reset — used to identify which motor operation crashed
RTC_NOINIT_ATTR char motorCrashHint[48];
RTC_NOINIT_ATTR uint32_t motorCrashMagic;
static const uint32_t CRASH_MAGIC = 0xFEEDC0DE;

static void setCrashHint(const char* hint) {
  strncpy(motorCrashHint, hint, sizeof(motorCrashHint) - 1);
  motorCrashHint[sizeof(motorCrashHint) - 1] = '\0';
  motorCrashMagic = CRASH_MAGIC;
}

const char* getMotorCrashHint() {
  return (motorCrashMagic == CRASH_MAGIC) ? motorCrashHint : nullptr;
}

void clearMotorCrashHint() { motorCrashMagic = 0; }

static FastAccelStepperEngine* pStepperEngine = nullptr;
static FastAccelStepper* sampleStepper = nullptr;
static FastAccelStepper* titrateStepper = nullptr;

static bool motorFault = false;
static uint8_t faultedDrivers=0;
static bool driverChecked[2] = {false, false};
static unsigned long driverCheckedAt[2] = {0, 0};
bool hasMotorFault() { return motorFault; }
static MotorFaultRecord moveContext;
static bool moving = false;
bool motorsAreMoving() { return moving; }
bool motorOutputsDisabled() { return digitalRead(EN_PIN1)==HIGH && digitalRead(EN_PIN2)==HIGH; }
void stopAllMotors() {
  digitalWrite(EN_PIN1,HIGH); digitalWrite(EN_PIN2,HIGH);
  if(sampleStepper && sampleStepper->isRunning()) sampleStepper->forceStopAndNewPosition(sampleStepper->getCurrentPosition());
  if(titrateStepper && titrateStepper->isRunning()) titrateStepper->forceStopAndNewPosition(titrateStepper->getCurrentPosition());
  moving=false;
}
void setMotorOperationContext(uint32_t runId,const char* phase) {
  moveContext={};moveContext.runId=runId;
  snprintf(moveContext.phase,sizeof(moveContext.phase),"%s",phase);
}
static void resetMoveEvidence(){
  uint32_t id=moveContext.runId;char phase[sizeof(moveContext.phase)];memcpy(phase,moveContext.phase,sizeof(phase));
  moveContext={};moveContext.runId=id;memcpy(moveContext.phase,phase,sizeof(phase));
}
static bool failMotor(FastAccelStepper* stepper, MotorFaultCode code) {
  stopAllMotors(); clearMotorCrashHint();
  if(code!=MotorFaultCode::Aborted && code!=MotorFaultCode::Blocked) {
    motorFault=true;
    if(stepper)moveContext.motor=stepper==sampleStepper?MotorId::Sample:MotorId::Titration;
    faultedDrivers|=moveContext.motor==MotorId::Sample?1:2;
    moveContext.code=code; moveContext.uptimeMs=millis();
    time_t ts=time(nullptr); moveContext.timestamp=ts>1600000000?(uint32_t)ts:0;
    recordMotorFault(moveContext);
  }
  return false;
}
const char* motorFailureMessage(const char* phase) {
  static char message[192]; auto s=copyRecoveryStatus();
  snprintf(message,sizeof(message),"%s: %s",phase,
      motorFault?motorFaultName(s.first.code):"cancelled");
  return message;
}

// UART is rate-limited per driver, including across tiny titration moves.
// Missing UART feedback is a monitoring failure, not a claimed physical shutdown.
static bool checkDriver(FastAccelStepper* stepper, bool force = false) {
  if (motorFault) return failMotor(stepper, MotorFaultCode::Blocked);
  if (!isMotorUARTRequired(stepper == sampleStepper)) return true; // Legacy non-UART hardware has no feedback.
  const bool sample = stepper == sampleStepper;
  const int i = sample ? 0 : 1;
  if (!force && driverChecked[i] && millis()-driverCheckedAt[i] < 500) return true;
  uint32_t status = 0;
  const bool valid = readMotorDriverStatus(sample, status);
  driverCheckedAt[i] = millis(); driverChecked[i] = true;
  if (!valid || MotorSchedulePolicy::driverShutdown(status)) {
    moveContext.uartValid=valid; moveContext.driverStatus=status;
    return failMotor(stepper,valid?MotorFaultCode::DriverShutdown:MotorFaultCode::UartUnavailable);
  }
  moveContext.uartValid=true; moveContext.driverStatus=status;
  return true;
}

bool verifyTitrationDriver() {
  moveContext.motor=MotorId::Titration;
  if (!titrateStepper) return failMotor(titrateStepper,MotorFaultCode::Uninitialized);
  return checkDriver(titrateStepper, true);
}

static inline uint32_t rpmToHz(float rpm) {
  return (uint32_t)(rpm * STEPS_PER_REVOLUTION / 60.0f + 0.5f);
}

static MotorYieldCallback yieldCb = nullptr;
static MotorProgressCallback progressCb = nullptr;
static MotorAbortCallback abortCb = nullptr;

bool prepareMotorOperation(uint32_t runId, MotorMask required) {
  stopAllMotors(); refreshMotorDriverModes();
  auto previous=copyRecoveryStatus();
  if(previous.motorFault)faultedDrivers|=previous.first.motor==MotorId::Sample?1:2;
  required=(MotorMask)((unsigned)required|faultedDrivers);
  beginFaultAttempt(runId); setMotorOperationContext(runId,"preflight");
  // Both software queues must be idle before lifting the global interlock.
  for(int i=0;i<2;++i){auto* stepper=i==0?sampleStepper:titrateStepper;
    if(stepper&&stepper->isRunning()){
      uint32_t since=millis();
      while(stepper->isRunning()&&(uint32_t)(millis()-since)<250){esp_task_wdt_reset();if(yieldCb)yieldCb();delay(10);}
      if(stepper->isRunning())return failMotor(stepper,MotorFaultCode::QueueNotIdle);
    }
  }
  moveContext.stepsValid=false; moveContext.uartValid=false; moveContext.elapsedMs=0;
  setRecoveryInProgress(true);
  for(int i=0;i<2;++i) {
    if(!((unsigned)required & (1U<<i)))continue;
    moveContext.motor=i==0?MotorId::Sample:MotorId::Titration;
    FastAccelStepper* stepper=i==0?sampleStepper:titrateStepper;
    if(!stepper){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::Uninitialized);}
    if(stepper->isRunning()){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::QueueNotIdle);}
    if(!isMotorUARTRequired(i==0))continue;
    bool ok=false; uint32_t started=millis(); const uint32_t offsets[]={0,1000,5000};
    for(int attempt=0;attempt<3;++attempt) {
      while((uint32_t)(millis()-started)<offsets[attempt]) {
        if(abortCb && abortCb()){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::Aborted);}
        esp_task_wdt_reset(); if(yieldCb)yieldCb(); delay(10);
      }
      if(abortCb && abortCb()){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::Aborted);}
      uint32_t status=0; bool valid=readMotorDriverStatus(i==0,status);
      moveContext.uartValid=valid;moveContext.driverStatus=status;
      if(valid && MotorSchedulePolicy::driverShutdown(status)) {
        setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::DriverShutdown);
      }
      if(valid){
        if(!reconfigureMotorDriver(i==0)){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::Configuration);}
        ok=true;break;
      }
    }
    if(!ok){setRecoveryInProgress(false);return failMotor(stepper,MotorFaultCode::UartUnavailable);}
  }
  if(abortCb && abortCb()){setRecoveryInProgress(false);return false;}
  motorFault=false;faultedDrivers=0;driverChecked[0]=driverChecked[1]=false;
  motorRecoverySucceeded();return true;
}
bool enableMotorOutput(bool sample) {
  moveContext.motor=sample?MotorId::Sample:MotorId::Titration;
  auto* stepper=sample?sampleStepper:titrateStepper;
  if(abortCb && abortCb())return failMotor(stepper,MotorFaultCode::Aborted);
  if(!stepper)return failMotor(stepper,MotorFaultCode::Uninitialized);
  if(!checkDriver(stepper,true))return false;
  digitalWrite(sample?EN_PIN1:EN_PIN2,LOW);return true;
}

// Blocking delay that yields to WiFi/MQTT/OTA, preventing connection starvation
static void yieldingDelay(unsigned long ms) {
  const unsigned long start = millis();
  while (millis() - start < ms) {
    if (yieldCb) yieldCb();
    delay(10);
  }
}

// Wash progress tracking (shared between removeSample/takeSample when called from washSampleVol)
static int washTotalVol = 0;
static int washBaseVol = 0;  // volume completed before current phase

// Multi-wash context: spans progress across sequential washSampleVol() calls
static int multiWashTotal = 0;   // total number of washes in sequence (0 = disabled)
static int multiWashIndex = 0;   // current wash index (0-based)

void setMotorYieldCallback(MotorYieldCallback cb) {
  yieldCb = cb;
}

void setMotorProgressCallback(MotorProgressCallback cb) {
  progressCb = cb;
}

void setMotorAbortCallback(MotorAbortCallback cb) {
  abortCb = cb;
}

void setMultiWashContext(int numWashes) {
  multiWashTotal = numWashes;
  multiWashIndex = 0;
}

void clearMultiWashContext() {
  multiWashTotal = 0;
  multiWashIndex = 0;
}

// Track last direction for backlash compensation
static bool lastSampleDirection = true;

void initMotors() {
  pStepperEngine = new FastAccelStepperEngine();
  // Pin StepperTask to Core 1 (same core as loopTask) so FAS at MAX priority
  // deterministically preempts the motor wait loop and the yield callback —
  // unpinned default lets FreeRTOS migrate it to Core 0, where AsyncTCP/WiFi
  // can starve it and drain the FAS command queue → silent RMT underrun.
  pStepperEngine->init(1);

  sampleStepper = pStepperEngine->stepperConnectToPin(STEP_PIN1);
  if (!sampleStepper) { motorFault = true; return; }
  sampleStepper->setDirectionPin(DIR_PIN1);
  sampleStepper->setSpeedInHz(rpmToHz(MOTOR_TARGET_RPM));
  sampleStepper->setAcceleration(MOTOR_ACCEL_STEPS_S2);

  titrateStepper = pStepperEngine->stepperConnectToPin(STEP_PIN2);
  if (!titrateStepper) { motorFault = true; return; }
  titrateStepper->setDirectionPin(DIR_PIN2);
  titrateStepper->setSpeedInHz(rpmToHz(TITRATION_RPM));
  titrateStepper->setAcceleration(MOTOR_ACCEL_STEPS_S2);
}

// Wait for stepper to finish, feeding watchdog and servicing callbacks every 50ms.
// Returns false if aborted or timed out.
static bool waitForStepper(FastAccelStepper* stepper, unsigned long timeoutMs,
                            int32_t startPos, bool trackProgress = false) {
  unsigned long startTime = millis();
  int lastPct = -1;
  while (stepper->isRunning()) {
    esp_task_wdt_reset();
    if (yieldCb) yieldCb();

    if (trackProgress && progressCb && washTotalVol > 0) {
      int32_t stepsDone = abs(stepper->getCurrentPosition() - startPos);
      int revsDone = (int)(stepsDone / STEPS_PER_REVOLUTION);
      int done = washBaseVol + revsDone;
      int singlePct = (done * 100) / washTotalVol;
      int pct = (multiWashTotal > 0) ? (multiWashIndex * 100 + singlePct) / multiWashTotal : singlePct;
      if (pct != lastPct) { lastPct = pct; progressCb(pct); }
    }

    moveContext.elapsedMs=millis()-startTime;
    moveContext.emittedSteps=(int32_t)((uint32_t)stepper->getCurrentPosition()-(uint32_t)startPos);
    if (!checkDriver(stepper) || (abortCb && abortCb())) {
      return failMotor(stepper,motorFault?MotorFaultCode::Blocked:MotorFaultCode::Aborted);
    }
    if (millis() - startTime > timeoutMs) {
      moveContext.elapsedMs=millis()-startTime;
      moveContext.emittedSteps=(int32_t)((uint32_t)stepper->getCurrentPosition()-(uint32_t)startPos);
      return failMotor(stepper,MotorFaultCode::Timeout);
    }
    delay(50);
  }
  if(abortCb && abortCb())return failMotor(stepper,MotorFaultCode::Aborted);
  return checkDriver(stepper);
}

// Checks command acceptance and software pulse accounting only: this cannot
// establish rotor motion, pump displacement, or liquid delivery.
static bool executeMove(FastAccelStepper* stepper, int32_t steps,
                        unsigned long timeout, bool progress = false) {
  moveContext.stepsValid=false;moveContext.uartValid=false;moveContext.commandResult=0;
  moveContext.elapsedMs=0;moveContext.deadlineMs=timeout;moveContext.requestedSteps=steps;moveContext.emittedSteps=0;
  if (!stepper) return failMotor(stepper,MotorFaultCode::Uninitialized);
  if(abortCb && abortCb())return failMotor(stepper,MotorFaultCode::Aborted);
  if(!checkDriver(stepper))return false;
  int32_t start=stepper->getCurrentPosition();
  int result=stepper->move(steps);moveContext.commandResult=result;
  if(result!=0)return failMotor(stepper,MotorFaultCode::CommandRejected);
  moveContext.stepsValid=true;moving=true;
  bool ok=waitForStepper(stepper,timeout,start,progress);moving=false;
  if(!ok)return false;
  int32_t emitted=(int32_t)((uint32_t)stepper->getCurrentPosition()-(uint32_t)start);
  moveContext.emittedSteps=emitted;
  if(emitted!=steps)return failMotor(stepper,MotorFaultCode::IncompleteSteps);
  clearMotorCrashHint();return true;
}

static bool runSamplePump(int volume, bool forward, float speedRpm) {
  resetMoveEvidence();
  moveContext.motor=MotorId::Sample;
  if(!sampleStepper)return failMotor(sampleStepper,MotorFaultCode::Uninitialized);
  if (volume < 0 || !isfinite(speedRpm) || speedRpm <= 0 ||
      volume > INT32_MAX / STEPS_PER_REVOLUTION) { return failMotor(sampleStepper,MotorFaultCode::InvalidRequest); }
  { char hint[48]; snprintf(hint, sizeof(hint), "%s %d revs", forward ? "takeSample" : "removeSample", volume); setCrashHint(hint); }
  if(!enableMotorOutput(true))return false;
  mqttManager.setMotorMode(true);
  delay(MOTOR_ENABLE_DELAY_MS);
  bool ok = true;
  if (forward != lastSampleDirection) {
    sampleStepper->setSpeedInHz(rpmToHz(MOTOR_START_RPM));
    sampleStepper->setAcceleration(MOTOR_ACCEL_STEPS_S2);
    ok = executeMove(sampleStepper, forward ? BACKLASH_COMPENSATION_STEPS : -BACKLASH_COMPENSATION_STEPS, SAMPLE_PUMP_TIMEOUT_MS);
  }
  if (ok) {
    lastSampleDirection = forward;
    sampleStepper->setSpeedInHz(rpmToHz(speedRpm));
    sampleStepper->setAcceleration(MOTOR_ACCEL_STEPS_S2);
    unsigned long expectedMs = (unsigned long)((float)volume / speedRpm * 60000.0f);
    unsigned long timeout = max((unsigned long)SAMPLE_PUMP_TIMEOUT_MS, expectedMs * 3UL);
    int32_t steps = volume * STEPS_PER_REVOLUTION;
    ok = executeMove(sampleStepper, forward ? steps : -steps, timeout, true);
  }
  yieldingDelay(MOTOR_HOLD_MS);
  if (!checkDriver(sampleStepper, true)) ok = false;
  digitalWrite(EN_PIN1, HIGH);
  mqttManager.setMotorMode(false);
  return ok && !(abortCb && abortCb());
}

bool removeSample(int volume, float speedRpm) {
  return runSamplePump(volume, false, speedRpm);
}

bool takeSample(int volume, float speedRpm) {
  return runSamplePump(volume, true, speedRpm);
}

bool washSampleVol(int removeRevs, int fillRevs, float speedRpm, int scavengeRevs) {
  washTotalVol = removeRevs + fillRevs;
  washBaseVol = 0;

  if (progressCb) {
    if (multiWashTotal > 0) {
      progressCb((multiWashIndex * 100) / multiWashTotal);
    } else {
      progressCb(0);
    }
  }

  bool ok = removeSample(removeRevs, speedRpm);

  // Scavenge pass: a brief stir flings wall/stirrer droplets down to the pump
  // intake, then a short second removal extracts the pooled residual. Makes
  // the leftover volume — the dominant uncontrolled part of the sample
  // volume — consistent between runs.
  if (ok && scavengeRevs > 0) {
    startStirrer();
    yieldingDelay(1500);
    stopStirrer();
    yieldingDelay(500);
    ok = removeSample(scavengeRevs, speedRpm);
  }

  if (ok) {
    washBaseVol = removeRevs;
    ok = takeSample(fillRevs, speedRpm);
  }

  washTotalVol = 0;

  if (multiWashTotal > 0) {
    if (ok) multiWashIndex++;
    if (progressCb) progressCb((multiWashIndex * 100) / multiWashTotal);
  } else {
    if (progressCb) progressCb(ok ? 100 : 0);
  }
  return ok;
}

bool titrate(int volume, float speedRpm, bool noAccel, uint32_t accelOverride) {
  resetMoveEvidence();
  moveContext.motor=MotorId::Titration;
  { char hint[48]; snprintf(hint, sizeof(hint), "titrate %d units", volume);
    setCrashHint(hint); }
  if(!titrateStepper)return failMotor(titrateStepper,MotorFaultCode::Uninitialized);
  if (volume < 0 || !isfinite(speedRpm) || speedRpm <= 0 ||
      volume > INT32_MAX / MOTOR_STEPS_PER_UNIT) { return failMotor(titrateStepper,MotorFaultCode::InvalidRequest); }
  // Only add enable settle delay if motor wasn't already on
  if (digitalRead(EN_PIN2) != LOW) {
    if(!enableMotorOutput(false))return false;
    delay(MOTOR_ENABLE_DELAY_MS);
  }

  int totalSteps = volume * MOTOR_STEPS_PER_UNIT;
  titrateStepper->setSpeedInHz(rpmToHz(speedRpm));
  // Small volumes and noAccel: instant acceleration (hardware stepping still precise)
  if (accelOverride > 0) {
    titrateStepper->setAcceleration(accelOverride);
  } else if (noAccel || volume <= TITRATE_ACCEL_THRESHOLD) {
    titrateStepper->setAcceleration(100000);
  } else {
    titrateStepper->setAcceleration(MOTOR_ACCEL_STEPS_S2);
  }
  // executeMove yields to MQTT while stepping; defer DNS/TCP reconnects
  // until the move has stopped, including on abort and timeout.
  mqttManager.setMotorMode(true);
  bool ok = executeMove(titrateStepper, -totalSteps, TITRATION_TIMEOUT_MS);
  mqttManager.setMotorMode(false);

  if (!ok) {
    Serial.println(motorFailureMessage("Titration stopped"));
    // Emergency disable — caller normally manages EN_PIN2 but we stop here
    digitalWrite(EN_PIN2, HIGH);
    return false;
  }

  // No hold/disable here — caller manages EN_PIN2 to avoid
  // enable/disable overhead on every small titration step
  return true;
}

// Small reverse move after titration to prevent a drip from the nozzle.
// Must go through FastAccelStepper: the STEP/DIR pins are routed to the
// RMT/MCPWM peripheral via the GPIO matrix, so raw digitalWrite() pulses
// never reach the driver. Caller keeps EN_PIN2 enabled until this returns.
void titrationAntiSuckback(int steps) {
  if(motorFault || (abortCb && abortCb())){stopAllMotors();return;}
  if (!titrateStepper || steps <= 0) return;
  titrateStepper->setSpeedInHz(rpmToHz(MOTOR_START_RPM));
  titrateStepper->setAcceleration(100000);
  mqttManager.setMotorMode(true);
  bool ok = executeMove(titrateStepper, steps, 1000) && checkDriver(titrateStepper, true);
  mqttManager.setMotorMode(false);
  if (!ok) {
    digitalWrite(EN_PIN2, HIGH);
  }
}

// Motor ramp test: run motor at increasing speeds to check for mechanical issues.
// User listens for abnormal sounds and can abort via the UI.
bool motorRampTest(bool isSample, float startRPM, float maxRPM, float stepRPM,
                   int revsPerStep, RampProgressCallback rpmCb, float* stoppedAtRPM,
                   uint32_t accel) {
  uint8_t enPin = isSample ? EN_PIN1 : EN_PIN2;
  FastAccelStepper* stepper = isSample ? sampleStepper : titrateStepper;
  resetMoveEvidence();moveContext.motor=isSample?MotorId::Sample:MotorId::Titration;
  if(!stepper)return failMotor(stepper,MotorFaultCode::Uninitialized);

  if (!stoppedAtRPM || !isfinite(startRPM) || !isfinite(maxRPM) ||
      !isfinite(stepRPM) || startRPM <= 0 || maxRPM < startRPM || stepRPM <= 0 ||
      revsPerStep <= 0 || revsPerStep > INT32_MAX / STEPS_PER_REVOLUTION) {
    return failMotor(stepper,MotorFaultCode::InvalidRequest);
  }
  *stoppedAtRPM = 0;

  mqttManager.setMotorMode(true);
  if(!enableMotorOutput(isSample)){mqttManager.setMotorMode(false);return false;}
  delay(MOTOR_ENABLE_DELAY_MS);

  for (float rpm = startRPM; rpm <= maxRPM; rpm += stepRPM) {
    if (rpmCb) rpmCb(rpm);

    stepper->setSpeedInHz(rpmToHz(rpm));
    stepper->setAcceleration(accel > 0 ? accel : MOTOR_ACCEL_STEPS_S2);
    int totalSteps = revsPerStep * STEPS_PER_REVOLUTION;
    unsigned long timeout = (unsigned long)((float)revsPerStep / rpm * 60000.0f * 3.0f) + 5000UL;
    if (!executeMove(stepper, -totalSteps, timeout)) {
      digitalWrite(enPin, HIGH);
      mqttManager.setMotorMode(false);
      return false;
    }

    *stoppedAtRPM = rpm;
  }

  yieldingDelay(MOTOR_HOLD_MS);
  bool ok = checkDriver(stepper, true) && !(abortCb && abortCb());
  digitalWrite(enPin, HIGH);
  mqttManager.setMotorMode(false);
  return ok;
}
