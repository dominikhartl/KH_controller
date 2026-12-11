#include <Arduino.h>
#include <esp_task_wdt.h>
#include <FastAccelStepper.h>
#include "motors.h"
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
static bool driverChecked[2] = {false, false};
static unsigned long driverCheckedAt[2] = {0, 0};
bool hasMotorFault() { return motorFault; }
void clearMotorFault() {
  motorFault = false;
  driverChecked[0] = driverChecked[1] = false;
}

// UART is rate-limited per driver, including across tiny titration moves.
// Missing UART feedback is a monitoring failure, not a claimed physical shutdown.
static bool checkDriver(FastAccelStepper* stepper, bool force = false) {
  if (motorFault) return false;
  if (!isTMCDetected()) return true; // Legacy non-UART hardware has no feedback.
  const bool sample = stepper == sampleStepper;
  const int i = sample ? 0 : 1;
  if (!force && driverChecked[i] && millis()-driverCheckedAt[i] < 500) return true;
  uint32_t status = 0;
  const bool valid = readMotorDriverStatus(sample, status);
  driverCheckedAt[i] = millis(); driverChecked[i] = true;
  if (!valid || MotorSchedulePolicy::driverShutdown(status)) {
    motorFault = true;
    Serial.printf("Motor fault (%s): %s, DRV_STATUS=0x%08lX\n",
                  sample ? "sample" : "titrate", valid ? "driver shutdown" : "UART status unavailable",
                  (unsigned long)status);
    return false;
  }
  return true;
}

bool verifyTitrationDriver() {
  if (!titrateStepper) { motorFault = true; return false; }
  return checkDriver(titrateStepper, true);
}

static inline uint32_t rpmToHz(float rpm) {
  return (uint32_t)(rpm * STEPS_PER_REVOLUTION / 60.0f + 0.5f);
}

static MotorYieldCallback yieldCb = nullptr;
static MotorProgressCallback progressCb = nullptr;
static MotorAbortCallback abortCb = nullptr;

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

    if (!checkDriver(stepper) || (abortCb && abortCb())) {
      stepper->forceStopAndNewPosition(stepper->getCurrentPosition());
      return false;
    }
    if (millis() - startTime > timeoutMs) {
      motorFault = true;
      stepper->forceStopAndNewPosition(stepper->getCurrentPosition());
      return false;
    }
    delay(50);
  }
  return !(abortCb && abortCb()) && checkDriver(stepper);
}

// Checks command acceptance and software pulse accounting only: this cannot
// establish rotor motion, pump displacement, or liquid delivery.
static bool executeMove(FastAccelStepper* stepper, int32_t steps,
                        unsigned long timeout, bool progress = false) {
  if (!stepper) { motorFault = true; return false; }
  if ((abortCb && abortCb()) || !checkDriver(stepper)) return false;
  int32_t start = stepper->getCurrentPosition();
  int result = stepper->move(steps);
  if (result != 0) { motorFault = true; return false; }
  if (!waitForStepper(stepper, timeout, start, progress)) return false;
  // Unsigned subtraction avoids signed overflow when the position wraps.
  int32_t emitted = (int32_t)((uint32_t)stepper->getCurrentPosition() - (uint32_t)start);
  bool ok = MotorSchedulePolicy::moveCompleted(result, false, false, motorFault, emitted, steps);
  if (!ok) motorFault = true;
  return ok;
}

static bool runSamplePump(int volume, bool forward, float speedRpm) {
  if (!sampleStepper || volume < 0 || !isfinite(speedRpm) || speedRpm <= 0 ||
      volume > INT32_MAX / STEPS_PER_REVOLUTION) { motorFault = true; return false; }
  { char hint[48]; snprintf(hint, sizeof(hint), "%s %d revs", forward ? "takeSample" : "removeSample", volume); setCrashHint(hint); }
  mqttManager.setMotorMode(true);
  digitalWrite(EN_PIN1, LOW);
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
  { char hint[48]; snprintf(hint, sizeof(hint), "titrate %d units", volume);
    setCrashHint(hint); }
  if (!titrateStepper || volume < 0 || !isfinite(speedRpm) || speedRpm <= 0 ||
      volume > INT32_MAX / MOTOR_STEPS_PER_UNIT) { motorFault = true; return false; }
  // Only add enable settle delay if motor wasn't already on
  if (digitalRead(EN_PIN2) != LOW) {
    digitalWrite(EN_PIN2, LOW);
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
    Serial.println("ERROR: Titration stopped (timeout or abort)!");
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

  if (!stepper || !stoppedAtRPM || !isfinite(startRPM) || !isfinite(maxRPM) ||
      !isfinite(stepRPM) || startRPM <= 0 || maxRPM < startRPM || stepRPM <= 0 ||
      revsPerStep <= 0 || revsPerStep > INT32_MAX / STEPS_PER_REVOLUTION) {
    motorFault = true; return false;
  }
  *stoppedAtRPM = 0;

  mqttManager.setMotorMode(true);
  digitalWrite(enPin, LOW);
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
