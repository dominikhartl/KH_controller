# KH Controller Fault Recovery Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. Approved by Dominik on December 11, 2026; executed inline with one independent review.

**Goal:** Recover from transient sensor/driver failures while preserving valid measurements and enough evidence to diagnose persistent failures.

**Architecture:** Keep hardware access in the existing main task. Introduce structured first-fault records, a checked new-operation boundary for pumps, and a cooperative temperature service with cached snapshots. Keep the current scheduler and boolean motor call sites where practical.

**Tech Stack:** ESP32 Arduino, C++, FastAccelStepper, TMCStepper, OneWire/DallasTemperature, LittleFS, existing Python/C++ host and JavaScript UI tests.

**Spec:** [Proposed design](../specs/2026-12-11-fault-recovery-design.md). Approved for implementation, including retained Home Assistant error monitoring. Deployment is separate.

## Global Constraints

- Preserve existing calibration, settings, schedule, history, acid limits, abort behavior and the pre-existing working-tree changes.
- No automatic reboot, new retry after a failed/aborted/hardware-faulted attempt, automatic post-fault cleanup or replay of an uncertain dose; retain existing confirmation runs for finite suspect results.
- Do not add a new RTOS task or update hardware libraries as part of this change.
- Healthy temperature target: 10 seconds; cached validity: 120 seconds; failed discovery: 30 seconds, then 60 seconds after one in-place reinitialization following three failed cycles.
- Driver preflight: three checks at elapsed 0, 1 and 5 seconds; shutdown blocks immediately; all outputs remain disabled until preflight passes.
- Fault retention: eight events, two alternating snapshots, at most 8 KiB each; existing measurement history is never pruned.

## Review Focus

- Fault followed by cleanup and a later successful run: preserve the first fault and invalidate only the failed attempt (Tasks 1–3).
- One driver absent, reboot after prior detection, or genuine legacy hardware: never silently remove expected monitoring (Task 3).
- Abort or network loss during preflight and delayed sensor conversion: bounded work, responsive cancellation, no extra motion (Tasks 3–4).
- Sensor unplug/replug mid-measurement, stale cache, parasite power, or `millis()` rollover: correct source and fixed per-attempt compensation (Task 4).
- Power loss/storage-full during persistence or concurrent diagnostics reads: retain valid evidence and coherent snapshots without delaying motor shutdown (Tasks 2 and 5).

## Task 1: Classify motor failures and prevent misleading cascades

**Files:** create `Firmware/src/fault_state.h`; modify `Firmware/src/motors.h`, `motors.cpp`, `main.cpp`; create `Firmware/test/regression/test_motor_faults.py`.

**Interfaces:** Define `MotorId {Sample, Titration}`, `MotorFaultCode` with the design's distinct causes, and `MotorFaultRecord` containing the design's evidence fields with validity flags. Expose `bool copyFirstMotorFault(MotorFaultRecord& out)` and `void setMotorOperationContext(uint32_t runId, const char* phase)`, copying phase into a bounded buffer. Preserve existing bool move APIs. `hasMotorFault()` reports failure throughout the failed attempt; only successful preflight for a new operation resets current-attempt state, never the saved failed result or history.

- [ ] Snapshot the dirty baseline and rerun relevant existing tests before implementation so failures can be attributed correctly. The earlier review passed temperature, motor-network, rollover and motor-policy tests, not a full fresh release build.
- [ ] Add failing compiled-production-function tests for UART failure, shutdown, rejected move, incomplete step count, elapsed timeout, invalid arguments, unavailable motor and user abort. Assert the exact code, pump and validity flags; abort must not become a hardware fault.
- [ ] Add the incident regression: titration fails, cleanup is skipped, both drivers are disabled, the first fault survives and the attempt remains invalid. Assert no second move is issued and no sample timeout is reported.
- [ ] Run `python3 Firmware/test/regression/test_motor_faults.py`; confirm failures exercise missing behavior rather than harness errors.
- [ ] Capture evidence at the failure source before shared state is overwritten. Update all manual, calibration, replay, fill, diagnostic and KH error callers to format the actual reason. Stop/disable both outputs before reporting or persistence; skip cleanup after fault or abort.
- [ ] Scope crash breadcrumbs to active moves; clear them on handled completion/failure. Test successful move followed by unrelated reset does not leave a motor breadcrumb.
- [ ] Rerun the new tests and existing `test_motor_network.py`, `test_motor_delay.py`, `test_retry_flow.py` and `Firmware/test/sensor_regressions/test_abort.py`; review the task diff and commit only this task's hunks.

## Task 2: Preserve diagnostic evidence across reboot

**Files:** create `Firmware/src/fault_store.h`, `fault_store.cpp`, `Firmware/test/regression/test_fault_store.py`; modify `main.cpp`, `web_server.cpp`, `save_history.py` and `Firmware/test/regression/test_preservation_config.py`.

**Interfaces:** `void initFaultStore()`, `void queueFaultEvent(const FaultEvent&)`, `void serviceFaultStore(bool outputsStopped)`, `FaultHistorySnapshot copyFaultHistory()`. `FaultEvent` carries kind (fault/recovery/cleanup skipped), sequence, timestamps and a `MotorFaultRecord` when applicable. Snapshot holds at most eight events; bound all strings. The hardware-owner task queues events; HTTP consumes a consistent RAM copy.

- [ ] Add failing storage tests: newest valid slot wins, interrupted/corrupt write falls back, missing files initialize empty, eight-event limit, 8 KiB cap, full filesystem, and repeated identical events do not produce writes. Verify persistence never runs with outputs active.
- [ ] Run `python3 Firmware/test/regression/test_fault_store.py` and confirm the intended failures.
- [ ] Implement alternating `/diagnostics/faults-a.bin` and `/diagnostics/faults-b.bin` with sequence/checksum/version validation. Flush only when outputs have stopped; coalesce pending snapshots. Keep RAM evidence when storage fails, and rate-limit the storage warning.
- [ ] Add diagnostic JSON fields for fault history, reset reason and last active-operation breadcrumb. Boot accepts either valid slot without requiring both. Add optional diagnostic-file preservation to the upload backup manifest without weakening required measurement-history checks.
- [ ] Rerun the new storage tests, `python3 Firmware/test/storage_policy/test_backup.py` and `python3 Firmware/test/regression/test_preservation_config.py`; review and commit this task's changes.

## Task 3: Verify recovery before another pump operation

**Files:** modify `Firmware/src/tmc_driver.h`, `tmc_driver.cpp`, `motors.h`, `motors.cpp`, `main.cpp`, `hw_diagnostics.cpp`, `config_store.h`, `config_store.cpp`, `ui_validation.h`, `web_server.cpp`, `Firmware/data/www/app.js`, `index.html`; create `Firmware/test/regression/test_driver_recovery.py`.

**Interfaces:** `DriverHealth inspectDriver(MotorId)` returns expected/detected/communication-valid/shutdown status and raw registers. `bool reconfigureDriver(MotorId)` reuses the allocated object and verifies the settings. Add `enum class DriverMode {AutoDetect, RequiredUART, Legacy}` with per-pump stored configuration; successful auto-detection persists RequiredUART. Add `bool prepareMotorOperation(uint32_t runId, MotorMask required)` with Sample/Titration/Both masks and retire unconditional `clearMotorFault()` at operation entry. Track current-attempt failure separately from the interlock preventing new operations. Assign an attempt ID before preflight; record a failed preflight against it; successful preflight opens a clean active fault slot without changing past records.

- [ ] Add failing tests for independent drivers, CRC/no-response, correct response after two failures, persistent absence, shutdown, configuration readback failure, stopped versus unusable queue, and explicit legacy mode. Assert no step commands or enable-low output during preflight.
- [ ] Test persistence of expected UART across reboot, first-install AutoDetect with no detected driver (block and request explicit selection), and abort during the 0/1/5-second sequence. Test scheduler acceptance once: a failed accepted preflight consumes that scheduled attempt without repeatedly running throughout the due window.
- [ ] Test a failed run followed by successful preflight and a valid new run through the production publishing path: prior failure remains retained, new valid result publishes. Preserve the existing finite-suspect confirmation behavior. Verify the existing operation guard rejects driver-setting changes during preflight/motion, with accepted idle settings applied at the next operation, and diagnostic energization cannot bypass preflight or re-enable a faulted driver.
- [ ] Run `python3 Firmware/test/regression/test_driver_recovery.py` and confirm the intended failures.
- [ ] Implement per-driver discovery/reconfiguration with existing objects. Add the expected-hardware settings and defaults described above; inspect installed TMCStepper register semantics to choose verified readbacks and IFCNT write acknowledgement. Cap total attempts including library retries; preserve an observed shutdown even if a later read clears its flag.
- [ ] Route every output-enable entry through preflight under the existing operation lease, including diagnostic energization. Select required-driver masks as specified in the design; keep non-required outputs disabled. Queue all configuration-triggered UART writes for the owner task and freeze settings per operation. Keep failed attempts immutable, skip same-run cleanup, and require a clean idle queue before lifting the interlock. Subsequent normal KH runs perform the existing full prewash; never resume the failed dose.
- [ ] Rerun new tests plus motor-fault, retry-flow, scheduler-acceptance and operation-control tests; review and commit this task's changes.

## Task 4: Service temperature recovery independently

**Files:** modify `Firmware/src/temperature.h`, `temperature.cpp`, `main.cpp`, `measurement.cpp`, `web_server.cpp`, `ha_discovery.cpp`, `hw_diagnostics.cpp`; extend `Firmware/test/sensor_regressions/test_sensor.py`; create `Firmware/test/sensor_regressions/test_temperature_recovery.py`.

**Interfaces:** `void serviceTemperature(uint32_t nowMs, bool busWorkAllowed)`, `TemperatureSnapshot copyTemperatureStatus()`, `bool acquireTemperature(uint32_t maxAgeMs, uint32_t budgetMs, float& outC)`. Snapshot contains state, valid temperature, source, last-good age, conversion sequence number, power mode and failure/recovery counters. Getters consume snapshots; the owner-task acquisition helper uses max age 10,000 ms for calibration, 120,000 ms for KH startup and budget 3,000 ms, while honoring abort and recovery backoff. Keep `getMeasurementTemperatureC()` as the configured-fallback selector, but freeze its selection for each KH attempt.

- [ ] Add failing fake-clock/fake-bus tests for absence at boot, three bad conversions, 30-second discovery pacing, reinitialize after three failed cycles, 60-second backoff, replug recovery, 85°C/disconnected/non-finite values and 120-second expiry. Verify no repeated allocations and wrap-safe timing.
- [ ] Add tests for parasite-powered versus externally powered operation, no bus work during pump motion, UI/MQTT snapshot reads without hardware I/O, abort during freshness acquisition, recovery mid-KH without changing compensation, and calibration using a fresh reading or explicitly identified fallback. No cross-task OneWire access.
- [ ] Test the 3-second acquisition budget, calibration's 10-second age limit, initial failure counting toward three conversions, resetting the reinitialization budget after recovery, and hardware diagnostics requiring distinct conversion sequence numbers instead of repeated cache reads.
- [ ] Run `python3 Firmware/test/sensor_regressions/test_temperature_recovery.py` and confirm the intended failures.
- [ ] Implement the cooperative state machine using the design's exact timing. Externally powered conversion waits are nonblocking; parasite-powered conversions run only at a safe idle point. Initialize/reinitialize in place. Hook the service into main-loop and eligible measurement waits; avoid recursive service through yield callbacks.
- [ ] Migrate every existing temperature caller, including EZO/analog compensation and calibration, to the freshness/source policy. Keep invalid fallback rejection before motion. Emit transition messages and queue recovery events using Task 2.
- [ ] Run both sensor test scripts and `test_ezo.py`, `test_abort.py`, and `test_millis_wrap.py`; review and commit this task's changes.

## Task 5: Show recovery state and validate the release

**Files:** modify `Firmware/src/web_server.cpp`, `ha_discovery.cpp`, `main.cpp`, `Firmware/data/www/app.js`, `index.html`, `style.css`, `Firmware/README.md`; extend `Firmware/test/ui/test_ui.cjs`, `Firmware/test/activity/test_activity.js`, `Firmware/test/regression/test_web_interfaces.py`, and freshness tests. Add focused snapshot/provenance tests where the existing harness owns that behavior.

**Interfaces:** additive diagnostic fields `temperature_status`, `motor_faults`, `driver_health`; preserve existing fields. UI and HA consume cached state, never initiate recovery by reading status. Store per-attempt temperature source in a versioned/additive record, preserving existing CSV readers and backup tools.

- [ ] Add failing UI/serialization tests: fallback shows `Temperature unavailable — using 23°C configured fallback`; actual temperature remains unavailable; recovery state/age are visible; first fault and skipped cleanup are distinct; successful later run does not erase historical failure; legacy mode is visibly unmonitored.
- [ ] Add tests for coherent AsyncTCP snapshots under updates, missing optional diagnostic files on older firmware, old CSV compatibility, canceled/rejected operations and stale sensor state after reconnect.
- [ ] Run the affected tests to confirm intended failures, implement the additive UI/HA/record changes, then rerun them and the full relevant regression suite. Update firmware/UI versions together only after implementation review.
- [ ] Run `cd Firmware && pio test -e native`, `cd Firmware && pio run -e serial`, `node Firmware/test/ui/test_ui.cjs`, `node Firmware/test/activity/test_activity.js`, the new/affected Python scripts and the standalone C++ policy/operation tests using their documented commands. Success requires exit zero and no new failures relative to the recorded baseline. Run `git diff --check`.
- [ ] Review the final diff against the design; commit only this work's changes. Do not stage the pre-existing unrelated changes wholesale.

## Hardware validation and release gate

- [ ] After code review, prepare a firmware-only deployment and rollback image, with verified backup of calibration, schedule and all histories. Verify both expected-driver settings for this device. Deployment is outside this planning request.
- [ ] On a controlled bench, test missing/reconnected temperature at boot and idle, transient UART loss, persistent missing driver, abort during recovery, and reboot with a pending diagnostic write. Use simulation for electrical-short/overtemperature flags rather than creating damaging physical faults. Do not unplug an energized stepper motor.
- [ ] Verify outputs stay disabled during failure/recovery, no uncertain dose is replayed, no false KH is published, fallback provenance is visible, and the next scheduled measurement performs preflight and a full fresh measurement.
- [ ] Observe at least 24 hours (eight scheduled runs at the current three-hour interval) after an approved deployment. Retain all fault records; acceptance requires no regression, bounded recovery and honest reporting. A quiet day does not establish the root cause of the original intermittent fault.

## Review decisions

Recommended scope is Tasks 1–5, with Tasks 1–2 usable as the first diagnostic release if driver recovery needs more hardware evidence. Automatic reboot, new reruns after failed attempts and post-fault cleanup remain deferred. Existing confirmation of finite suspect results remains. Review the recovery timing, explicit legacy/UART configuration and continued use of configured fallback temperature before implementation.

## Implementation record

Tasks 1–5 implemented on `codex/fault-recovery`; firmware version 0.7.1, UI script version 67. The original task checklist above remains the review brief; detailed execution results and deviations are in `.superpowers/sdd/2026-12-11-fault-recovery/progress.md`.

- Structured first-fault evidence, bounded driver preflight and cooperative temperature recovery are implemented with production-source host harnesses.
- Home Assistant receives retained health/error state, reconnect publication, distinct active faults and historical errors, and unavailable water temperature during fallback.
- Fault snapshots use versioned checksummed binary files with a readable JSON endpoint. A file manifest lets upload backup distinguish absent files from fetch failures.
- Existing busy-operation configuration rejection is preserved; accepted idle driver changes are applied in the hardware owner task at preflight.
- Changes remain uncommitted in the requested branch: the starting checkout already contained overlapping work. The baseline and test/review logs are retained, so unrelated work is not accidentally included in a commit.
- User subsequently authorized deployment with data preservation. Firmware 0.7.1 and the changed web assets are installed; six histories match byte-for-byte, all 49 exposed original configuration entries and the full schedule match. Live diagnostics parse successfully; both drivers and MQTT are connected. HA entity reception, bench fault injection and the 24-hour observation gate remain unperformed.

Final local checks passed: 58 native tests, all 25 Python scripts, all 10 standalone C++ programs (plus DST schedule mode), browser UI and activity suites, ESP32 build, JavaScript syntax, and whitespace check. See the execution record for review fixes and test limits.

Deployment evidence: `experiments/deploy_recovery_20261211/verified.json` and its backup manifest. The live diagnostics framing fix was reproduced RED→GREEN; all 25 Python regression scripts and the ESP32 build passed again before the final deployment.

Panic follow-up release 0.7.2 deployed after reproducing/fixing diagnostics stack-use-after-return and missing HA panic reporting. All 26 Python scripts pass; build succeeds; four live diagnostic exports parse correctly, both drivers/MQTT are connected, and all current histories/configuration/schedule match the immediate pre-patch backup. The panic root cause is not declared solved. See the incident report for limits and evidence.
