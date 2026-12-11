# Repository review fixes Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Resolve all actionable repository-review defects and implement the UI, HA and maintenance improvements without deploying to hardware.
**Architecture:** Keep the existing modules, move web mutations into the owner task, persist coherent observations, and use bounded failure-aware storage. Preserve existing MQTT entity IDs and scientific endpoint/retry policies while exposing their provenance.
**Tech Stack:** ESP32 Arduino/PlatformIO, C++, LittleFS/NVS, MQTT, vanilla JS/Chart.js.
**Spec:** docs/reviews/2026-12-11/repository-review.md

## Global Constraints
- No live deployment or destructive hardware fault injection.
- Preserve existing histories, calibrations and MQTT IDs.
- Keep current visual style and four-page layout.
- Keep both retry observations; do not silently average or change prediction selection.
- Build/test with installed dependency versions pinned in configuration.

## Review Focus
- Cancellation between acquisition and calibration commit: previous calibration survives (task 1).
- Reboot/retry: accepted observation retains acquisition time; latest attempt remains distinct (task 2).
- Async web commands during MQTT work: only owner task mutates/publicizes state (task 2).
- Full disk/NVS failure: no false save success, previous evidence preserved (task 3).
- Reconnect/clock unavailable: stale data never becomes fresh; intervals remain correct (tasks 2/4).

### Task 1: Acquisition and calibration
**Files:** measurement.cpp/.h, config_store.cpp/.h, web_server.cpp, main.cpp; new test/review/test_acquisition.py.
**Interfaces:** isPHAcquisitionReady(), sufficientReadings(valid,requested); ConfigStore calibration snapshot helpers.
- [x] Add failing executable tests for wrong ADS gain, too few valid readings, missing explicit sensor, cancellation before commit.
- [x] Reject ADC readback mismatches; require 75% successful reads; guard every acquisition and calibration commit against abort.
- [x] Persist analog point voltage and temperature as one coherent record; retain legacy calibration on migration and enforce consistent temperature when updating one point.
- [x] Run acquisition, sensor, storage and native suites; commit.

### Task 2: Owner task and observation identity
**Files:** main.cpp, web_server.cpp/.h, config_store.cpp/.h, ha_discovery.cpp, measurement.h; new observation_state.h and tests.
**Interfaces:** KHResult sampleTimestamp/completedTimestamp; AcceptedObservation snapshot; servicePendingWebMessages().
- [x] Add failing tests for manual pH topic isolation, retry timestamps, latest versus accepted record, owner-task request queue, HA acid cache updates.
- [x] Queue bounded web messages to loopTask, keep abort immediate, defer errors/publications; apply mutation replies only after owner-task completion.
- [x] Store accepted values/timestamps atomically; preserve separate latest attempt; tag visible curves with their actual run, and expose chosen run.
- [x] Mark final quality rejection failed; publish HA freshness and acquisition faults without changing existing IDs.
- [x] Run integration, recovery, activity, native suites; commit.

### Task 3: Persistence, backup and write protection
**Files:** config_store.cpp/.h, fault_store.cpp/.h, web_server.cpp, main.cpp, save_history.py; new persistence and backup tests.
**Interfaces:** checked config transaction status; appendEvidenceLine(path,line); full retained-file manifest and backup lease.
- [x] Add failing storage failure/partial write and optional backup absence tests.
- [x] Check all relevant NVS writes and return effective values; reject unsupported molarity; atomically save schedule/calibration state.
- [x] Bound retained evidence by capacity, reserve headroom, preserve existing evidence when full and expose persistence fault; avoid unchecked CSV writes.
- [x] Extend authoritative manifest and coherent backup lease; enforce same-origin browser writes without repeated confirmation; make asset consistency explicit.
- [x] Run backup/storage/web suites and firmware build; commit.

### Task 4: Scheduler, trends and UI
**Files:** scheduler.cpp/.h, web_server.cpp, ha_discovery.cpp, data/www/*; tests for fake-clock scheduling, trend clearing and JS state.
**Interfaces:** scheduler freshness threshold; explicit null invalid trend; chamber pH timestamp; overview health fields.
- [x] Add failing startup/NTP tests and trend invalidation tests.
- [x] Distinguish boot from actual measurement start, honor interval fallback, allow bounded overdue dispatch, invalidate trends and retain newest points.
- [x] Implement Overview faults/age, two-decimal KH, accepted/latest distinctions, chamber age, calibration instructions, proxy-safe URL, larger help text, optional forecast/smoothing.
- [x] Run host/UI regression checks and browser tests where execution is permitted; commit.

### Task 5: Reproducibility and release review
**Files:** platformio.ini, README.md, Firmware/README.md, test runner, wifi_manager.cpp, config/UI WiFi mode.
- [x] Pin dependencies, add one test runner, document endpoint/calibration/retry policy and selectable WiFi legacy compatibility (preserve current default).
- [x] Run all host checks and ESP32 build; inspect each review finding against final diff.
- [x] Obtain independent whole-branch review and fix important findings with regression tests.
- [x] Save implementation status and unresolved physical/browser validation limits; leave branch unmerged and undeployed.

Execution details, corrections to the original review and validation limitations are recorded in `docs/reviews/2026-12-11/implementation-status.md`.
