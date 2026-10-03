# KHcontroller UI implementation plan — implemented locally

> **For agentic workers:** Use superpowers:executing-plans to implement approved tasks sequentially. Approved by the user and implemented locally. Deployment remains separate; all history must be preserved.

**Goal:** Improve clarity and reliability while preserving the current compact dashboard, every existing History view and layer, and complete Activity messages.

**Architecture:** Retain the ESP32-served HTML/CSS/JavaScript app and Chart.js. Make incremental changes to presentation and additive status fields; do not change measurement calculations, scheduling semantics, calibration factors, historical files, or Home Assistant entities. Activity alone has been separated into a small independently tested module.

**Tech stack:** Vanilla JavaScript, HTML, CSS, Chart.js, ESPAsyncWebServer, ArduinoJson, PlatformIO, Node and host C++ regression tests.

**Spec:** This document incorporates the agreed design: close to the current UI; History retains the same data; Activity groups by measurement with full messages and initially expanded groups. The visualization is a review aid, not the implementation specification or real device data.

## Current baseline and changes from the parallel chat

Reviewed 1 October 2026, checkout HEAD `f737348` plus the existing uncommitted v0.6.1 changes. The parallel chat “Review KH device accuracy” reports firmware and UI v0.6.1 uploaded and verified, preserving history, calibration, schedule and 50 µL / 5 s settings. Its working-tree edits remain in place.

Already changed; do not redo or undo:
- Home Assistant receives actual accepted KH; EMA smoothing and obsolete HA controls/entities were retired. Chart smoothing remains a local display function.
- Gran slope ratio, its chart and baseline tracking were removed from the visible UI. Do not reintroduce them or infer tube health from them.
- Measurement settings now contain acid dose per step and mixing time. The acid limit is calculated, with a 12 dKH measurement range, not an editable field.
- Chart settings are separate. Service settings hold acquisition, sample preparation and hardware controls.
- Fallback temperature is shown only when the sensor is unavailable.
- Titration calibration revolutions are read-only. A replay produces pending units; measured-volume submission commits the pending calibration.
- Maintenance and diagnostics are in a collapsed System accordion; firmware update is firmware-only in the visible UI.
- Device busy/configuration guards exist. Frontend busy handling exists, but is not yet a complete connection/operation state model.

## Global constraints

- Preserve the four tabs, dark styling, compact metric cards and visible overview sparklines.
- Preserve KH / pH / Gran / Live; 1d / 3d / 7d / 10d; Points / Smooth / Trend / Score / Forecast; KH trend; Gran confidence and last titration scatter/fit/window/equivalence point.
- Do not change History calculations or delete, relabel as invalid, or filter away recorded observations as a design shortcut.
- Score/confidence remain available locally; explain that they are heuristic quality scores, not accuracy probabilities.
- Keep all Activity messages, values, units, original wording and timestamps. No summary may replace the underlying entries.
- No new frameworks, remote runtime dependencies, device commands during UI tests, or upload as part of plan review.
- Preserve the parallel chat's work. Recheck its changes and repository status before each shared-file edit.

## Review focus

1. Disconnect during an active operation: stale readings must be marked, and the UI must not claim a local click stopped hardware.
2. Completed but rejected/raw measurement: distinguish the last accepted control KH from the latest attempt without assuming a warning implies an invalid measurement.
3. Reconnect midway through a run: metadata must keep the retained messages in the correct group without inventing missing history.
4. Pending calibration while configuration/state broadcasts arrive: edits and pending units must not be lost or silently applied.
5. Mobile/keyboard use with long messages and large text: controls remain reachable, messages wrap, and no diagnostic field disappears.

## Implemented now: Activity grouped by measurement

Files: `Firmware/data/www/activity-log.js`, `app.js`, `index.html`, `style.css`; `Firmware/src/activity_context.h`, `web_server.h`, `web_server.cpp`, and measurement wrappers in `main.cpp`.

- Explicit event-log measurement identity spans the entire KH wrapper, including final validation. Each precision-test measurement gets its own group. The identity is for Activity only; it does not alter measurement run IDs or calculations.
- System/configuration and legacy untagged events remain separately labeled. Grouping does not parse message wording.
- Newest groups and newest entries appear first, matching current log ordering. Groups start expanded and preserve the user's collapse choice during updates.
- Every retained message is rendered with textContent, full date/time and wrapping. No truncation or summarizing in the renderer.
- Device replay retains full strings instead of 95-byte snippets. Replay JSON is sized to its actual length, and diagnostics export streams long event objects across chunks.
- Live messages carry device timestamps and measurement metadata; replay and diagnostics export carry the same metadata.
- Retention remains 40 messages in RAM, lost at reboot. The UI discloses this; grouping is not a persistent archive and older groups may be partial.
- New module is included before app.js and permitted by the asset-upload allowlist. Cache versions incremented.

Tests: Activity model and renderer tests; C++ scope/early-return tests; extracted production serialization tests with long Unicode/escaped messages, a >4 KB replay, empty snapshots, nonmeasurement events and 64-byte diagnostic chunks; firmware build and existing native suite.

## Task 1 — Connection and command state (highest priority)

**Files:** `app.js`, `index.html`, `style.css`; command acknowledgement payload in `web_server.cpp` if needed.

**Current findings:** Motor ramp controls still have a generic start handler plus an Abort handler. Busy broadcasts can disable the motor Abort button because its data-cmd remains ds/dt. All error messages currently reset measurement UI, including nonfatal warnings. Disconnection is mainly an icon change; send failures go to Activity.

**Design:** One handler owns each command. Track connection readiness, device busy state and acknowledged active operation separately. Apply connection, busy and EZO calibration-order constraints together rather than allowing one updater to overwrite another. A stop request displays “Stopping…” until device state confirms the stop. A persistent compact reconnect banner labels readings stale; keep Activity and History readable.

**Interfaces:** `sendCommand(cmd)` returns whether the request was sent; a subsequent device acknowledgement/state confirms operation start or completion. A failed send must not start local progress. `applyControlState({connected,busy,operation,ezoCalPoints})` is the sole button enablement authority.

- [ ] Write command-capture tests: a second motor-test click emits only abort, warning leaves active progress intact, offline click sends zero commands, busy state keeps the actual Abort control available, EZO prerequisites remain enforced when idle.
- [ ] Consolidate handlers and apply the combined state rules; retain existing backend operation guards.
- [ ] Add acknowledgements or reuse explicit operation state without inferring success from button clicks or generic text.
- [ ] Run the tests with disconnect/reconnect and repeat clicks; review the compact banner at 320/390/760 px.

## Task 2 — Overview clarity and freshness

**Files:** `app.js`, `index.html`, `style.css`, additive status fields in `web_server.cpp`.

**Current findings:** Both measure actions are named Measure. The hero pH and chamber pH have different meanings. Spark data is populated on connect rather than every relevant update; relative pH age is not refreshed by a timer. HCl uses a hard-coded 5 L bar and shows zero as unavailable.

**Design:** Preserve card placement. Rename actions Measure KH / Measure pH / Prime tube. Label pH “Sample pH” and “Chamber pH”; keep numerical readings. Add exact/relative timestamps and explicit unknown/stale states. Refresh sparklines from a dedicated seven-day dataset independent of the selected History range. Show 0 mL correctly. Do not silently assume tank capacity: retain the quantity and either label the 5 L reference or remove the unlabeled percentage bar pending a capacity setting decision.

**Interfaces:** Measurement timestamps come from their actual measurement source, not reception time. An additive latest-attempt status may include run ID, timestamp, value, raw/accepted/flagged/failed state and reason; the displayed accepted KH stays distinct. Existing diagnostics expose some attempt information, but the compact WebSocket state does not yet expose a complete disposition contract.

- [ ] Test a new KH update with History on 1d: the seven-day spark updates without adopting the 1d subset.
- [ ] Test zero acid, unavailable timestamps, elapsed relative time, and a flagged latest attempt with an older accepted result.
- [ ] Add minimal labels/status metadata and refresh logic. Use result disposition from firmware; do not resurrect Gran slope-ratio warnings from the old mockup.
- [ ] Compare before/after measurement values and histories to prove the change is presentational.

## Task 3 — Reliable saves and range validation

**Files:** `app.js`, `index.html`, `web_server.cpp`; CSS for persistent field feedback.

**Current findings:** Inputs send on change without checking their full browser validity. HCl's inline editor has no cfg-hcl_volume target for configResult feedback. Error text disappears after 1.5 seconds. Reboot-required messages are largely in Activity.

**Design:** Show Saving / Saved / Not saved at the edited field. Invalid values keep a specific explanation. Offline edits are visibly unsent. Add an explicit HCl volume editor with Save/Cancel and a confirmation target keyed by configuration name. Keep current autosave for low-risk independent fields; measured calibration volumes use explicit submission. Show “Saved — restart required” for name/network/sensor changes and explain the new hostname before restart.

**Interfaces:** A feedback-target map handles both cfg-* fields and custom editors; acknowledgements need an applied value and optional reason/reboot flag. Correlate pending edits so a late response does not acknowledge a newer edit.

- [ ] Test blank/NaN/out-of-range/step mismatch and exact boundary values against server limits.
- [ ] Test rejection, delayed acknowledgement, connection loss and a second edit before the first reply.
- [ ] Implement validation, visible save states and accurate applied-value reconciliation.
- [ ] Verify schedule mode/time/add/remove edits also show save outcomes; do not silently create midnight slots or clear a time to 00:00.

## Task 4 — Calibration within the existing accordion

**Files:** `index.html`, `app.js`, `style.css`; reuse existing pending calibration storage and acknowledgements.

**Design:** Keep the current pH buttons and pump sections. Add brief preparation guidance and show “Dispense → measure collected volume → save”. No large wizard or navigation redesign. Read-only active titration revolutions remain read-only. Show pending replay revolutions separately from active calibration and label the Save measured volume action. Preserve current calibration on cancel or failed save. Clearly warn that EZO midpoint calibration clears previous points.

- [ ] Test successful replay creates a pending state without changing active calibration.
- [ ] Test failed/aborted replay, reconnect while pending, measured-volume rejection and successful commit.
- [ ] Add explicit volume submission and inline steps; use the existing backend transaction rather than adding a competing calibration path.
- [ ] Verify sample pump and titration pump copy match their actual firmware procedures and units.

## Task 5 — History parity, accessibility and data freshness

**Files:** `app.js`, `index.html`, `style.css`; tests with fixed history payloads.

**Design:** Keep every current view, dataset, range, layer default and local layer preference. Do not replace charts with simplified averages, remove Score/Forecast or revive raw-experiment overlays intentionally removed by the parallel chat. Improve legend clarity, keyboard operation, loading/empty/disconnected states and labels only. A nonfatal warning must not erase a live curve or reset its state.

- [ ] Create fixtures covering KH, pH, Gran history, last Gran fit/window/equivalence and Live data; assert plotted values survive unchanged before/after the presentation work.
- [ ] Exercise all four ranges and all five layer toggles, including reconnect on a non-seven-day range and no data.
- [ ] Test a late history response after rapid range changes; associate responses with requests so the selected range cannot show an older request's data.
- [ ] Add accessible chart summaries without replacing or suppressing plotted data; keep heuristic score wording explicit.

## Task 6 — System and Activity polish

**System parity requirement (confirmed after draft review):** Keep the current section order: Probe Health, Maintenance & diagnostics, System Info, Export, Activity, Power. Preserve status, acid/alk slopes, calibration age, asymmetry, analog noise/current/calibration mV, EZO calibration points, and both asymmetry/noise charts with existing sensor visibility rules. Maintenance remains collapsed and retains Gran burst, cleaning, precision and both motor ramp tests, progress/Abort states, precision history chart/table (date, count, mean, SD, range, duration), full hardware diagnostic results and JSON report. Keep RSSI, uptime, measurement temperature, probe/network status, conditional crash details, history CSV/diagnostics JSON exports, and Restart Device. No field or action is removed to make the layout compact.

The corrected review visualization includes these sections and illustrative result states. Its EZO and crash disclosures are preview aids for conditional states, not additional production UI requirements. Preview buttons never send device commands.

**Files:** `index.html`, `style.css`, `activity-log.js`; optional additive structured severity in `web_server.cpp`.

**Design:** Preserve probe metrics and remaining charts. Keep maintenance tools collapsed. Show duration, fluid movement and saved-setting effects before consequential tests. Keep full precision statistics, including drift-corrected output where available. Activity retains the implemented full grouped feed; optional filters and Copy log are additional conveniences, not defaults that hide entries.

**Important boundary:** Do not rename emitted message prefixes in this UI pass. Precision/ramp handlers still consume them. Structured severity/event types can be introduced additively, with original text preserved, rather than inferred solely from “error” transport type.

- [ ] Test long/multiline/Unicode messages, warnings followed by recovery, aborted/flagged runs and mixed system events.
- [ ] Verify copying/exporting includes all retained entries and metadata irrespective of collapsed groups or filters.
- [ ] Add optional All / Warnings / Errors only after severity semantics are reviewed. Do not classify all error-channel messages as failed operations.
- [ ] Keep persistent or increased log retention as a separate firmware/storage decision. Default recommendation: keep current bounded RAM retention for this UI pass and disclose it.

## Task 7 — Responsive and keyboard verification

**Files:** `style.css`, semantic attributes and element types in `index.html`, focus handling in `app.js`.

- [ ] Check 320, 390, 560, 760 and 1280 px, 200% text zoom, long device names and long date strings.
- [ ] Keep the compact overview structure; wrap or stack only when necessary. Raise low-contrast helper text without increasing dashboard density indiscriminately.
- [ ] Replace nested interactive HCl card/button semantics. Add keyboard access to the live banner, named status indicators, selected-tab states, focus visibility and status announcements.
- [ ] Verify arrows/Home/End for tabs where tab semantics are used, and Enter/Space for actions; retain full chart and log information.

## Task 8 — Integration, regression gate and deployment proposal

**Files:** UI assets, `web_server.cpp` asset allowlist, relevant tests and release notes.

- [ ] Re-read parallel-chat changes and inspect git status before integration. Do not commit unrelated work as part of this change.
- [ ] Run Node Activity tests, transport and C++ context tests, relevant existing Python/C++ regressions, `pio test -d Firmware -e native`, firmware build, JS syntax and `git diff --check`.
- [ ] Resolve or explicitly classify the existing `test_publish_reference.py` failure: it still asserts the Gran slope baseline which the parallel chat intentionally removed. It is not a reason to restore retired functionality.
- [ ] Check retained message lengths/counts, log-ring overwrite/reconnect, diagnostics JSON, peak/free heap, multiple connected clients and no command sent during read-only navigation.
- [ ] User reviews the final UI and deployment proposal. No upload is included in this plan-review turn.
- [ ] When upload is authorized, back up history/config/calibration and use non-destructive asset updates. Firmware with the new activity-log.js allowlist must precede the new index/module assets. Upload the module before the index that references it; cache-bust all affected assets. Verify history, settings and calibration are unchanged. Never upload a filesystem image as a shortcut.

## Implementation and verification — 1 October 2026

The approved local implementation is complete on `codex/ui-usability`. Existing parallel-chat changes remain in the working tree; nothing was uploaded, merged or pushed. The task checklists above retain the original review specification; this section records the delivered scope and verification boundary.

- Activity groups retain complete messages and timestamps; System fields, tools, results, exports and Power remain present in their original order.
- One command handler and centralized control enablement preserve motor Abort, EZO prerequisites and offline restrictions. Device state confirms start/stop; warnings no longer end live UI.
- Overview labels distinguish sample/chamber pH and accepted KH/latest attempt. Zero acid displays correctly. Acquisition timestamps survive final publication. Seven-day sparklines refresh independently of History range.
- Config and History responses have request IDs. Invalid inputs are rejected, delayed replies cannot replace newer edits, and save feedback persists. HCl editing has Save/Cancel/Close semantics; closing after sending does not claim to roll back a device write.
- Calibration volumes require explicit Save; active/pending titration units remain separate. Changed sample revolutions require another sample calibration before saving a collected volume.
- Empty schedule rows remain drafts. Never and Interval can be saved despite an incomplete inactive Custom draft.
- Keyboard tabs, semantic controls, status announcements, chart descriptions, text contrast and responsive wrapping improved without deleting data or chart layers.

Verified on the final implementation:
- Actual application and Chart.js in a headless browser with simulated device transport: command ownership, warnings, disconnect/reconnect, zero acid, flagged/accepted distinction, delayed histories/saves, calibration drafts, schedule modes, HCl lost acknowledgement, EZO gates, keyboard tabs, all History views/layers, Gran geometry, populated System/precision/diagnostic displays.
- Layout at 320/390/560/760/1280 px, enlarged text, long names/messages; System screenshot inspected.
- PlatformIO native suite: 58/58 passed.
- All Python regression scripts passed, including Activity transport and the new production-cache timestamp test. Retired-baseline regression updated to the current policy; mutation checks still prove accepted/rejected control guards.
- Standalone C++ tests: Activity scope, UI validation, operation ownership/current command, queue initialization, motor/schedule policy including DST, storage policy and acid limit passed.
- Firmware build passed; RAM 18.8%, flash 78.6%. JavaScript syntax and whitespace checks passed.
- One separate read-only code review completed. Schedule/calibration findings, acquisition-time and lost-ack recovery issues were addressed with regressions; stress fixtures expanded. No unresolved critical/important findings from that review.

Physical abort latency, calibration accuracy, ESP32 peak heap and concurrent-client load remain device-side acceptance checks. Optional severity filters and longer/persistent Activity retention remain separate decisions. The firmware's existing bounded RAM log is not a persistent history archive.

## History-preserving upload requirements

The user explicitly requires preserving **all history** when uploading.

1. Back up every existing history file, plus configuration and calibration, before upload. Record file sizes and hashes where endpoints permit it; include attempts, Gran, precision and other history, not only the CSV export's KH series. Capture the retained RAM Activity log in diagnostics before a reboot.
2. Upload firmware only, then individual UI files to `/www` using the existing asset endpoint. Upload `activity-log.js` before the new index that references it. Cache versions are bumped.
3. **Never use `uploadfs`, format LittleFS, replace a filesystem image, reset settings, or remove/prune history as part of this deployment.**
4. After restart, verify every backed-up history remains available and unchanged (allowing legitimate new measurement appends), and configuration/calibration/schedule remain intact. Verify new UI and protocol behavior before declaring deployment complete.

No upload was performed during this implementation.


## Deployment verification — 2026-10-01

Installed corrected firmware over USB into the active application partition only (0x190000); esptool verified its hash. Uploaded all four UI assets through authenticated HTTP and verified their bytes. All six retained history files are byte-identical to the immediate pre-upload backup; full configuration, probe calibration and schedule match. Basic and Digest authentication now pass on the firmware endpoint (an empty upload correctly returns 400, not 401). Evidence: `experiments/deploy_usb_20261001_213919/verified.json`. Credentials remain in the ignored local header.
