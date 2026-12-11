# KHcontroller review and proposed change plan

Reviewed 11 December 2026, commit `dca70a0`, firmware 0.7.2.

This is a review and implementation proposal. No production source, device settings, firmware, Home Assistant configuration, or measurement history was changed. Existing untracked experiments and previous reviews were left intact.

## Scope and evidence

Reviewed the first-party measurement, Gran analysis, calibration, motor and driver control, recovery, scheduling, persistence, WiFi/MQTT, discovery, web API, UI, and deployment paths, together with existing tests. The findings below distinguish reproducible defects, code-path findings, and design risks. This is not a physical validation of the PCB, delivered liquid volume, probe, or aquarium chemistry, or a full audit of vendored libraries.

Verification performed:

- ESP32 serial-environment build passed. Flash: 1,271,653 / 1,572,864 bytes (80.8%); reported static RAM: 93,888 bytes. This does not establish runtime heap/stack headroom.
- PlatformIO native suite: 58/58 passed.
- All 26 Python regression scripts passed.
- All 10 standalone C++ test executables passed.
- JavaScript syntax check and Activity model/renderer tests passed.
- Two additional host harnesses executed extracted production functions and reproduced the ADC configuration and timestamp problems below.
- Browser regression execution was attempted using the installed modern Node, Playwright and Chromium. macOS sandbox permissions prevented Chromium from starting. UI findings are based on HTML/CSS/JavaScript and existing test coverage, not a fresh visual/browser pass.
- No live pump operation, firmware upload, broker interruption, or Home Assistant change was performed.

## Findings, in priority order

### 1. High: manual chamber pH overwrites Home Assistant Sample pH

**Evidence:** `Firmware/src/main.cpp:792` and `:808`, `Firmware/src/ha_discovery.cpp` Sample pH discovery.

Both EZO and analog branches of command `p` publish to `MQstartpH`. That is the retained topic used by HA's Sample pH entity. The web UI correctly distinguishes chamber pH from sample pH, but MQTT does not. Measuring a buffer or residual chamber water can therefore replace the aquarium sample reading in HA, until another publication restores it. This directly affects the earlier requirement to keep manual pH measurements separate.

**Change:** remove manual-pH publications from the sample topic. Keep chamber readings in the local UI; only add a separate HA chamber entity if wanted. Define sample pH consistently across UI, MQTT, NVS and history.

**Acceptance:** manual pH in a pH 4 buffer changes chamber pH only; the HA Sample pH topic and sample history remain unchanged, including after reconnect.

### 2. High: ADC configuration mismatch is observed but accepted

**Evidence:** `Firmware/src/measurement.cpp:393`, `readADS1115Once()`.

Readback is passed to the diagnostic counter, then the code checks only the conversion-ready bit. It still converts raw data using the expected gain when the readback has a different PGA, channel or operating configuration.

**Reproduced:** extracted production function, requested `0xC320`, returned readback `0xC520` (different PGA), raw value 8192. The function returned a finite **1024.0 mV** using the expected scaling instead of rejecting the configuration mismatch.

**Change:** compare relevant configuration bits, reject mismatches, and perform bounded reconfiguration/retry. Keep evidence of the mismatch. Never feed an unverified conversion to pH calculation.

**Acceptance:** wrong gain/channel/configuration produces an invalid reading and cannot publish KH; a subsequent verified conversion can recover.

### 3. High: explicitly selected external pH sensors can fall back to the internal ADC

**Evidence:** `Firmware/src/measurement.cpp:475–555`, `getActivePHSensor()`, `isCalibrationValid()`, default analog calibration in `config_store.cpp`.

When ADS1115 initialization fails, the code uses internal ADC readings even in explicitly selected ADS1115 mode. Failed explicit EZO initialization also leaves the analog path active. In an external-sensor installation GPIO34 may be unconnected or used for ADS RDY rather than analog probe voltage. Analog calibration validity does not establish that this alternative input is physically wired to the probe.

**Change:** make explicit sensor selection fail closed. Auto mode should select only a supported, validated acquisition path with matching calibration provenance. Expose configured sensor, active sensor and acquisition fault separately.

**Acceptance:** disconnect the configured external sensor at startup; measurement must stop before dispensing acid and must not silently use GPIO34.

### 4. High stability risk: MQTT and shared UI state still have multiple task owners

**Evidence:** `Firmware/src/web_server.cpp:760` calls `publishAllConfigStates()` directly from the AsyncTCP WebSocket callback. `executeCommand()` can call `publishError()` from that callback while busy; `publishError()` directly publishes MQTT. `mqtt_manager.cpp` uses one PubSubClient without a mutex or owner-task queue. WebSocket config handlers also mutate caches and run trend recomputation while loopTask may read them.

The operation lease excludes competing operations, but does not stop loopTask's ordinary MQTT/network/broadcast work. Therefore it does not serialize these accesses. Concurrent use of the shared client/buffer is possible. A hardware crash from this race has not been reproduced during this review.

**Change:** queue mutations and outgoing MQTT work to loopTask. Async callbacks should validate bounded requests, enqueue them and return. Publish immutable state snapshots to readers. Avoid holding a broad mutex across network or filesystem waits.

**Acceptance:** simultaneous browser saves, busy-command rejection, MQTT callbacks, reconnect and history reads cannot invoke PubSubClient concurrently or expose partially updated state.

### 5. Medium: rejected finite measurements can leave the failure flag clear

**Evidence:** `Firmware/src/main.cpp:469–471`, `:551–555`, `Firmware/src/monitoring_payload.h`.

`recordAttempt()` marks failure only for non-finite KH or hardware faults. When both finite attempts fail quality validation, the final branch publishes an error string and returns without setting `measurementFailed`. With otherwise healthy hardware/temperature/storage, HA's Controller Problem can remain false while the accepted KH value stops updating.

**Change:** separate attempt outcomes from final measurement-cycle outcomes. Mark the cycle failed if it ends without an accepted result, except intentionally raw or cancelled work according to a documented policy. Clear only after a successful accepted cycle.

**Acceptance:** two finite, quality-rejected attempts set Measurement Failed and Controller Problem, retain old KH, and expose the rejection reason.

### 6. Medium: selected retry values, timestamps and latest-attempt identity diverge

**Evidence:** `Firmware/src/main.cpp:199–213`, `:499–568`, `:1599`; `Firmware/src/web_server.cpp:167–191`.

Each sample acquisition updates the global sample timestamp. Selecting attempt one after attempt two restores attempt one's pH value without restoring its sample timestamp. `updateCachedKH()` stamps publication time even though history is explicitly written using the chosen attempt's completion time. `publishKHResult()` calls `storeLastKHResult()` and overwrites the latest attempt with the selected observation, so “Latest attempt” may actually describe the earlier selected attempt. The sample timestamp is not restored on boot.

**Reproduced:** first sample at 1800000000, second sample at 1800001800, first observation selected at 1800003600. The displayed pH returned to the first value, but its timestamp stayed 1800001800; KH freshness became 1800003600.

**Change:** introduce an observation record carrying run ID, sample-acquisition time, completion time, pH, KH, quality and provenance. Maintain distinct latest-attempt and last-accepted records. Restore those records coherently after reboot. Selected curves should also match the selected run; restoring analysis points currently does not restore all live/Gran display buffers.

**Acceptance:** selecting either retry preserves its own values/times/curve; latest attempt still identifies the actual final attempt; reboot preserves provenance.

### 7. Medium: acid-volume changes from HA make the web value oscillate

**Evidence:** `Firmware/src/ha_discovery.cpp:555`; `Firmware/src/web_server.cpp:165–180`, `:1235–1274`.

The HA handler writes NVS but does not update `cachedHClVol`. Its immediate full broadcast shows the new value; subsequent two-second light broadcasts show the old cache. Full broadcasts continue reading the new NVS value. The cache updates only through another path, such as acid consumption or a web edit.

**Change:** one owner-task setter must update persistence, cache and publications together. Also align the HA discovery maximum of 5000 mL with the web/parser maximum of 20000 mL, or deliberately use one supported limit everywhere.

**Acceptance:** changing the value from either UI stays consistent across all full/light broadcasts and MQTT states.

### 8. Medium: HA lacks measurement freshness independent of connectivity

**Evidence:** retained KH/Sample pH discovery in `ha_discovery.cpp`; reconnect publication in `main.cpp:2557` onward.

The controller republishes saved scalar values on reconnect without their acquisition time. Availability means the device is online, not that KH is recent. A long-unmeasured controller can appear online with an old usable-looking number; reconnect also cannot communicate when that observation was actually taken.

**Change:** preserve existing entity IDs, add last accepted measurement time, last sample time and explicit freshness/validity metadata or a stale-measurement entity. Base staleness on schedule and a documented tolerance. Reconnection must not refresh measurement age.

**Acceptance:** an online controller with an overdue measurement is distinguishable from a healthy, freshly measured one; reconnect preserves age.

### 9. Medium: history can fill the small filesystem and writes are incompletely checked

**Evidence:** `main.cpp:469–487`, `web_server.cpp:1426–1530`, `:1572` onward; `Firmware/partitions.csv`.

KH/pH/Gran histories are pruned, but attempts and temperature-provenance sidecars grow without a bound. Precision history also appends without a retention policy. The filesystem is only `0xF0000` bytes (960 KiB), shared with web assets and diagnostics. Several writers test file-open success but ignore short writes; Gran and some other failures only reach Serial. The retained storage flag mainly covers the fault journal rather than all measurement persistence. Pruning needs temporary free space and rewrites retained content on every append.

**Change:** define a preservation-first capacity policy: expose free space, reserve write/compaction headroom, rotate/archive evidence only under an explicit retention policy, check every write/flush outcome, and report history persistence separately from measurement acceptance. Avoid silently deleting historical evidence.

**Acceptance:** simulated full filesystem/partial writes do not report successful persistence or destroy the previous file; UI/HA expose the storage failure. Repeated failures do not grow storage without limit.

### 10. Medium: settings can report “Saved” without successful persistence

**Evidence:** `config_store.cpp` setters generally ignore `Preferences::put*()` return values; `web_server.cpp:513–522` echoes submitted values in successful replies.

The server often acknowledges success after a void setter regardless of NVS failure. It also echoes the submitted value rather than the effective stored value. For example, the server accepts positive acid molarity below 0.001 while the config setter clamps it to 0.001. The normal browser input may prevent that particular entry, but the API contract still disagrees with persistence.

**Change:** setters return success and effective values; reject unsupported values consistently instead of silently clamping new writes. Send success only after persistence succeeds. Keep multi-field calibration/schedule records coherent under interrupted writes.

**Acceptance:** failed NVS writes produce a rejected save and preserve the previous setting; acknowledged values equal the values used by measurement.

### 11. Medium: pH calibration can commit after cancellation and mix temperatures

**Evidence:** `web_server.cpp:784–913`, `measurement.cpp` acquisition loops.

Calibration checks abort near entry but not immediately before EZO calibration or analog NVS commits. A cancellation during the subsequent reads can still lead to a completed calibration write. ADC/pH inner loops also do not consistently check cancellation. Separately, one global calibration temperature is replaced whenever any buffer point is calibrated; the other points retain voltages measured at their previous temperatures. The code warns about this but still accepts the mixed set.

**Change:** check cancellation throughout long acquisition and before every calibration commit. Stage a complete calibration session, or store per-point temperature/time and transform points consistently. Commit validated calibration atomically; retain the old set on cancellation/failure.

**Acceptance:** abort at every calibration stage leaves the previous calibration unchanged; mixed-temperature points cannot silently become one fresh calibration set.

### 12. Medium: acquisition accepts very sparse successful samples

**Evidence:** `measurement.cpp:435–469`, `:923–970`, `:1025–1047`.

Oversampling and pH/voltage averaging reject only zero valid readings. A nominal 16-sample ADC batch can succeed with one valid conversion, and the outer average can similarly succeed with one valid result. Consequently the requested averaging level does not guarantee its implied quality during intermittent sensor faults. This is an accuracy risk, not proof that existing tank readings are wrong.

**Change:** require a minimum count/fraction, record requested/valid/rejected counts, and propagate acquisition quality into acceptance. Treat timeout/noise/insufficient samples explicitly rather than relying solely on a later Gran fit.

**Acceptance:** severe intermittent I2C faults cannot masquerade as a normal high-precision reading; modest recoverable failures follow a documented tolerance.

### 13. Medium: scheduler startup and offline semantics are misleading

**Evidence:** `scheduler.cpp:12`, `:88–93`, `:103–110`; `scheduler.h` fallback interval.

Startup sets `lastMeasurementTime` to boot time. A due slot in the first five minutes is then marked as already run even if no measurement actually occurred. Without NTP, every enabled mode uses a fixed six-hour fallback irrespective of a selected one-hour or 24-hour interval. Busy slots can also expire after the two-minute window; that last behavior is an existing policy limitation, not a newly introduced regression.

**Change:** track actual accepted starts separately from boot time, define an overdue-slot policy, and honor the selected interval during unsynced interval scheduling. Explain custom-schedule fallback in the UI. Retain DST/civil-time behavior intentionally.

**Acceptance:** reboot just before a slot does not falsely deduplicate it; NTP failure does not silently change a selected interval; delayed work follows a bounded, visible policy.

### 14. Medium: stale trend values are not cleared

**Evidence:** `web_server.cpp:1670–1740`, `main.cpp` trend publication, `app.js:307` onward.

`computeKHSlope()` returns NaN on insufficient data or invalid time without clearing the previous cached regression. Publication omits invalid slopes rather than clearing retained state, and the UI only replaces slope when a non-null field arrives. After shortening a window to fewer than three observations, the old trend can still appear current. Reading is also capped at the first 200 qualifying rows rather than the latest 200; this matters for sufficiently dense data.

**Change:** return a complete valid/invalid trend snapshot with time window, count and computed-at time. Clear stale state across UI and MQTT. Use latest bounded data or streaming regression.

**Acceptance:** making a trend window insufficient visibly clears the old trend; a long history includes the newest observations.

## Design and maintenance risks

These are proposed improvements rather than claims of reproduced hardware failure.

1. **Prediction-biased retry selection.** `retry_selection.h` chooses whichever valid observation is closer to the historical prediction. This is intentional and tested, but can pull accepted data toward the model during real dosing changes. Keep both observations visible and evaluate the policy on replayed step changes. Do not silently replace it with averaging. A change to this scientific policy deserves separate review.
2. **WebSocket control trust boundary.** Uploads require authentication, but ordinary WebSocket pump commands and config changes do not have equivalent authentication/origin checks. Any client with network access can control them. Define the intended LAN trust model and add appropriate write protection without repeated per-command confirmations.
3. **Deployment consistency.** The filesystem backup fails closed if an optional historical file does not exist. Recovery files have a manifest, but all legacy history files are still mandatory. Also, sequential backups are not a device-wide frozen snapshot. Extend the manifest to all retained files and use a coherent backup/deployment transaction. Prefer staged/versioned assets; individual asset uploads can temporarily mix HTML/JS/CSS versions.
4. **Build reproducibility.** `platformio.ini` leaves the platform unpinned, uses dependency ranges and a moving EZO Git reference. Pin a known tested platform/dependency set and record build provenance. Add one documented command/CI job covering native, standalone, Python and browser suites.
5. **WiFi compatibility.** `wifi_manager.cpp:18` forces 802.11b-only globally. This may suit the original weak-signal installation but excludes networks that disable legacy b rates. Make compatibility mode explicit and test reconnect/OTA on the actual repeater setup before changing it.
6. **Documentation accuracy.** The root README describes a fixed endpoint of pH 4.3 and least-squares three-point calibration; code uses `ENDPOINT_PH = 4.5` and piecewise calibration. Update these descriptions and distinguish regression precision, repeatability and absolute accuracy. Firmware already correctly labels its Gran interval as conditional; preserve that qualification.
7. **Tests miss integration boundaries.** Several regressions compile extracted functions or assert source structure. They are useful but can pass while production sequencing remains wrong, as the retry timestamp example shows. Add end-to-end owner-task/persistence/publication tests with a fake clock, broker and sensor transport. Preserve focused numerical tests.

## UI and design proposal

Keep the current dark visual style and four-page structure. Existing separation of Overview/History/Setup/System, offline banner, save feedback, touch targets and focus styles is useful. A wholesale redesign is unnecessary.

| Area | Proposed change | Reason |
| --- | --- | --- |
| Overview | Put active measurement/sensor/storage fault and overdue status immediately beside the last accepted KH. | Current detailed fault/recovery messages are in System, while Overview's alert strip only handles acid/probe/calibration age. A green “in range” value can be old. |
| KH value | Show two decimals consistently, with age and accepted status. | Overview currently rounds to one decimal while history, latest attempts and HA expose two. Small SPS-relevant changes disappear from the main value. |
| pH | Keep Sample pH and Chamber pH separate; add chamber acquisition time. | “Latest” currently does not tell how old a manual chamber reading is. |
| Result detail | Separate “Last accepted result” from “Latest attempt”; show selected retry and reason. | Prevent contradictory values, timestamps and curves. |
| History | Default to observations plus one clearly labeled trend; make smoothing and forecast optional. | Current default enables points, smoothing, trend and forecast together. Those are different kinds of information. |
| Health | Use “Fit quality” consistently instead of an unqualified “Confidence %”. | The percentage is heuristic, not a probability that KH is correct. Keep uncertainty details available. |
| Calibration | Show ordered steps, saved calibration, pending measurement and commit status. | Prevent users confusing a collected volume/draft with active calibration. |
| Network | Construct WebSocket URL from page protocol and `location.host`. | Current `ws://` plus `location.hostname` loses non-default ports and does not support HTTPS reverse-proxy use. |
| Small screens | Increase critical age/fault/help text from the current 11 px tier; verify 320/390 px layouts and zoom. | Status and calibration instructions deserve readable text. This requires a visual pass; no overflow defect is claimed without it. |

## Proposed implementation sequence

| Phase | Changes | Completion criteria |
| --- | --- | --- |
| 1 — Protect measurement inputs | Fix manual pH MQTT publication, reject ADC configuration mismatches, stop explicit-sensor fallback, enforce valid sample counts, make calibration cancellable. | Sensor fault injection and calibration-abort tests pass; no invalid acquisition can become an accepted observation. |
| 2 — Unify state and ownership | Add observation records; separate accepted/latest attempt; repair timestamps and acid cache; queue config and MQTT work to loopTask. | Retry/reboot/browser/HA interleavings produce coherent values and no concurrent client access. |
| 3 — Make failures observable | Fix final rejection flag, persist measurement timestamps, add stale-data status, clear invalid trends, surface active faults on Overview. | HA restart/reconnect and failed/overdue runs never make old data appear newly measured or healthy. |
| 4 — Protect persistence and scheduling | Check NVS/file writes; design bounded evidence storage and consistent backups; fix startup deduplication and offline interval behavior. | Full-disk, interrupted-write, reboot, midnight/DST, busy-slot and NTP-outage tests pass. No history lost in deployment rehearsal. |
| 5 — Refine UI and documentation | Apply the targeted design changes above; fix proxy URL; align labels, ranges, endpoint and calibration documentation. Pin tested dependencies and unify test execution. | Browser tests plus screenshots at desktop/320/390/768 px, keyboard navigation, 200% zoom, disconnect/reconnect and calibration flows pass. |
| 6 — Validate on hardware | Confirm pump delivery gravimetrically at the actual fast/Gran settings; measure a stable reference repeatedly; compare baseline and changed firmware; test recovery under controlled conditions. | Predefined delivery/measurement tolerances and fault behavior are met; deployment has verified history/config backup and rollback. |

Do not tune Gran windows, thresholds or prediction selection merely to make results look smoother. Establish repeatability and reference accuracy separately, then review any scientific-policy change with the raw observations and replay evidence.
