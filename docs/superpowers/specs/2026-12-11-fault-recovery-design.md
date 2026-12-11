# KH controller fault recovery — proposed design

Status: approved for implementation by Dominik on December 11, 2026, with Home Assistant error monitoring added. Implemented and deployed as 0.7.2 after separate user authorization; retained history, settings and schedule verified. Bench fault injection and extended observation remain separate.
Branch: `codex/fault-recovery`. Created from `47ab612`; the checkout also contains pre-existing uncommitted changes, which remain untouched and must be treated as part of the working baseline.

## Evidence and limits

Read-only inspection on December 11, 2026, using the open controller page and downloaded `kh_diagnostics_20261211_0840.json`:

- Installed firmware: 0.6.4, build October 3, 2026, 19:09:42. Matching version text does not prove binary identity with the working checkout.
- Temperature was unavailable at 23:00, 02:00, 05:00 and 08:00; measurements used the configured 23°C fallback. No successful recovery appears in the retained log.
- At 05:08:19 fast titration began; at 05:08:21 a titration "timeout" appeared; at 05:08:22 post-wash reported a sample-pump "timeout". The attempt was invalidated.
- The local titration deadline is 180 seconds, so the two-second failure points to another failure path mislabeled as a timeout. The exact initiating cause is unknown.
- In the inspected source, the global motor-fault flag can block cleanup and produce the second message; the retained log does not establish a second physical pump failure.
- The next scheduled measurement completed at 08:22:53 with 8.14 dKH, without reboot. Approximate last boot: December 9, 02:00.
- The previous crash breadcrumb says `motor: titrate 33 units`. It is not a stack trace and can be stale because successful moves do not clear it.
- The downloaded log retains only 40 messages; it cannot establish when temperature first failed or diagnose the earlier crash.

## Approaches considered

1. **Diagnostics only:** fix error classification and retain first-fault evidence. Smallest change and useful independently, but recovery remains limited.
2. **Diagnostics plus bounded subsystem recovery — recommended:** distinguish fault causes, verify driver health before subsequent operations, and service temperature recovery independently. Keeps measurement integrity while handling recoverable faults.
3. **Automatic controller reboot:** simple escalation but loses context, does not verify physical recovery, and can produce reboot loops. Defer until evidence identifies a failure that subsystem recovery cannot resolve.

Approved scope: implement approach 2 in separately testable stages, beginning with approach 1. No automatic reboot or new retry of a failed attempt in this first release; retain existing confirmation runs for finite suspect results that pass hardware checks.

## Proposed behavior

### 1. Explain and preserve the first failure

Return/store distinct causes: timeout, UART unavailable, driver shutdown, command rejected, incomplete software step count, invalid request, uninitialized motor, user abort, and blocked by an earlier fault. Existing boolean motor APIs can remain for callers; a structured record supplies details.

Capture pump, operation/phase, run ID, uptime and wall time validity, requested/emitted steps, elapsed/deadline milliseconds, command return code, UART validity and raw driver status. Mark unavailable fields explicitly. Emitted steps are software accounting, not measured liquid delivery.

Keep the first actual fault immutable for that attempt. Cleanup failures are secondary events, not replacements. User abort is cancellation, not a hardware fault. Sample cleanup blocked by the earlier fault should say exactly that, rather than claim another timeout.

Retain the latest eight fault/recovery events in memory and persist a bounded snapshot after outputs have stopped. Use two alternating files with sequence number, schema version, checksum and a maximum 8 KiB per file; on boot select the newest valid snapshot. A failed/torn write must leave the previous valid snapshot readable. Report storage failure without delaying shutdown or discarding in-memory evidence. Never prune existing measurement history.

Clear active motor crash breadcrumbs after successful or normally handled termination; retain them on an actual interrupted/crashed path. Label the boot display as the last active operation, not a proven crash cause.

### 2. Recover pumps at a controlled boundary

On any motor hardware/control fault: stop motion, disable both pump drivers, preserve the fault, invalidate the measurement, and skip automatic cleanup. Do not retry an uncertain acid dose or reinterpret emitted steps as delivered volume.

Before a later manual or scheduled operation, run a preflight with outputs disabled. For UART-equipped hardware, check each required driver independently. After a communication failure, allow three application-level checks at elapsed 0, 1 and 5 seconds; the library already retries individual UART transactions, so budget those calls too. Service abort/network/watchdog between checks. No motion during this process.

Each accepted operation gets an attempt ID before preflight. Preflight failure belongs to that attempt, is recorded once, and consumes an accepted scheduled attempt. Successful preflight starts a clean active fault slot for the new operation; prior result/history records remain immutable. KH/wash-and-titrate routines require both drivers; sample-only commands require the sample driver; acid-only commands require the titration driver; combined diagnostics require both. A non-required driver stays disabled. A latched system/queue fault must still be resolved before any output is enabled.

Queue driver-setting writes from WebSocket/configuration handlers to the hardware-owner task and apply only while outputs are disabled, outside active preflight. Implementation ruling: preserve the existing busy-operation guard, so configuration changes during an operation are rejected with feedback; accepted idle settings apply at the next preflight. This preserves one coherent settings snapshot without adding a second configuration queue. Apply health/abort checks before every enable-low path, including non-stepping diagnostic energization; a later diagnostic phase must not re-enable a faulted driver.

Reconfigure an existing driver object only after valid communication and no shutdown bits. Verify driver identity, configured current/microsteps/mode/hold settings and write acknowledgement/readback using the registers supported by the installed library. Do not repeatedly allocate drivers or recreate the FastAccelStepper engine.

A hardware shutdown immediately blocks that operation; do not loop reconfiguration while shutdown persists. A later explicitly requested or regularly scheduled operation may recheck health. A command rejection or step mismatch must leave the queue stopped and driver health checked; if a sound idle queue cannot be established, keep the controller blocked and report manual intervention required.

Distinguish configured/expected TMC2209 hardware from deliberately selected legacy non-UART hardware, separately for both pumps. Persist successful detection as evidence that UART is expected on later boots. Before the first deployment, verify the expected-driver settings for this device, which currently reports TMC detected. A missing expected driver must not silently disable monitoring. Legacy hardware remains supported with an explicit unmonitored status.

Replace unconditional fault clearing with a new-operation transition that requires successful preflight. Historical evidence and the failed attempt remain failed after recovery. Keep the existing schedule; no extra immediate measurement and no catch-up burst.

### 3. Make temperature recovery independent and observable

OneWire access stays owned by the main firmware task. Add a cooperative service called from the idle loop and measurement waits; motor callbacks may advance timers but must not run a bus scan, conversion wait or reinitialization during motion. HTTP/MQTT/UI readers consume snapshots only.

Healthy sampling target: every 10 seconds when service opportunities allow. For externally powered DS18B20 hardware, separate conversion start and result collection, using the required 750 ms conversion interval at 12-bit resolution. Detect parasite-power mode; retain a bounded conversion path at a safe idle point instead of assuming asynchronous power support.

After a bad reading, invalidate it and attempt at most three conversions total, including the initial failed conversion, with rediscovery between attempts. After exhaustion, retry discovery every 30 seconds; after three failed discovery cycles, reinitialize the bus in place once, then back off to 60-second discovery cycles until recovery. This must not allocate repeatedly or power-cycle an unsupported GPIO supply. Sensor return restores normal sampling and resets the reinitialization budget for a future independent outage.

A good cached reading is usable for at most 120 seconds. Disconnected/invalid readings make it unavailable immediately; do not silently reuse the previous good value. Reject disconnected values, non-finite/out-of-range readings and the existing 85°C reset sentinel. Publish source (`sensor` or `configured fallback`), last-success age, recovery state and counters. Log state transitions rather than every poll.

Freeze the chosen temperature for each KH attempt. A reconnect mid-run changes the next attempt's source, not the current attempt's compensation. Audit calibration, direct pH reads and hardware diagnostics as well as KH: calibration requires a reading no older than 10 seconds, with a maximum 3-second acquisition budget before the existing explicit manual-temperature path is used. KH startup uses a valid cache or waits at most 3 seconds before fallback. Acquisition services abort/network/watchdog and honors the global retry/backoff budget. Invalid fallback must still reject the operation before motion. Hardware temperature noise tests must collect distinct conversion sequence numbers, or report unavailable/insufficient samples; repeatedly reading one cached value is not a noise test.

### 4. Make degraded operation visible

System UI and diagnostics show `Temperature unavailable — using 23°C configured fallback`, recovery state, last successful reading age, first motor fault and cleanup outcome. Home Assistant exposes the same source/recovery state without treating fallback as a measured water temperature. Add measurement-temperature provenance without breaking existing attempt/history consumers.

No new recovery button is required: later normal operations pass through preflight. Keep manual restart available. All fault and temperature snapshots read by AsyncTCP must be internally consistent without hardware or filesystem I/O in those callbacks.

## Constraints and acceptance criteria

- Preserve existing calibration, settings, schedule, history, acid limits, abort behavior and the pre-existing working-tree changes.
- No automatic reboot, new retry after a failed/aborted/hardware-faulted attempt, automatic post-fault cleanup or replay of an uncertain dose; retain existing confirmation runs for finite suspect results.
- Do not add a new RTOS task or update hardware libraries as part of this change.
- Healthy temperature target: 10 seconds; cached validity: 120 seconds; failed discovery: 30 seconds, then 60 seconds after one in-place reinitialization following three failed cycles.
- Driver preflight: three checks at elapsed 0, 1 and 5 seconds; shutdown blocks immediately; all outputs remain disabled until preflight passes.
- Fault retention: eight events, two alternating snapshots, at most 8 KiB each; existing measurement history is never pruned.
- Acceptance: a transient disconnect recovers without reboot; a persistent fault remains visible and bounded; no invalid KH is published; no second pump failure is invented from the shared interlock; next scheduled work proceeds only after preflight succeeds.
- Host tests can verify state transitions and commands, not physical delivery, power integrity or the root cause of the observed incident. Deployment and hardware tests are a separate step after implementation review.

December 11 follow-up: 0.7.2 fixes an independently reproduced diagnostics string-lifetime error and reports unexpected resets through retained HA errors, marking interrupted KH attempts failed. The observed panic's exact instruction/task remains unconfirmed because no exception backtrace was retained. See `experiments/reboot_incident_20261211_141616/README.md`.
