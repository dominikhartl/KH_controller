# Review fixes — implementation status

Branch: `fix/repository-review-2026-12-11`, based on `dca70a0`.
The original checkout's Git metadata is read-only. Work is in an isolated checkout;
no firmware, Home Assistant configuration or physical equipment was changed live.

| Review finding | Implementation |
|---|---|
| 1 Manual pH polluted sample pH | Chamber-only update; accepted sample topic is published only with an accepted KH result. |
| 2 Wrong ADS gain accepted | Reject configuration readback mismatch before conversion is accepted. |
| 3 Missing external sensor fallback | Explicit readiness blocks acquisition; internal ADC requires explicit selection. |
| 4 Cross-task web mutations/MQTT | Bounded owner-task queue; immediate abort flag; reject busy commands at receipt; foreign browser Origins rejected. |
| 5 Quality failures not marked | Final retry rejection and rejected precision observations set measurement failure. |
| 6 Retry/reboot timestamps | Atomic accepted observation plus separate latest attempt; original sample/completion times; distinct accepted and displayed curve IDs. |
| 7 HA acid volume/cache mismatch | Read back persisted volume into cache and state; common 20 L upper bound. |
| 8 Connection versus freshness | HA acquisition timestamp, age, stale and acquisition-fault entities; UI explicit stale status. |
| 9 Storage growth/unchecked writes | 128 KiB per CSV, 32 KiB reserve, checked append length, incomplete-tail rejection, storage fault, atomic program replacement and less pruning wear. |
| 10 False save success | Checked NVS writes and failed acknowledgements; atomic complete schedule updates. Existing UI molarity validation already rejected values below 0.001 M. |
| 11 Calibration cancellation/temperature | Abort guards and per-point voltage/temperature/time records with reference-temperature normalization. |
| 12 Sparse acquisition accepted | Require at least 75% successful requested readings. |
| 13 Boot scheduling/fallback | Separate actual runs from boot, configured unsynced interval, 30-minute bounded busy catch-up. |
| 14 Obsolete/incomplete trend | Clear invalid caches, explicit null/unknown states, newest 200 valid observations, hourly refresh. |

Additional UI changes retain the four-tab dark design: two-decimal KH, prominent
faults, chamber-reading age, fit-quality terminology, larger help text, optional
smoothing/forecast and reverse-proxy-aware WebSocket URLs. Same-origin browser
protection does not replace LAN trust or authenticate non-browser control clients.

Backup uses one authoritative retained-file manifest and a renewable ten-minute
lease across download/build/upload. Firmware-only migration is required before
schema-2 filesystem backup can be used on older devices. Per-file asset uploads
remain per-file atomic; deploy matching releases using a backed-up whole image.

Retry selection remains closest usable result to prediction, preserving both raw
attempts. It can prefer the prior baseline after a real abrupt change. The latest
curve is labelled with its own run and is not represented as the selected run.
No automatic deletion of accumulated attempt evidence was introduced; full logs
require export/archiving before logging can continue. Precision retention was
already ninety days; the fix adds capacity/error handling rather than inventing
new retention behavior. WiFi compatibility selection is build-time, defaulting to
existing 802.11b behavior.

## Validation

Final result: **70/70 consolidated checks passed**, including **58/58 native tests**
and a successful ESP32 serial-target firmware build. `git diff --check` is clean.

The consolidated runner includes native policies, all Python regression harnesses,
standalone C++ tests, JavaScript syntax/state checks and an optional ESP32 build.
The initial scheduler and overview-state tests also fail against the original
revision, then pass against this branch. Wrong ADS gain, sparse acquisition,
calibration-temperature provenance and obsolete-trend tests were observed failing
before the respective fixes.

Full rendered-browser testing was blocked by the local Chromium launch sandbox.
Host tests do not establish physical pump-volume accuracy, electrode accuracy,
radio range or behavior on the user's actual broker/controller. No live deployment
or destructive fault injection has been performed. These limits remain release
validation tasks, not claims of successful hardware testing.

## Independent review and correction pass

An independent reviewer raised five Important findings; all were corrected:

1. Temperature normalization now uses the calibration point's absolute temperature
   divided by the reference temperature. Independent physical electrode round-trip
   tests cover mixed temperatures, same-temperature legacy calibration and migration.
2. Backup token, deadline, renewal, expiry and release are serialized. An OTA transfer
   pins the lease so timeout/end cannot release the gates midway through flashing.
3. Filesystem OTA marks storage unavailable before unmounting. Failure remounts
   without formatting and updates availability; an unsuccessful mount stays unavailable.
4. A genuinely absent optional file is distinct from an existing unreadable file.
   An unreadable file or unavailable filesystem cancels the authoritative manifest.
5. A new accepted observation must be durably saved before updating RAM, UI or HA.
   On NVS failure the previous accepted value and its original times stay authoritative.

The review raised no Minor findings. Hardware, actual Home Assistant/broker/radio
behavior and rendered-browser validation were explicitly outside this offline test
run. The reviewer inspected code; the author ran the aggregate test suite.

## Decisions and practical consequences

- Use a separate writable checkout because the original Git metadata is read-only.
  The bundle preserves the branch for importing into the original repository.
- Continue all authorized fixes without extra confirmation; leave deployment and
  merging untouched so equipment behavior does not change during review.
- Preserve prediction-based retry selection and both attempts; abrupt real changes
  can still favor the previous baseline. The UI makes the selected run explicit.
- Preserve one-point calibration workflow using individual temperature records;
  the physical model still assumes an isopotential near pH 7.
- Keep the latest diagnostic curve with its own ID and restore the selected replay
  program; users comparing them must use the displayed run labels.
- Correct the initial review: UI molarity bounds and ninety-day precision retention
  already existed. Error handling and capacity limits were the needed changes.
- Preserve evidence when logs reach capacity; logging stops visibly until archival.
- Require schema-2 backup and password authentication; older firmware needs a
  firmware-only update before filesystem upload. The backup lease lasts ten minutes
  between renewals; an active OTA transfer cannot lose exclusion mid-transfer.
- Keep per-file asset uploads and recommend one matching whole filesystem image;
  individual uploads are not a multi-file version transaction.
- Keep WiFi compatibility selectable at build time with the existing default;
  changing it requires rebuilding the firmware.
- Do not claim physical or rendered-browser validation from host tests. The sandbox
  blocked Chromium launch and local preview-server binding. No hardware was flashed.

## Opening the branch in the original repository

The working checkout is `/tmp/khcontroller-review-fixes-20261211`.
The original checkout remains on its original branch. From the original repository,
these commands import the saved branch without merging it:

```sh
git fetch ./review-fixes-2026-12-11.bundle fix/repository-review-2026-12-11:fix/repository-review-2026-12-11
git switch fix/repository-review-2026-12-11
```

The bundle requires the existing base commit `dca70a0`, already present in the
original repository. It includes all fix commits and the review/implementation docs.
