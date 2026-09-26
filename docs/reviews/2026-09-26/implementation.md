# Implemented repairs and live experiment record

Branch: `codex/kh-repeatability`. Hardware calibration is unchanged. The primary checkout's existing no-slope-based-automatic-rerun change is preserved. README accuracy explanations were not used as a premise for the review.

## Changes

- Correct inverse Nernst scaling of pH-per-mV coefficients. Preserve measured temperatures and distinguish missing sensor/manual temperature from sensor failure. Keep HTTP and active measurement telemetry from performing concurrent or timing-altering temperature reads.
- Stable EZO tail only, no stale samples masking temperature/read failures. Passive ADC raw-code/timing/config observations are available at `/api/adc`.
- One operation lease excludes overlapping measurements, calibration, configuration, and updates. Initialize command state before publication. Preserve aborts through cleanup and prevent aborted/hardware-failed KH publication.
- Check movement completion, timeouts, driver shutdown and UART status. Initialize saved driver settings before hardware. Emitted steps do not prove actual fluid delivery.
- Store every attempted measurement separately. Raw runs leave retained normal KH/control output unchanged. Remove automatic result selection by proximity to predicted aquarium KH.
- Atomic titration calibration pair with pending replay units. Failed/aborted replay clears pending staging; failed pH calibration preserves existing calibration.
- Protect history from invalid clocks and unsafe replacement, use newest window rows, synchronize broadcasts, and keep diagnostics response cursors separate.
- Firmware uploads authenticated; HTTP filesystem images rejected. Individual web assets can be replaced without touching history. No automatic LittleFS formatting after mount failure. Backup script fails closed and preserves replay/attempts files.
- Repair DNS recovery and DST schedule calculations. Correct calibration and busy UI controls.
- Gran slope is a relative diagnostic, not a unique pump/tube failure indicator. Remove unsupported absolute-band confidence penalty; refresh comparison reference after pH or pump calibration without altering either calibration. Conditional regression interval uses retained-point Student-t degrees of freedom; it does not cover window selection or device uncertainty.
- Restore the vendored FastAccelStepper manifest so a clean checkout builds.

## Verification before first upload

58 native tests pass. Additional sensor, EZO, cancellation, storage/backup, motor/schedule, concurrent operation gate, command-publication ordering, Gran publication policy and UI display regressions pass. ESP32 serial-target firmware build passes (about79% application flash,23% static RAM). Independent integration reviews identified and prompted fixes to cancellation, fault propagation, stale calibration staging and command initialization.

## Experiment protocol

500L aquarium, supplement dosing about0.02dKH every30minutes, test waste returned to aquarium. Automatic timer explicitly disabled and original interval schedule saved. Three unchanged-setting raw runs, individually captured; stop on invalid result, hardware fault, reboot, disconnect or timeout. No automatic physical retry. Restore original schedule only after idle verification. No recalibration or speculative volume adjustment.

Three runs provide one time-adjusted middle residual, not an established precision estimate. Dosing phase and aquarium mixing can contribute to that residual. The acid returned from testing is another small systematic change. Compare full curves, pH reversals, stabilization, temperatures and ADC observations alongside KH.

Evidence and live status: `experiments/reproducibility_20260926/`. Check deployment verification and experiment summary before making any live-result claim.
