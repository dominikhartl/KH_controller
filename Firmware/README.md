# KH Controller - Firmware

![KH Controller](../docs/images/KHcontroller.jpeg)

An ESP32-based automated carbonate hardness (KH) and pH measurement device for reef and freshwater aquariums. It performs acid-base titration to measure alkalinity with high accuracy and integrates seamlessly with Home Assistant.

For hardware details (bill of materials, PCB layout, pin configuration, HCl preparation, 3D prints), see the [main README](../README.md).

## Getting Started

### Prerequisites

- [PlatformIO](https://platformio.org/) (VS Code extension or CLI)
- An MQTT broker (e.g., Mosquitto, or the one built into Home Assistant)
- WiFi network

### Setup

1. **Clone the repository**

   ```bash
   git clone https://github.com/dominikhartl/KH_controller.git
   cd KH_controller/Firmware
   ```

2. **Configure credentials**

   ```bash
   cp include/credentials.h.example include/credentials.h
   ```

   Edit `include/credentials.h` with your WiFi and MQTT credentials, and uncomment
   `KH_OTA_PASSWORD` with a unique, nonempty password. Firmware builds require it
   so an update cannot accidentally disable authenticated OTA.

3. **Build and upload firmware** (via USB)

   ```bash
   pio run -t upload
   ```

4. **Upload web interface** (LittleFS filesystem)

   ```bash
   KH_BACKUP_HOST=khpro.local pio run -e serial -t uploadfs --upload-port /dev/cu.usbserial-DEVICE
   ```

   Replace the serial device path for your computer. `KH_BACKUP_HOST` is the
   device's HTTP hostname or IP address, independent of the USB upload port;
   the device must remain reachable over WiFi while its retained files are
   downloaded before the filesystem image is built. It defaults to
   `khpro.local` for serial uploads, or the OTA upload hostname for OTA uploads.

   Both upload environments cancel if any retained file cannot be backed up.
   This currently also blocks fresh devices that lack optional files such as
   `precision.csv` or `last_titration.prog`: a missing-file response cannot yet
   be verified against a device file manifest. Do not bypass the preservation
   hook on a device containing history.

5. **OTA updates** (after initial USB upload)

   The device advertises itself via mDNS (default: `khpro.local`). Use the `[env:ota]` environment:

   ```bash
   pio run -e ota -t upload                                    # default device
   pio run -e ota -t upload --upload-port mydevice.local        # specific device
   ```

### pH Sensor Options

The firmware supports three pH sensor configurations, selectable in **Settings → Advanced → pH Sensor**:

| Sensor | Type | Resolution | Notes |
|--------|------|------------|-------|
| DF-Robot pH Meter V2 | Analog (ESP32 internal ADC) | 12-bit | Default, no extra hardware needed |
| DF-Robot + ADS1115 | Analog (external 16-bit ADC) | 16-bit | Lower noise, I2C on GPIO26/33 |
| Atlas Scientific EZO pH | Digital (I2C) | ±0.002 pH | Requires EZO circuit + isolation board |

**Auto-detection (default):** On boot, the firmware probes I2C in priority order: EZO (0x63) → ADS1115 (0x48) → internal ADC. The first detected device is used. Override this via the pH Sensor setting if needed.

**EZO pH calibration:**
- The EZO circuit stores calibration data onboard — it persists even without power
- Calibration must be done in order: **pH 7 first**, then pH 4, then pH 10 (issuing pH 7 clears previous calibration)
- The web UI enforces this order by disabling buttons until the prerequisite step is complete
- At least a 2-point calibration (pH 7 + pH 4) is required for measurements
- Probe health is reported via the EZO's `SLOPE,?` command (acid/base slope percentages)

**Switching sensors:** Recalibrate pH after switching sensor type — calibration data is sensor-specific.

### Multi-Device Setup

Multiple devices can run on the same network. Each device needs a unique name:

1. Open the web UI and set **Device Name** in Configuration (e.g., `KHpro-reef`, `KHpro-frag`)
2. Reboot the device — mDNS hostname, MQTT topics, and HA discovery IDs update automatically
3. Upload to a specific device using `--upload-port`:

   ```bash
   pio run -e ota -t upload --upload-port khpro-reef.local
   pio run -e ota -t uploadfs --upload-port khpro-reef.local
   ```

### Configuration

All parameters can be configured via the web interface or Home Assistant. They are persisted in flash (NVS) and survive reboots.

| Parameter | Default | Description |
|-----------|---------|-------------|
| Device name | KHpro | mDNS hostname, MQTT prefix, HA device ID (reboot to apply) |
| Titration volume | 13.4 mL | Volume dispensed per `cal_drops` drops |
| Correction factor | 1.0 | Manual adjustment multiplier |
| HCl molarity | 0.02 mol/L | Concentration of titration acid |
| HCl volume | 5000 mL | Remaining acid supply |
| Calibration drops | 6000 | Drops counted during pump calibration |
| Fast titration pH | 5.0 | pH threshold for switching to precise mode |
| Endpoint method | Gran (0) | `0` = Gran analysis, `1` = fixed pH endpoint |
| Min start pH | 7.5 | Reject measurement if sample pH is below this |
| Stabilization timeout | 2000 ms | Max wait time for pH reading to stabilize |
| pH sensor | Auto (0) | `0` = Auto-detect, `1` = Internal ADC, `2` = ADS1115, `3` = EZO pH |

## Web Interface

Access the dashboard at `http://<devicename>.local` (default: `http://khpro.local`) or the device's IP address.

The dashboard is organized as a 4-tab single-page app (segmented top nav: **Overview · History · Setup · System**). The header carries the device name and color-coded status pills for WiFi, MQTT, NTP, WebSocket, and probe health. A live-measurement banner appears at the top of any tab while a titration is running and tapping it jumps to History → Live.

### Overview

- **KH and pH hero cards**: large value, status pill (in-range / check / out-of-range), and a 7-day smoothed spark with min/max readouts. The KH spark also overlays the server-fitted trend line.
- **Metric strip**: Measured pH (latest), HCl remaining (mL + horizontal fill bar), and a tap-able **Next measurement** card that jumps to Setup → Schedule.
- **Action row**: tinted buttons for Measure KH (blue), Measure pH (green), and Fill (orange). The KH/pH buttons turn into red **Abort** controls while a measurement runs.
- **Alerts strip**: surfaces low HCl, replace-grade probe health, and overdue calibration only when a condition is active.

### History

- **Mode segmented control**: KH / pH / Gran / Live, all sharing one chart canvas.
- **Range pills**: 1 d / 3 d / 7 d / 10 d (hidden in Live mode).
- **KH layer chips**: Points, Smooth, Trend, Score, Forecast — each toggles a dataset; the choices persist in `localStorage`.
- **Gran view** shows the R²/endpoint-pH history as the main chart, with a "Last titration curve" `<details>` that reveals the scatter + fit + window + equivalence point on demand.
- **Live mode** is always available, not buried — it shows the current titration in progress and the most recent curve when idle.
- Sub-info row: KH trend slope, Gran confidence percentage.

### Setup

A stack of accordion sections (the first is open by default):

1. **Calibration** — pH 4 / 7 / 10 buffers (with cal age + measured mV per buffer; EZO order-enforcement built in), Sample Pump cal, Titration Pump cal.
2. **Chemistry** — HCl molarity, HCl remaining, correction factor.
3. **Schedule** — Custom time slots / fixed Interval / Never, with anchor time and live preview.
4. **General** — device name, measurement temperature, KH trend window, smooth half-life, EMA alpha, wash cycles, pH sensor selector.
5. **Network (MQTT)** — broker host, port, user, password.
6. **Advanced** — collapsed by default. Titration internals (start/fast pH, max acid, stab/mix timeouts, Gran readings/step, R² cutoff), pump RPMs and step sizes, Gran burst settings, and the Gran burst test button.
7. **Firmware Update** — separate `.bin` upload for firmware and filesystem images, with an inline progress bar.

Each input writes immediately on change with a transient "Saved" confirmation; the WebSocket round-trip echoes a `configResult` to confirm.

### System

- **Status overview**: 3 pills — Probe (Good/Fair/Replace), Network (OK / WiFi only / MQTT only / Offline), Storage.
- **Probe Health** card with per-metric values (status, acid/alk slope, cal age, asymmetry, noise, current mV, cal voltages) and inline asymmetry + noise trend sparklines.
- **Tools**: Clean Tube, Precision Test, Full Diagnostics; below that, **Motor Ramp Test** with split per-pump buttons (Sample / Titration) — finds the safe max RPM per pump and writes it to config. Run it on a new build or after a maintenance event.
- **System Info**: WiFi RSSI, uptime, water temperature; a red crash card appears only when the previous boot recorded a fault.
- **Activity**: full event log with timestamped messages and errors.
- **Export**: CSV history download and JSON diagnostics download.
- **Power**: Restart Device (with confirmation).

## Home Assistant Integration

The device uses MQTT auto-discovery, so entities appear automatically in Home Assistant once connected to the same MQTT broker.

### Recovery and error monitoring (0.7.2)

The retained `<devicename>/health` topic (normally `KHpro/health`) reports active problems independently of the retained `<devicename>/error` text. Discovery adds **Controller Problem**, **Motor Fault**, **Measurement Failed**, **Temperature Fallback**, **Diagnostic Storage Fault**, **Recovery Active**, and **Unmonitored Driver** binary sensors, plus **Motor Fault Reason**, **Temperature Recovery**, **Error Sequence**, and **Last Error Unix Time** sensors. Existing **Last Error**, **Water Temperature**, and **Temperature source** entities are preserved.

Use Controller Problem for a persistent alert, Temperature Fallback for sensor outages, and Error Sequence changes for new error notifications. Last Error remains available after recovery; its presence alone does not mean a fault is still active. General warnings/errors update Last Error without incorrectly marking a KH measurement failed. A successful accepted KH result clears Measurement Failed; successful motor preflight clears Motor Fault. Water Temperature is unavailable during fallback, rather than reporting the configured compensation value as measured water temperature.

Unexpected panic, watchdog and brownout resets are recorded through Last Error on the next boot. A retained KH-operation marker also raises Measurement Failed for interrupted KH attempts. Normal update/cold boots do not raise a false crash error. This records reset type and activity context; a full exception backtrace requires separate crash capture.

Health is published on changes (at most once a second), at least every 30 seconds while connected, and after reconnect. Failed publishes are retried; the MQTT availability/LWT entity still distinguishes a disconnected controller. No Home Assistant notification automation is installed by the firmware.

Temperature recovery runs without restarting the controller: up to three conversions, rediscovery after 30 seconds, then one bus reinitialization after three failed cycles and 60-second backoff until recovery. KH compensation is fixed for each attempt, using a sensor reading no older than 120 seconds or the configured fallback. Calibration requires a reading no older than 10 seconds, with a 3-second acquisition budget.

A pump fault stops and disables both outputs and skips cleanup. The failed dose is never replayed. A later manual or scheduled operation checks the required drivers at elapsed 0, 1, and 5 seconds and verifies their configuration before motion. Shutdown flags block immediately. Per-pump **Driver monitoring** settings are Auto detect, UART required, and explicit Legacy/unmonitored; an absent driver never silently becomes legacy. Settings are rejected while busy; accepted idle changes apply during the next preflight. There is no new automatic reboot or immediate retry of a failed KH attempt.

Download `/api/recovery` for readable fault evidence and temperature status. The latest eight events and first motor fault are stored in two alternating checksummed `/diagnostics/faults-*.bin` snapshots, each below 8 KiB. Writes run only with pump outputs disabled. `save_history.py` preserves these and the additive `/history/attempt_sources.csv` provenance file during filesystem uploads; original history CSV columns are unchanged. Physical pulse delivery and recovery still require hardware acceptance testing before release.

### Entities Created

**Sensors**: KH value (dKH), pH (start), measured pH (live), KH trend (dKH/day), KH deviation (dKH, signed `measured − predicted`), measurement confidence, Gran R², cross-validation diff, data points, measurement time, sample volume (computed from calibration), WiFi signal, uptime, probe health, acid slope efficiency, alkaline slope efficiency, probe asymmetry, probe response time, calibration age

**Number inputs** (configurable): Titration volume, correction factor, HCl molarity, HCl volume, calibration units, fast titration pH, min start pH, stabilization timeout

**Select inputs**: Endpoint method (Gran/Fixed pH), schedule mode (Custom/Interval), interval hours

**Text inputs**: 8 schedule slots (HH:MM format), anchor time

**Buttons**: Measure KH, Measure pH, Measure Sample, Measure Titration, Fill Titration, Calibrate pH 4/7/10, Measure Voltage, Restart

**Binary sensors**: Device connectivity, KH deviation alert (`device_class: problem`)

### KH Deviation Alert

The firmware fits a trend (and a diurnal cycle when ≥8 history points are available) to recent KH measurements and predicts the expected value at the time of each new measurement. If a measurement disagrees with the prediction, a re-measurement is run automatically. The **KH Deviation Alert** binary sensor turns `on` only when even the re-measurement is still outside the expected band — a strong signal of a real change (water change, dosing event, leak, probe drift). It auto-clears on the next in-threshold measurement. The signed **KH Deviation** sensor reports `measured − predicted` in dKH so HA notifications can include direction and magnitude. Both states are retained, so HA preserves the alert across reboots.

Example HA automation:

```yaml
alias: KH Deviation Alert
trigger:
  - platform: state
    entity_id: binary_sensor.khpro_kh_deviation_alert
    to: "on"
action:
  - service: notify.mobile_app_<your_phone>
    data:
      title: "KH deviated from prediction"
      message: >-
        KH is {{ states('sensor.khpro_kh') }} dKH
        ({{ states('sensor.khpro_kh_deviation') }} dKH vs prediction).
```

## MQTT Topics

All topics are prefixed with the device name (default `KHpro/`):

| Topic | Direction | Description |
|-------|-----------|-------------|
| `cmd` | Subscribe | Command input (see commands below) |
| `message` | Publish | Status messages |
| `error` | Publish | Error messages |
| `kh_value` | Publish | Calculated KH in dKH (retained) |
| `startPH` | Publish | pH at start of titration (retained) |
| `mes_pH` | Publish | Live pH during measurement |
| `confidence` | Publish | Measurement confidence score (retained) |
| `kh_slope` | Publish | KH trend in dKH/day (retained) |
| `kh_deviation` | Publish | Signed deviation `measured − predicted` in dKH (retained) |
| `kh_deviation_alert` | Publish | `ALERT` / `OK` — fires when re-measurement still deviates (retained) |
| `gran_r2` | Publish | Gran analysis R² value (retained) |
| `cross_val` | Publish | Cross-validation difference in dKH (retained) |
| `data_pts` | Publish | Number of data points used (retained) |
| `meas_time` | Publish | Measurement duration in seconds (retained) |
| `availability` | Publish | Online/offline status (LWT) |
| `diagnostics` | Publish | RSSI, uptime, free heap, probe health (JSON) |
| `config/*/set` | Subscribe | Configuration commands from HA |
| `config/*` | Publish | Configuration state for HA |

## Commands

Commands can be sent via MQTT (`<devicename>/cmd`), the web interface, or Home Assistant buttons.

| Command | Code | Description |
|---------|------|-------------|
| Measure KH | `k` | Full KH titration measurement |
| Measure pH | `p` | Single pH reading |
| Fill titration | `f` | Prime the titration tube with acid |
| Wash sample | `s` | Flush the sample chamber |
| Calibrate pump | `t` | Run calibration (6000 drops) |
| Start stirrer | `m` | Turn on the magnetic stirrer |
| Stop stirrer | `e` | Turn off the magnetic stirrer |
| Remove sample | `r` | Empty the sample chamber |
| Restart | `o` | Reboot the device |
| Measure voltage | `v` | Raw pH probe voltage reading |
| Motor ramp test (both) | `d` | Ramp each pump to find the safe max RPM and persist it to config |
| Motor ramp test (sample) | `ds` | Ramp the sample pump only |
| Motor ramp test (titration) | `dt` | Ramp the titration pump only |
| Clean tube | `cw` | Flush the tube with several wash cycles at max RPM |
| Precision test | `precision` | Run 3 consecutive KH measurements and report SD/range |
| Hardware diagnostics | `H` | Run full hardware diagnostic suite (~90s) |
| Calibrate pH 4 | `4` | Calibrate with pH 4 buffer |
| Calibrate pH 7 | `7` | Calibrate with pH 7 buffer |
| Calibrate pH 10 | `10` | Calibrate with pH 10 buffer |

## Calculating KH

The device supports two endpoint detection methods:

### Gran Analysis (default)

Gran analysis uses a linearization technique to find the titration equivalence point without requiring the pH to actually reach 4.5. The Gran function `F = (V_sample + V_acid) × 10^(-pH)` is plotted against acid volume; the x-intercept of the linear regression through these points gives the equivalence volume. This method is more robust to probe drift and provides quality metrics (R², confidence).

### Fixed pH Endpoint

Classic approach: interpolate the exact acid volume where pH crosses 4.5 (or configured endpoint pH).

### KH Formula

```
KH [dKH] = (V_acid / sample_vol) * 2800 * hcl_molarity * correction_factor
```

Where `V_acid` is the equivalence volume in mL (derived from drops: `V_acid = drops / cal_drops * titration_vol`).

### Measurement Validation

Each measurement is validated with:
- **Cross-validation**: Compares Gran and fixed-pH results; large discrepancies flag unreliable readings
- **R² threshold**: Gran regression must have R² > 0.95
- **Minimum data points**: At least 3 valid Gran points required
- **Start pH check**: Sample pH must exceed `min_start_ph` (default 7.5)
- **Confidence score**: Combines R², cross-validation difference, and data point count into a single quality metric

For best results, calibrate the pump (`t`) and carefully measure the dispensed volume.

## Architecture

| File | Purpose |
|------|---------|
| `src/main.cpp` | Application entry, KH measurement algorithm, MQTT routing |
| `src/web_server.cpp` | HTTP server, WebSocket dashboard, command dispatch |
| `src/ha_discovery.cpp` | Home Assistant MQTT auto-discovery |
| `src/measurement.cpp` | pH/voltage ADC (internal + ADS1115 + EZO), calibration, probe health, Gran analysis |
| `src/motors.cpp` | Stepper motor control with acceleration ramps |
| `src/config_store.cpp` | NVS persistent configuration |
| `src/scheduler.cpp` | NTP-based scheduled measurements |
| `src/mqtt_manager.cpp` | MQTT connection with LWT and exponential backoff |
| `src/wifi_manager.cpp` | Non-blocking WiFi state machine |
| `src/stirrer.cpp` | PWM stirrer motor control |
| `src/temperature.cpp` | DS18B20 temperature sensor with Nernst compensation |
| `src/hw_diagnostics.cpp` | Comprehensive hardware diagnostics (ADC noise, I2C, motors, GPIO, probe) |
| `src/tmc_driver.cpp` | TMC2209 stepper driver UART interface |
| `include/config.h` | All tuning parameters and constants |
| `include/pins.h` | GPIO pin assignments |
| `data/www/` | Web dashboard (HTML, CSS, JavaScript, Chart.js) |

## Hardware Diagnostics

The device includes a comprehensive hardware diagnostic suite accessible from the web interface under **System → Tools → Full Diagnostics**. Run it by clicking the button (~90 seconds). The results are downloadable as a JSON report (`/api/hwdiag`).

Tests performed:

- **ADC noise analysis**: Rapid sampling (500 readings) on the pH channel with histogram and time series. Multi-rate noise test across all 8 ADS1115 data rates (8–860 SPS) to characterize noise vs bandwidth tradeoffs. Baseline noise measurement on an unconnected ADS1115 channel (AIN1) to separate circuit noise from inherent ADC noise. Internal ESP32 ADC noise test always runs for comparison.
- **I2C bus health**: Config register readback verification, NAK count, conversion timing, RDY pin check, bus scan.
- **Temperature sensor**: DS18B20 consistency check (5 readings), CRC error and power-on-reset detection.
- **TMC2209 motor drivers**: UART communication test, DRV_STATUS flags (overtemp, open load, short circuit).
- **GPIO pin states**: Motor enables, DIAG pins, RDY pin — expected vs actual state.

Mechanical motor health (does each pump actually spin reliably at the chosen RPM?) is checked separately via the **Motor Ramp Test** under System → Tools, which ramps each pump from a low RPM upward and persists the discovered safe max RPM to config.
- **pH probe health**: Nernst efficiency, asymmetry, noise stats, calibration age (from cached data, no new measurement).
- **System health**: Heap usage, uptime, reset reason, flash usage, WiFi RSSI.

All tests gracefully handle missing hardware (ADS1115, TMC2209, DS18B20) — absent components are reported as `"skipped": true` in the JSON.

The noise data is designed for data-driven hardware improvements: the noise ratio (circuit noise / ADC baseline noise) quantifies how much noise the pH probe and signal conditioning board add, informing decisions about capacitors, low-pass filters, and shielding.

## ADS1115 External ADC (Optional)

The firmware supports an optional ADS1115 16-bit external ADC module connected via I2C (SDA=GPIO26, SCL=GPIO33) for higher-resolution pH measurement. The ADS1115 provides 16-bit resolution vs the ESP32's 12-bit internal ADC, resulting in lower noise and more precise readings.

- Auto-detected at boot (or select "ADS1115" in pH Sensor setting)
- Separate calibration values are stored for internal and external ADC — recalibrate pH after switching
- If configured but not detected at boot, the firmware falls back to the internal ADC automatically
- The web dashboard shows current probe mV and calibration voltages in the Probe Health section

## License

This project is licensed under the MIT License. See [LICENSE](../LICENSE) for details.

## Review branch: acquisition, evidence and freshness

Accepted KH, its original sample-pH acquisition time and completion time are saved as
one NVS observation. The latest attempt is retained separately. Manual pH readings
update the chamber display only. Retry selection remains the usable observation
closest to the prediction; both attempts remain in the evidence log. This policy
can prefer the old baseline during a real rapid change, so the UI labels the
accepted run separately from the latest diagnostic curve. Raw runs never replace
accepted control values.

An explicitly selected external pH sensor must be available. Auto detection also
fails closed if neither external sensor is available; select Internal explicitly
to use the onboard ADC. ADS gain/configuration readback must match the request;
acquisition requires at least 75% successful readings. Analog calibration stores
voltage, buffer temperature and time per point. Follow the buffer bottle's values,
allow temperature to settle, rinse between buffers, and abort to retain the previous
calibration. The Nernst correction retains the model's assumed pH-7 isopotential.
Physical accuracy still requires gravimetric pump verification and reference samples.

Home Assistant retains the established entity IDs. New diagnostic entities expose
accepted/sample timestamps, measurement age, stale KH and pH acquisition faults.
Connection availability is separate from freshness: a reconnected controller does
not re-date an old measurement. Freshness allows the largest configured schedule
gap plus 30 minutes; with no schedule it uses 24 hours. An unknown clock/time is
stale. Invalid trends publish `None` and appear unknown, rather than retaining an
obsolete numeric slope. See the [MQTT sensor specification](https://www.home-assistant.io/integrations/sensor.mqtt/).

History writes reserve 32 KiB of free space and cap each CSV at 128 KiB. Existing
evidence is not deleted to make room: a capacity or short-write fault stops that
append and raises the storage fault in the UI and HA. Export and archive evidence
before reclaiming space. KH/pH/Gran keep the existing ten-day retention and
precision the existing ninety-day retention, avoiding rewrites when no rows expire.
The storage fault is sticky until reboot so a later successful write cannot hide
lost evidence. A failed NVS save is reported as failed, not acknowledged as saved. An accepted
observation is published only after its complete record is durably saved; a failed
save leaves the previous accepted value and timestamps intact.

Filesystem upload now requires firmware supporting the schema-2 backup endpoints.
Update firmware first without uploading the filesystem when migrating an older
device. Set `KH_BACKUP_PASSWORD` to the OTA password and, if needed,
`KH_BACKUP_HOST`. The backup authenticates as `admin`, inventories all retained
files (including authoritative absence), downloads exact lengths, and holds both
operation and fault-file leases through the upload. The lease is renewed before
upload, expires after ten minutes without renewal, and is released on process
exit/reboot. Active OTA transfers pin exclusion until they return. An expired or missing lease cancels upload. Allow no more than ten
minutes between the upload precheck and completion.

For matching UI/firmware assets, use a single backed-up filesystem image after the
firmware update; individual `/api/assets` requests are atomic per file, not a
multi-file release transaction. Do not mix assets from different commits. Browser
WebSockets reject a foreign Origin; native LAN clients remain trusted. OTA and
backup endpoints require the device password. This is not an Internet-facing
control interface. A reverse proxy must preserve the public Host for Origin checks.

Builds pin ESP32 platform 6.9.0, installed library versions and the EZO commit.
`KH_WIFI_LEGACY_B=1` preserves the current 802.11b-only mode; set it to `0` in
`platformio.ini` for normal b/g/n operation. This is a build-time setting.
Run all host checks with `python3 scripts/check_repository.py`; add `--build` for
the ESP32 image and `--browser` when Playwright and a permitted browser are available.
The browser check can use `CHROMIUM_PATH`; `NODE` and `PIO` select executables.
