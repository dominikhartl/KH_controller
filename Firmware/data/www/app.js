(function() {
  'use strict';

  var MAX_SCHEDULES = 8;
  var lastProbeHealth = null;

  // --- WebSocket ---
  var ws, wsOk = false, reconnTimer, reconnDelay = 3000;
  var chartDays = 7;
  var lastMsgTime = 0;

  function connect() {
    var host = location.host;
    ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + host + '/ws');
    ws.onopen = function() {
      if (reconnTimer) { clearTimeout(reconnTimer); reconnTimer = null; }
      reconnDelay = 3000;  // Reset backoff on successful connection
      wsOk = true; stateReady = false; applyControlState();
      lastMsgTime = Date.now();
      setDot('ws', true);
      refreshHistory();
      requestHistory('precision',7,'chart');
    };
    ws.onclose = function() {
      wsOk = false;
      stateReady = false; applyControlState();
      Object.keys(pendingSaves).forEach(function(key){showConfigFeedback(configTarget(key),'Save not confirmed — disconnected.',false);});
      setDot('ws', false);
      if (!reconnTimer) {
        reconnTimer = setTimeout(connect, reconnDelay);
        reconnDelay = Math.min(reconnDelay * 2, 10000);  // Exponential backoff, max 10s (was 60s)
      }
    };
    ws.onerror = function() {
      wsOk = false;
      stateReady = false; applyControlState();
      Object.keys(pendingSaves).forEach(function(key){showConfigFeedback(configTarget(key),'Save not confirmed — disconnected.',false);});
      setDot('ws', false);
      // Force close to trigger onclose -> reconnect (onerror alone may not fire onclose)
      if (ws.readyState !== 3) ws.close();
    };
    ws.onmessage = function(e) {
      lastMsgTime = Date.now();
      var msg;
      try { msg = JSON.parse(e.data); } catch(ex) { console.error('WS JSON parse error:', ex, e.data); return; }
      try { handleMsg(msg); } catch(ex) { console.error('WS handler error:', ex); }
    };
  }

  // Receive watchdog: if no message for 15s (broadcastState fires every 2s), connection is stale
  setInterval(function() {
    if (wsOk && lastMsgTime > 0 && Date.now() - lastMsgTime > 15000) {
      console.log('WS receive watchdog: no message for 15s, reconnecting');
      wsOk = false;
      ws.close();
    }
  }, 5000);

  function send(obj) {
    if (wsOk && ws && ws.readyState === 1) {
      try { ws.send(JSON.stringify(obj)); return true; } catch (e) {}
    }
    addLogEntry('error', 'Not connected — command not sent');
    return false;
  }

  var sampleCalibrationNeedsRun = true;
  var hclDeviceValue = null;
  var deviceBusy = false, stateReady = false, activeOperation = '', pendingCommand = '', stopping = false;
  var ezoActiveState = false, ezoCalPoints = 0;
  function applyControlState() {
    var ready = wsOk && stateReady;
    document.querySelectorAll('[id^="cfg-"], [data-cmd], [data-save-config], #btn-upload-fw, .sched-mode-btn, #sched-grid input, #sched-grid button, #sched-add, #sched-interval-hours, #sched-anchor-time').forEach(function(el) {
      var cmd = el.getAttribute('data-cmd');
      var abort = cmd === 'abort';
      var prereq = ezoActiveState && ((cmd === '4' && ezoCalPoints < 1) || (cmd === '10' && ezoCalPoints < 2));
      el.disabled = !ready || (abort ? stopping : (deviceBusy || !!pendingCommand || prereq));
    });
    var banner = document.getElementById('connection-status');
    if (banner) {
      banner.hidden = ready;
      banner.textContent = wsOk ? 'Synchronizing device state… readings may be stale.' : 'Disconnected — readings are stale. Reconnecting…';
    }
    setText('command-status', stopping ? 'Stopping… waiting for device confirmation.' : pendingCommand ? 'Command sent — waiting for device confirmation.' : '');
  }
  function sendCommand(cmd) {
    if (!wsOk || !stateReady || (cmd !== 'abort' && (deviceBusy || pendingCommand))) return false;
    if(cmd==='cs' && (pendingSaves.sample_cal_revs || document.getElementById('cfg-sample_cal_revs')._uiDirty)) {showConfigFeedback(configTarget('sample_cal_revs'),'Not saved — confirm revolutions before running calibration.',false);return false;}
    if (!send({type:'cmd',cmd:cmd})) return false;
    if (cmd === 'abort') stopping = true; else pendingCommand = cmd;
    applyControlState();
    return true;
  }
  function syncOperation(d) {
    stateReady = true;
    if (d.busy !== undefined) deviceBusy = !!d.busy;
    if (d.operation !== undefined) activeOperation = d.operation;
    pendingCommand = '';
    if(deviceBusy && activeOperation==='cs')sampleCalibrationNeedsRun=true;
    if (!deviceBusy) { stopping = false; activeOperation = ''; opActive = false; scheduleBannerHide(); }
    ['btn-motor-diag-sample','btn-motor-diag-titrate'].forEach(function(id, i) {
      var b = document.getElementById(id); if (!b) return;
      var cmd = i ? 'dt' : 'ds', active = deviceBusy && activeOperation === cmd;
      b.setAttribute('data-cmd', active ? 'abort' : cmd);
      b.textContent = active ? (stopping ? 'Stopping…' : 'Abort') : (i ? 'Titration Pump' : 'Sample Pump');
      b.classList.toggle('warn', active);
      if (active) motorDiagRunning = id;
    });
    if (!deviceBusy) motorDiagRunning = null;
    var stop = document.getElementById('stop-operation');
    if (stop) stop.hidden = !deviceBusy;
    applyControlState();
  }

  // --- Event log ---
  var activityLog;
  function getActivityLog() {
    var container = document.getElementById('log-container');
    if (!activityLog && container) activityLog = KHActivityLog.mount(container, 40);
    return activityLog;
  }
  function addLogEntry(type, text, epochTs, measurement) {
    var log = getActivityLog();
    if (log) log.append({t:type, text:text,
      ts:epochTs === undefined ? Math.floor(Date.now() / 1000) : epochTs,
      measurement:measurement});
  }
  function loadLogData(entries) {
    var log = getActivityLog();
    if (log) log.replace(entries || []);
  }

  function escHtml(s) {
    var d = document.createElement('div');
    d.textContent = s;
    return d.innerHTML;
  }

  // --- Measurement phase + progress ---
  // Mirrors the server-side currentMeasPhase: 0=idle, 1=wash, 2=titrate, 3=cleanup.
  // `isMeasuring` is set as soon as `mesStart` arrives, so updateProgress can
  // route to the live-banner from the very first progress event — without
  // waiting for the next state broadcast that carries `measPhase`.
  var measPhase = 0;
  var measPct = 0;
  var isMeasuring = false;

  // Non-measurement op tracking (calibration / cleaning / precision test).
  // The label comes from the most recent `msg` broadcast.
  var lastOpMessage = '';
  var opActive = false;
  var _bannerHideTimer = null;
  // Phase weights sum to 100; sub-phase pct contributes proportionally
  var PHASE_WEIGHTS = [0, 30, 65, 5];
  var PHASE_LABELS  = ['', 'Washing', 'Titrating', 'Cleaning up'];

  function overallMeasPct() {
    if (measPhase < 1 || measPhase > 3) return 0;
    var cumulative = 0;
    for (var i = 1; i < measPhase; i++) cumulative += PHASE_WEIGHTS[i];
    return Math.round(cumulative + PHASE_WEIGHTS[measPhase] * measPct / 100);
  }

  function refreshLiveBannerProgress() {
    var label = document.getElementById('live-banner-label');
    var fill  = document.getElementById('live-banner-fill');
    var value = document.getElementById('live-banner-value');
    if (label) label.textContent = (PHASE_LABELS[measPhase] || 'Measuring') + '…';
    var overall = overallMeasPct();
    if (fill)  fill.style.width = overall + '%';
    if (value) value.textContent = measPct + '% · ' + overall + '% total';
  }

  // Render non-measurement op progress (calibration, cleaning, etc.) into
  // the same live-banner so the UX is consistent across all operations.
  function showOpProgress(pct) {
    var banner = document.getElementById('live-banner');
    if (!banner) return;
    banner.classList.add('active');
    var label = document.getElementById('live-banner-label');
    var fill  = document.getElementById('live-banner-fill');
    var clamped = Math.max(0, Math.min(100, pct));
    if (label) label.textContent = (lastOpMessage || 'Working') + '…';
    if (fill)  fill.style.width = clamped + '%';
    setText('live-banner-value', clamped + '%');
  }

  // Hide the live-banner after a brief grace period — but only if no other
  // operation has taken over by the time the timer fires.
  function scheduleBannerHide() {
    if (_bannerHideTimer) clearTimeout(_bannerHideTimer);
    _bannerHideTimer = setTimeout(function() {
      _bannerHideTimer = null;
      if (isMeasuring || opActive) return;
      var banner = document.getElementById('live-banner');
      if (!banner) return;
      banner.classList.remove('active');
      var fill = document.getElementById('live-banner-fill');
      if (fill) fill.style.width = '0';
      setText('live-banner-value', '--');
    }, 1200);
  }

  // --- Progress bar (single dispatch — always the live-banner) ---
  function updateProgress(pct) {
    // Cancel any pending hide; we're getting fresh activity.
    if (_bannerHideTimer) { clearTimeout(_bannerHideTimer); _bannerHideTimer = null; }

    if (isMeasuring) {
      // Measurement-phase rendering owns the banner content.
      measPct = pct;
      refreshLiveBannerProgress();
      return;
    }

    if (pct < 100) {
      opActive = true;
      showOpProgress(pct);
    } else {
      opActive = false;
      showOpProgress(100);  // show the final 100% briefly
      scheduleBannerHide();
    }
  }

  // --- State handling ---
  function handleMsg(d) {
    if (d.type === 'state') updateState(d);
    else if (d.type === 'mesPh') updateLivePH(d);
    else if (d.type === 'mesStart') { clearLiveChart(); setMeasuringMode(true); showLiveBanner(true, 'KH'); }
    else if (d.type === 'mesData') { loadMesData(d); }
    else if (d.type === 'history') updateHistory(d);
    else if (d.type === 'msg') {
      addLogEntry('msg', d.text, d.ts, d.measurement);
      // Use the most recent operation message as the live-banner label
      // for any non-measurement progress events that follow.
      if (d.text) lastOpMessage = d.text.replace(/[…\.]+$/, '').trim();
      checkPrecisionResult(d.text);
      if (motorDiagRunning && d.text.indexOf('Ramp:') === 0) {
        var prog = document.getElementById('motor-diag-progress');
        if (prog) prog.textContent = d.text;
      }
      if (d.text.indexOf('already running') !== -1) resetHWDiagUI();
    }
    else if (d.type === 'error') { addLogEntry('error', d.text || d.message, d.ts, d.measurement); }
    else if (d.type === 'logData') loadLogData(d.entries);
    else if (d.type === 'granData') updateGranChart(d);
    else if (d.type === 'progress') updateProgress(d.pct);
    else if (d.type === 'motorDiag') showMotorDiag(d);
    else if (d.type === 'hwDiagDone') showHWDiagDone();
    else if (d.type === 'configResult') handleConfigResult(d);
    else if (d.type === 'scheduleResult') handleScheduleResult(d);
  }

  function clearLiveChart() {
    if (liveChart) {
      liveChart.data.datasets[0].data = [];
      liveChart.update();
    }
    if (granChart) {
      granChart.data.datasets[0].data = [];
      granChart.data.datasets[1].data = [];
      granChart.update();
    }
    var info = document.getElementById('gran-info');
    if (info) { info.style.display = 'none'; info.textContent = ''; }
  }

  function loadMesData(d) {
    if (!liveChart || !d.data || d.data.length === 0) return;
    if (d.chunk === 0) {
      liveChart.data.datasets[0].data = [];
    }
    for (var i = 0; i < d.data.length; i++) {
      liveChart.data.datasets[0].data.push({x: d.data[i][0], y: d.data[i][1]});
    }
    if (d.chunk === d.total - 1) liveChart.update();
  }

  function updateState(d) {
    var wasBusy=deviceBusy;
    syncOperation(d);
    if (wasBusy && !deviceBusy) refreshHistory();
    if (d.temp_sensor !== undefined) {
      var manualTemperature = document.getElementById('manual-temperature-setting');
      if (manualTemperature) manualTemperature.hidden = d.temp_sensor === true;
    }
    // Device name and version
    if (d.deviceName) {
      // Header shows just the device name; footer carries the version.
      setText('device-title', d.deviceName);
      setText('footer-info', d.deviceName + (d.fwVersion ? ' v' + d.fwVersion : ''));
      document.title = d.deviceName;
      // Update HW diagnostics download filename
      var dlLink = document.getElementById('hw-diag-dl');
      if (dlLink) dlLink.download = d.deviceName + '_hw_diagnostics.json';
    }

    // KH gauge (only update when field present — light broadcasts omit NVS-backed values)
    if (d.kh !== undefined) {
      var khVal = (d.kh > 0) ? d.kh : 0;
      setText('val-kh', (d.kh > 0) ? d.kh.toFixed(2) : '--');
      setKhStatusPill(d.kh);
    }

    // KH slope, intercept, and trend line parameters from server
    if (d.khSlope !== undefined) {
      serverSlope = d.khSlope === null ? NaN : parseFloat(d.khSlope);
      if(d.khSlope===null){serverIntercept=NaN;serverSlopeT0=0;serverSlopeNPts=0;}
      if (d.khIntercept != null) serverIntercept = parseFloat(d.khIntercept);
      if (d.khSlopeT0 != null) serverSlopeT0 = d.khSlopeT0;
      if (d.slopeNPts != null) serverSlopeNPts = d.slopeNPts;
      var st = isNaN(serverSlope) ? '--' : (serverSlope >= 0 ? '+' : '') + serverSlope.toFixed(2);
      setText('val-kh-slope', st);
      setText('val-kh-slope-h', st);
      setKhTrendArrow(serverSlope);
      renderKHChart();      // re-render trend line on main chart
      renderHeroKhSpark();  // ...and on the hero spark
    }
    if (d.predCurve != null) {
      predCurveData = d.predCurve.map(function(p) { return [p[0], parseFloat(p[1])]; });
    }
    if (d.predPoints != null) {
      predPointsData = d.predPoints.map(function(p) { return [p[0], parseFloat(p[1])]; });
    }
    if (d.confidence != null) {
      setText('val-confidence', (d.confidence != null && !isNaN(d.confidence)) ? (d.confidence * 100).toFixed(0) + '%' : '--');
    }

    // pH (start pH from last KH measurement) — primary hero pH value
    if (d.lastStartPh !== undefined) {
      setText('val-ph', (d.lastStartPh > 0) ? d.lastStartPh.toFixed(2) : '--');
      setPhStatusPill(d.lastStartPh);
    }

    // Measured pH (latest pH reading from any source) — secondary metric
    if (d.ph !== undefined) {
      var mesPhVal = (d.ph > 0) ? d.ph : 0;
      setText('val-mesph', mesPhVal > 0 ? mesPhVal.toFixed(2) : '--');
    }

    if (d.hclVol !== undefined) {
      hclDeviceValue=d.hclVol;
      setText('val-hcl', Number.isFinite(d.hclVol) && d.hclVol >= 0 ? Math.round(d.hclVol) : '--');
      setInput('cfg-hcl_volume', d.hclVol);
      updateAlerts({hclVol:d.hclVol});
    }
    ['khTs','samplePhTs','chamberPhTs'].forEach(function(key) { if (d[key] !== undefined) freshness[key]=d[key]; });
    updateFreshness();
    updateAlerts(d);
    if(d.acceptedRunId!==undefined) setText('accepted-run','Accepted run: #'+d.acceptedRunId);
    if(d.curveRunId!==undefined) setText('curve-run','Displayed curve: #'+d.curveRunId);
    if (d.latestAttempt) {
      var attempt=d.latestAttempt;
      setText('latest-attempt', 'Latest attempt: '+attempt.status+(Number.isFinite(attempt.value) ? ' · '+attempt.value.toFixed(2)+' dKH' : '')+' · '+fmtDate(attempt.ts)+(attempt.reason ? ' · '+attempt.reason : ''));
    }
    if (wsOk && Date.now()-lastHistoryRefresh > 60000 && !deviceBusy) refreshHistory();

    // Status dots (only update when present)
    if (d.wifiOk !== undefined) setDot('wifi', d.wifiOk);
    if (d.mqttOk !== undefined) setDot('mqtt', d.mqttOk);
    if (d.ntpOk !== undefined) setDot('ntp', d.ntpOk);
    if (d.wifiOk !== undefined || d.mqttOk !== undefined) updateNetworkStatus(d);

    // Measuring state sync — shows/hides Abort button for all clients
    if (d.measuring != null) {
      setMeasuringMode(!!d.measuring);
      applyControlState();
      if (!!d.measuring) showLiveBanner(true, 'KH');
      else showLiveBanner(false);
    }

    // Phase tracker drives the live-banner progress display
    if (d.measPhase != null && d.measPhase !== measPhase) {
      measPhase = d.measPhase;
      if (measPhase === 0) {
        // Measurement ended — reset sub-progress
        measPct = 0;
      } else {
        // Phase boundary — reset sub-pct (each phase starts at 0%)
        measPct = 0;
        refreshLiveBannerProgress();
      }
    }

    // Status bar
    if (d.temp_sensor !== undefined) {
      var wt = (d.temp_sensor && d.water_temp != null) ? d.water_temp.toFixed(1) + ' \u00B0C' : '--';
      setText('meas-temp-info', wt + ' water');
    }
    if (d.rssi !== undefined) setText('rssi', d.rssi || '--');
    if (d.uptime !== undefined) setText('uptime', fmtUptime(d.uptime || 0));

    if (d.temperature_state !== undefined) {
      var source = d.temp_sensor ? 'Temperature sensor: ' + d.temperature_state :
        'Temperature unavailable — using ' + d.temperature_fallback_c + '°C configured fallback';
      setText('recovery-status', source + (d.temperature_age_s >= 0 ? ' · Last good reading ' + d.temperature_age_s + ' s ago' : '') +
        (d.recovery_active ? ' · Checking pump recovery' : ''));
    }
    if (d.last_fault !== undefined) {
      var faultEl = document.getElementById('fault-status');
      if (faultEl) { faultEl.hidden = !d.last_fault; faultEl.textContent =
        (d.motor_fault || d.measurement_failed ? 'Active problem: ' : 'Last error: ') + d.last_fault; }
    }
    // Last crash info (persistent until clean boot)
    if (d.lastCrash !== undefined) {
      var crashEl = document.getElementById('last-crash');
      if (crashEl) {
        if (d.lastCrash) { crashEl.textContent = 'Previous reset context: ' + d.lastCrash; crashEl.style.display = 'block'; }
        else { crashEl.style.display = 'none'; }
      }
    }

    // Next measurement (server sends formatted string)
    if (d.nextMeas) {
      setText('next-meas', d.nextMeas);
      setText('next-meas-setup', d.nextMeas);
    }

    // Config values
    if (d.config) {
      setInput('cfg-sample_driver_mode', d.config.sample_driver_mode);
      setInput('cfg-titrate_driver_mode', d.config.titrate_driver_mode);
      setInput('cfg-device_name', d.config.device_name);
      setInput('cfg-correction_factor', d.config.correction_factor);
      setInput('cfg-hcl_molarity', d.config.hcl_molarity);
      setInput('cfg-cal_drops', d.config.cal_drops / 100);
      if (_initCalDropsRevs === null) _initCalDropsRevs = d.config.cal_drops / 100;
      if(d.config.sample_cal_revs!==undefined){
        if(_initSampleCalRevs!==null && d.config.sample_cal_revs!==_initSampleCalRevs && configTarget('sample_cal_vol')._uiDirty)sampleCalibrationNeedsRun=true;
        _initSampleCalRevs=d.config.sample_cal_revs;
      }
      if(d.config.pending_sample_revs!==undefined)sampleCalibrationNeedsRun=!(d.config.pending_sample_revs>0) || (deviceBusy && activeOperation==='cs');
      setInput('cfg-sample_cal_revs', d.config.sample_cal_revs);
      setInput('cfg-fast_ph', d.config.fast_ph);
      setInput('cfg-endpoint_method', d.config.endpoint_method);
      setInput('cfg-min_start_ph', d.config.min_start_ph);
      setInput('cfg-stab_timeout', d.config.stab_timeout);
      setInput('cfg-mix_delay', d.config.mix_delay);
      setInput('cfg-gran_min_r2', d.config.gran_min_r2);
      setInput('cfg-gran_readings', d.config.gran_readings);
      setInput('cfg-drop_ul', d.config.drop_ul);
      setInput('cfg-gran_burst_rpm', d.config.gran_burst_rpm);
      setInput('cfg-gran_burst_accel', d.config.gran_burst_accel);
      setInput('cfg-fast_phase_rpm', d.config.fast_phase_rpm);
      setInput('cfg-sample_pump_rpm', d.config.sample_pump_rpm);
      setText('sample-cal-current', d.config.sample_cal_vol > 0 ? '(current: ' + d.config.sample_cal_vol.toFixed(2) + ' mL)' : '');
      setText('titration-cal-current', d.config.pending_titration_units > 0 ? 'Pending replay: ' + (d.config.pending_titration_units / 100) + ' revs — submit measured volume to apply' : (d.config.titration_vol > 0 ? '(current: ' + d.config.titration_vol.toFixed(2) + ' mL)' : ''));
      setInput('cfg-fill_brst_n', d.config.fill_brst_n);
      setInput('cfg-fill_pls_n', d.config.fill_pls_n);
      setText('measurement-setup-summary', 'Sample: ' + (d.config.sample_cal_vol || '—') + ' mL · Sensor: ' + (d.config.ph_sensor_name || 'Unknown'));
      setText('calculated-acid-limit', Number.isFinite(d.config.max_acid_ml) ? d.config.max_acid_ml.toFixed(2) + ' mL' : 'Invalid calibration');
      setInput('cfg-fast_step_ul', d.config.fast_step_ul);
      setInput('cfg-meas_temp_c', d.config.meas_temp_c);
      setInput('cfg-buf_ph4', d.config.buf_ph4);
      setInput('cfg-buf_ph7', d.config.buf_ph7);
      setInput('cfg-buf_ph10', d.config.buf_ph10);
      setInput('cfg-slope_hours', d.config.slope_hours);
      setInput('cfg-num_washes', d.config.num_washes);
      setInput('cfg-scavenge', d.config.scavenge);
      setInput('cfg-mqtt_server', d.config.mqtt_server);
      setInput('cfg-mqtt_port', d.config.mqtt_port);
      setInput('cfg-mqtt_user', d.config.mqtt_user);
      setInput('cfg-mqtt_pass', d.config.mqtt_pass);
      if (d.config.ph_sensor != null) {
        var phSel = document.getElementById('cfg-ph_sensor');
        setInput('cfg-ph_sensor',d.config.ph_sensor);
      }
      updateEZOUI(d.config);

      // Sample pump calibration info
      var calInfo = document.getElementById('sample-cal-info');
      if (calInfo && d.config.sample_cal_revs_per_ml) {
        calInfo.textContent = 'Cal factor: ' + d.config.sample_cal_revs_per_ml.toFixed(2) + ' revs/mL';
      }

      // Titration pump calibration info
      var titCalInfo = document.getElementById('titration-cal-info');
      if (titCalInfo && d.config.cal_drops && d.config.titration_vol > 0) {
        titCalInfo.textContent = 'Cal factor: ' + ((d.config.cal_drops / 100) / d.config.titration_vol).toFixed(2) + ' revs/mL';
      }

      // Pump calibration age badges
      var sampAge = document.getElementById('sample-cal-age');
      if (sampAge && d.config.sample_cal_age != null) {
        sampAge.textContent = d.config.sample_cal_age < 0 ? '(never calibrated)' : '(' + d.config.sample_cal_age + 'd ago)';
      }
      var titAge = document.getElementById('titration-cal-age');
      if (titAge && d.config.titration_cal_age != null) {
        titAge.textContent = d.config.titration_cal_age < 0 ? '(never calibrated)' : '(' + d.config.titration_cal_age + 'd ago)';
      }


    }

    // Schedule
    if (d.schedule) updateScheduleInputs(d.schedule);

    // Schedule mode
    if (!scheduleDirty && d.schedMode !== undefined) {
      currentSchedMode = d.schedMode;
      setSchedModeUI(currentSchedMode);
    }
    if (!scheduleDirty && d.intervalHours !== undefined) {
      currentIntervalHours = d.intervalHours;
      var sel = document.getElementById('sched-interval-hours');
      if (sel && document.activeElement !== sel) sel.value = d.intervalHours;
    }
    if (!scheduleDirty && d.anchorTime !== undefined) {
      currentAnchorTime = d.anchorTime;
      var anchInp = document.getElementById('sched-anchor-time');
      if (anchInp && document.activeElement !== anchInp) anchInp.value = minsToTime(d.anchorTime);
    }
    updateIntervalPreview();
    if (d.config && d.config.timezone) setText('schedule-timezone','Device timezone: '+d.config.timezone);

    // Probe health
    if (d.probe) updateProbeHealth(d.probe);
    applyControlState();
  }

  function effClass(v, ezo) {
    if (ezo) return (v >= 92 && v <= 103) ? 'good' : (v >= 85 && v <= 110) ? 'fair' : 'replace';
    return (v >= 95) ? 'good' : (v >= 85) ? 'fair' : 'replace';
  }

  function updateProbeHealth(p) {
    lastProbeHealth = p;
    var isEzo = !!p.ezo;

    // Toggle analog-only / ezo-only items
    document.querySelectorAll('.probe-grid .analog-only').forEach(function(el) { el.style.display = isEzo ? 'none' : ''; });
    document.querySelectorAll('.probe-grid .ezo-only').forEach(function(el) { el.style.display = isEzo ? '' : 'none'; });

    // Hide noise chart when EZO (no ADC noise data)
    var noiseChartContainer = document.getElementById('chart-noise');
    if (noiseChartContainer) noiseChartContainer.parentElement.style.display = isEzo ? 'none' : '';

    var healthEl = document.getElementById('probe-health');
    if (healthEl) {
      var h = p.health || '--';
      var cls = (h === 'Good') ? 'good' : (h === 'Fair') ? 'fair' : (h === 'Replace') ? 'replace' : '';
      healthEl.innerHTML = '<span class="health-dot ' + cls + '"></span>' + h;
    }
    // Header probe indicator
    var probeInd = document.getElementById('ind-probe');
    if (probeInd) {
      var h = p.health || '';
      probeInd.setAttribute('aria-label','Probe health: '+(p.health||'unknown'));
      probeInd.className = 'si' + ((h === 'Good') ? ' on' : (h === 'Fair') ? ' warn' : (h === 'Replace') ? ' err' : '');
    }
    // System tab probe overview cell
    var probeStat = document.getElementById('sys-stat-probe');
    if (probeStat) {
      var h2 = p.health || '--';
      var sCls = (h2 === 'Good') ? 'ok' : (h2 === 'Fair') ? 'warn' : (h2 === 'Replace') ? 'alert' : '';
      probeStat.className = 'ss-state' + (sCls ? ' ' + sCls : '');
      var stText = probeStat.querySelector('span:last-child');
      if (stText) stText.textContent = h2;
    }
    // Surface probe-related issues in alerts strip
    updateAlerts({ probeHealth: p.health, calAge: p.calAge });

    // Acid slope
    var acidEl = document.getElementById('probe-acid-eff');
    if (acidEl && p.acidEff != null) {
      var av = isNaN(p.acidEff) ? '--' : p.acidEff.toFixed(1);
      acidEl.innerHTML = '<span class="health-dot ' + (isNaN(p.acidEff) ? '' : effClass(p.acidEff, isEzo)) + '"></span>' + av + ' <small>%</small>';
    }

    // Base/alkaline slope
    var alkEl = document.getElementById('probe-alk-eff');
    if (alkEl && p.alkEff != null) {
      var bv = isNaN(p.alkEff) ? '--' : p.alkEff.toFixed(1);
      alkEl.innerHTML = '<span class="health-dot ' + (isNaN(p.alkEff) ? '' : effClass(p.alkEff, isEzo)) + '"></span>' + bv + ' <small>%</small>';
    }

    // EZO cal points
    if (isEzo) {
      var cpEl = document.getElementById('probe-cal-pts');
      if (cpEl) cpEl.textContent = (p.calPoints != null) ? p.calPoints : '--';
    }

    var asymEl = document.getElementById('probe-asymmetry');
    if (asymEl && p.asymmetry != null) {
      var aVal = isNaN(p.asymmetry) ? '--' : p.asymmetry.toFixed(1);
      var aCls = (p.asymmetry < 15) ? 'good' : (p.asymmetry < 25) ? 'fair' : 'replace';
      asymEl.innerHTML = '<span class="health-dot ' + (isNaN(p.asymmetry) ? '' : aCls) + '"></span>' + aVal + ' <small>%</small>';
    }
    // Noise — use last gran history entry (same source as noise chart)
    var noiseEl = document.getElementById('probe-noise');
    if (noiseEl) {
      var nv = NaN;
      if (granHistoryData && granHistoryData.length > 0) {
        for (var i = granHistoryData.length - 1; i >= 0; i--) {
          if (granHistoryData[i][7] > 0) { nv = granHistoryData[i][7]; break; }
        }
      }
      if (isNaN(nv) || nv <= 0) {
        noiseEl.innerHTML = '<span class="health-dot"></span>--';
      } else {
        var nCls = (nv < 5) ? 'good' : (nv < 8) ? 'fair' : 'replace';
        noiseEl.innerHTML = '<span class="health-dot ' + nCls + '"></span>' + nv.toFixed(1) + ' <small>mV</small>';
      }
    }

    var calEl = document.getElementById('probe-cal-age');
    if (calEl && p.calAge != null) {
      if (p.calAge < 0) {
        calEl.textContent = 'Never';
      } else {
        calEl.innerHTML = p.calAge + ' <small>days</small>';
      }
    }

    var mvEl = document.getElementById('probe-mv');
    if (mvEl && p.mV != null) {
      mvEl.innerHTML = (isNaN(p.mV) || p.mV === 0) ? '--' : p.mV.toFixed(1) + ' <small>mV</small>';
    }

    var calVEl = document.getElementById('probe-cal-v');
    if (calVEl && p.v4 != null) {
      var fmt = function(v) { return (isNaN(v) || v === 0) ? '--' : v.toFixed(0); };
      calVEl.innerHTML = fmt(p.v4) + ' / ' + fmt(p.v7) + ' / ' + fmt(p.v10) + ' <small>mV</small>';
    }

    // Relative slope/reference drift; no unsupported hardware-health threshold.

    // pH calibration mV per column
    var fmv = function(v) { return (isNaN(v) || v === 0) ? '--' : v.toFixed(0) + ' mV'; };
    var mv4 = document.getElementById('cal-mv-4');
    var mv7 = document.getElementById('cal-mv-7');
    var mv10 = document.getElementById('cal-mv-10');
    if (mv4 && p.v4 != null) mv4.textContent = fmv(p.v4);
    if (mv7 && p.v7 != null) mv7.textContent = fmv(p.v7);
    if (mv10 && p.v10 != null) mv10.textContent = fmv(p.v10);

    // pH calibration age badge
    var phAge = document.getElementById('ph-cal-age');
    if (phAge && p.calAge != null) {
      phAge.textContent = p.calAge < 0 ? '(never calibrated)' : '(' + p.calAge + 'd ago)';
    }
    // Mirror cal age into the Calibration accordion summary
    var calMeta = document.getElementById('cal-acc-meta');
    if (calMeta && p.calAge != null) {
      calMeta.textContent = p.calAge < 0 ? 'never calibrated' : 'pH cal: ' + p.calAge + 'd ago';
    }

    // Asymmetry trend chart (over calibrations)
    if (effChart && p.effHist && p.effHist.length > 0) {
      effChart.data.datasets[0].data = p.effHist.map(function(e) { return {x: e[0], y: e[1]}; });
      var lastAsym = p.effHist[p.effHist.length - 1][1];
      var asymColor = (lastAsym < 15) ? '#30d158' : (lastAsym < 25) ? '#ff9f0a' : '#ff453a';
      effChart.data.datasets[0].borderColor = asymColor;
      effChart.data.datasets[0].pointBackgroundColor = asymColor;
      effChart.options.scales.x.min = p.effHist[0][0];
      effChart.options.scales.x.max = p.effHist[p.effHist.length - 1][0];
      effChart.update();
    }

    // Noise trend chart (from gran history data)
    renderNoiseTrend();
  }

  function updateEZOUI(cfg) {
    var badge = document.getElementById('ph-sensor-badge');
    if (badge && cfg.ph_sensor_name) badge.textContent = cfg.ph_sensor_name;

    var ezoInfo = document.getElementById('ezo-cal-info');
    var ezoActive = cfg.ezo_active;
    if (ezoInfo) ezoInfo.style.display = ezoActive ? '' : 'none';

    if (ezoActive) {
      var pts = document.getElementById('ezo-cal-pts');
      if (pts) pts.textContent = cfg.ezo_cal_points || 0;
      var acid = document.getElementById('ezo-acid-slope');
      if (acid) acid.textContent = isNaN(cfg.ezo_acid_slope) ? '--' : cfg.ezo_acid_slope.toFixed(1);
      var base = document.getElementById('ezo-base-slope');
      if (base) base.textContent = isNaN(cfg.ezo_base_slope) ? '--' : cfg.ezo_base_slope.toFixed(1);
    }

    // Hide cal mV values when EZO active (no voltage data)
    var calMvEls = document.querySelectorAll('.cal-mv');
    calMvEls.forEach(function(el) { el.style.display = ezoActive ? 'none' : ''; });

    ezoActiveState = !!ezoActive;
    ezoCalPoints = cfg.ezo_cal_points || 0;
    applyControlState();
  }

  function renderNoiseTrend() {
    if (!noiseChart) return;
    if (!granHistoryData || granHistoryData.length < 1) return;
    var data = [];
    for (var i = 0; i < granHistoryData.length; i++) {
      var nv = granHistoryData[i][7];
      if (nv > 0) data.push([granHistoryData[i][0], nv]);
    }
    if (data.length === 0) return;
    noiseChart.data.datasets[0].data = data.map(function(e) { return {x: e[0], y: e[1]}; });
    var last = data[data.length - 1][1];
    var nColor = (last < 5) ? '#30d158' : (last < 8) ? '#ff9f0a' : '#ff453a';
    noiseChart.data.datasets[0].borderColor = nColor;
    noiseChart.data.datasets[0].pointBackgroundColor = nColor;
    noiseChart.options.scales.x.min = data[0][0];
    noiseChart.options.scales.x.max = data[data.length - 1][0];
    noiseChart.update();
  }

  function updateLivePH(d) {
    var mesPhVal = (d.ph > 0) ? d.ph : 0;
    setText('val-mesph', mesPhVal > 0 ? mesPhVal.toFixed(2) : '--');
    // The live-banner shows phase progress during a measurement (refreshLiveBannerProgress
    // owns lb-value); only fall back to pH text outside of an active measurement.
    if (measPhase === 0) {
      setText('live-banner-value', mesPhVal > 0 ? 'pH ' + mesPhVal.toFixed(2) : '--');
    }

    if (liveChart) {
      liveChart.data.datasets[0].data.push({x: d.ml, y: d.ph});
      liveChart.update('none');
    }
  }

  function updateGranChart(d) {
    if (!granChart) return;
    if (!d.points || d.points.length === 0) {
      for (var c = 0; c < 5; c++) granChart.data.datasets[c].data = [];
      granChart.update();
      return;
    }

    // Scatter points
    var pts = d.points.map(function(p) { return { x: p[0], y: p[1] }; });
    granChart.data.datasets[0].data = pts;

    // Fit line from firmware's weighted regression — extend across full data range
    if (d.slope !== undefined && d.intercept !== undefined) {
      var xMin = Math.min.apply(null, pts.map(function(p) { return p.x; }));
      var xMax = Math.max.apply(null, pts.map(function(p) { return p.x; }));
      var xStart = d.eqML > 0 ? Math.min(d.eqML, xMin) : xMin;
      granChart.data.datasets[1].data = [
        { x: xStart, y: d.slope * xStart + d.intercept },
        { x: xMax, y: d.slope * xMax + d.intercept }
      ];
    } else {
      granChart.data.datasets[1].data = [];
    }

    // Equivalence point marker (red X at F=0)
    granChart.data.datasets[4].data = (d.eqML > 0) ? [{x: d.eqML, y: 0}] : [];

    // Window boundary vertical lines
    if (d.winLowML > 0 && d.winHighML > 0) {
      var yMax = Math.max.apply(null, pts.map(function(p) { return p.y; }));
      granChart.data.datasets[2].data = [{x: d.winLowML, y: 0}, {x: d.winLowML, y: yMax}];
      granChart.data.datasets[3].data = [{x: d.winHighML, y: 0}, {x: d.winHighML, y: yMax}];
    } else {
      granChart.data.datasets[2].data = [];
      granChart.data.datasets[3].data = [];
    }

    granChart.update();

    // Update info text
    var info = document.getElementById('gran-info');
    if (info) {
      var method = d.used ? 'Gran' : 'Interpolation';
      var r2Text = d.r2 > 0 ? d.r2.toFixed(5) : '--';
      var txt = 'R\u00b2 = ' + r2Text + '  \u2502  Method: ' + method;
      if (d.eqML > 0) txt += '  \u2502  Eq: ' + d.eqML.toFixed(2) + ' mL';
      if (d.winLowML > 0 && d.winHighML > 0)
        txt += '  \u2502  Window: ' + d.winLowML.toFixed(2) + '-' + d.winHighML.toFixed(2) + ' mL';
      info.textContent = txt;
      info.style.display = '';
    }

  }

  var historySequence = 0, historyRequests = {}, historyLoading = {}, historyErrors = {}, freshness = {}, lastHistoryRefresh = 0;
  function requestHistory(sensor, days, purpose) {
    var key = (purpose || 'chart') + '-' + sensor, id = ++historySequence;
    historyRequests[key] = id;
    historyLoading[key] = true;
    delete historyErrors[key];
    send({type:'getHistory',sensor:sensor,days:days || 7,purpose:purpose || 'chart',requestId:id});
    updateHistoryStatus();
  }
  function refreshHistory() {
    if (!wsOk) return;
    ['kh','ph'].forEach(function(sensor) { requestHistory(sensor,7,'spark'); });
    ['kh','ph','gran'].forEach(function(sensor) { requestHistory(sensor,chartDays,'chart'); });
    lastHistoryRefresh = Date.now();
  }
  function updateHistoryStatus() {
    var tab = document.querySelector('.seg .tab.active'), mode = tab ? tab.dataset.tab : 'kh';
    var data = mode === 'kh' ? khHistoryData : mode === 'ph' ? phHistoryData : granHistoryData;
    setText('history-status', !wsOk ? 'Disconnected — showing retained chart data.' : historyErrors['chart-'+mode] ? historyErrors['chart-'+mode]+' — change range to retry.' : mode === 'live' ? (isMeasuring ? 'Live measurement' : 'Last available titration curve') : historyLoading['chart-'+mode] ? 'Loading selected range…' : data && data.length ? '' : 'No data in this range.');
  }
  function updateFreshness() {
    [['kh-meta','khTs','Last accepted KH'],['ph-meta','samplePhTs','Sample at KH test'],['chamber-meta','chamberPhTs','Chamber reading']].forEach(function(item) {
      var ts = freshness[item[1]], el = document.getElementById(item[0]); if (!el) return;
      el.textContent = item[2] + ': ' + (ts >= 946684800 ? fmtDate(ts)+' · '+fmtAgo(Math.max(0,Math.floor(Date.now()/1000-ts))) : 'time unavailable');
      el.title = ts >= 946684800 ? new Date(ts*1000).toLocaleString() : 'Measurement time unavailable';
    });
  }
  function updateHistory(d) {
    if (!d.sensor) return;
    var sparkKey = 'spark-' + d.sensor, chartKey = 'chart-' + d.sensor;
    var spark = d.requestId === historyRequests[sparkKey];
    var chart = d.requestId === historyRequests[chartKey];
    if (!spark && !chart) return; // Never apply an older range or unknown response.
    historyLoading[spark ? sparkKey : chartKey] = false;
    if(d.error){historyErrors[spark ? sparkKey : chartKey]=d.error;updateHistoryStatus();return;}
    if(!d.data)return;
    delete historyErrors[spark ? sparkKey : chartKey];
    if (spark) {
      if (d.sensor === 'kh') { sparkKhData = d.data; renderHeroKhSpark(); }
      if (d.sensor === 'ph') { sparkPhData = d.data; renderHeroPhSpark(); }
      return;
    }
    if (d.sensor === 'gran') { granHistoryData=d.data; updateGranHistChart(); renderKHChart(); renderNoiseTrend(); if(lastProbeHealth) updateProbeHealth(lastProbeHealth); }
    if (d.sensor === 'precision') renderPrecisionHistory(d.data);
    if (d.sensor === 'kh') { khHistoryData=d.data; renderKHChart(); }
    if (d.sensor === 'ph') {
      phHistoryData=d.data;
      if (phChart) {
        phChart.data.datasets[0].data=d.data.map(function(p){return {x:p[0],y:p[1]};});
        phChart.options.scales.x.min=d.data.length ? d.data[0][0] : undefined;
        phChart.options.scales.x.max=d.data.length ? d.data[d.data.length-1][0] : undefined;
        phChart.update();
      }
    }
    updateHistoryStatus();
  }

  function renderKHChart() {
    if (!khChart) return;
    var data = khHistoryData || [];
    if (!data || data.length === 0) {
      khChart.data.labels = [];
      khChart.data.datasets[0].data = [];
      khChart.data.datasets[1].data = [];
      khChart.data.datasets[2].data = [];
      khChart.data.datasets[3].data = [];
      khChart.data.datasets[4].data = [];
      delete khChart.options.scales.y.min; delete khChart.options.scales.y.max;
      khChart.update();
      return;
    }
    // Dataset 0: scatter points
    khChart.data.datasets[0].data = data.map(function(p) { return {x: p[0], y: p[1]}; });

    // Dataset 1: Bidirectional EMA smooth line (adaptive half-life, time-aware)
    var hlInp = document.getElementById('ui-smooth-halflife');
    var hlVal = hlInp ? parseFloat(hlInp.value) : 0;
    var spanH = (data[data.length - 1][0] - data[0][0]) / 3600;
    var halfLife = (hlVal > 0) ? hlVal : Math.max(2, Math.min(24, spanH / 8));
    var fwd = [data[0][1]];
    for (var i = 1; i < data.length; i++) {
      var dtH = (data[i][0] - data[i-1][0]) / 3600;
      var alpha = 1 - Math.pow(0.5, dtH / halfLife);
      fwd.push(alpha * data[i][1] + (1 - alpha) * fwd[i-1]);
    }
    var bwd = new Array(data.length);
    bwd[data.length - 1] = data[data.length - 1][1];
    for (var i = data.length - 2; i >= 0; i--) {
      var dtH = (data[i+1][0] - data[i][0]) / 3600;
      var alpha = 1 - Math.pow(0.5, dtH / halfLife);
      bwd[i] = alpha * data[i][1] + (1 - alpha) * bwd[i+1];
    }
    var smooth = [];
    for (var i = 0; i < data.length; i++) {
      smooth.push({x: data[i][0], y: Math.round((fwd[i] + bwd[i]) / 2 * 1000) / 1000});
    }
    khChart.data.datasets[1].data = smooth;

    // Per-point score coloring on Dataset 0 (when Score checkbox is checked)
    var showScore = document.getElementById('kh-show-score');
    if (showScore && showScore.checked && granHistoryData) {
      var confByTs = {};
      for (var i = 0; i < granHistoryData.length; i++) confByTs[granHistoryData[i][0]] = granHistoryData[i][9];
      var ptBg = [];
      var ptBorder = [];
      for (var i = 0; i < data.length; i++) {
        var v = confByTs[data[i][0]];
        if (v != null) {
          ptBg.push(v < 0.8 ? '#ff3b30' : '#30d158');
          ptBorder.push(v < 0.8 ? '#ff3b30' : '#30d158');
        } else {
          ptBg.push('#0a84ff');
          ptBorder.push('#0a84ff');
        }
      }
      khChart.data.datasets[0].pointBackgroundColor = ptBg;
      khChart.data.datasets[0].pointBorderColor = ptBorder;
    } else {
      khChart.data.datasets[0].pointBackgroundColor = '#0a84ff';
      khChart.data.datasets[0].pointBorderColor = '#0a84ff';
    }

    // Dataset 2: trend line from server regression (slope, intercept, day0)
    // Uses exactly the same slope the device reports — guaranteed match, no knee.
    var slopeHoursEl = document.getElementById('cfg-slope_hours');
    var slopeHours = slopeHoursEl ? (parseInt(slopeHoursEl.value) || 72) : 72;
    var now = data[data.length - 1][0];
    var cutoff = now - slopeHours * 3600;
    var trendOk = false;
    if (!isNaN(serverSlope) && !isNaN(serverIntercept) && serverSlopeT0 > 0) {
      // Find first and last data points within the slope window
      var firstIdx = -1, lastIdx = -1;
      for (var i = 0; i < data.length; i++) {
        if (data[i][0] >= cutoff) {
          if (firstIdx < 0) firstIdx = i;
          lastIdx = i;
        }
      }
      if (firstIdx >= 0 && lastIdx > firstIdx) {
        // 2-point straight line using {x,y} points
        var xFirst = (data[firstIdx][0] - serverSlopeT0) / 86400;
        var xLast = (data[lastIdx][0] - serverSlopeT0) / 86400;
        khChart.data.datasets[2].data = [
          {x: data[firstIdx][0], y: serverSlope * xFirst + serverIntercept},
          {x: data[lastIdx][0], y: serverSlope * xLast + serverIntercept}
        ];
        trendOk = true;
      }
    }
    if (!trendOk) {
      khChart.data.datasets[2].data = [];
    }

    // Dataset 3+4: prediction forecast curve + scheduled measurement points
    if (predCurveData.length > 0) {
      khChart.data.datasets[3].data = predCurveData.map(function(p) { return {x: p[0], y: p[1]}; });
    } else {
      khChart.data.datasets[3].data = [];
    }
    if (predPointsData.length > 0) {
      khChart.data.datasets[4].data = predPointsData.map(function(p) { return {x: p[0], y: p[1]}; });
    } else {
      khChart.data.datasets[4].data = [];
    }

    // Enforce minimum 1.5 dKH span on y-axis (include forecast points)
    var vals = khChart.data.datasets[0].data.map(function(p) { return p.y; }).filter(function(v) { return v != null; });
    var forecastVals = khChart.data.datasets[4].data.map(function(p) { return p.y; }).filter(function(v) { return v != null; });
    vals = vals.concat(forecastVals);
    if (vals.length > 0) {
      var mn = Math.min.apply(null, vals);
      var mx = Math.max.apply(null, vals);
      if (mx - mn < 1.5) {
        var mid = (mn + mx) / 2;
        khChart.options.scales.y.min = mid - 0.75;
        khChart.options.scales.y.max = mid + 0.75;
      } else {
        delete khChart.options.scales.y.min;
        delete khChart.options.scales.y.max;
      }
    }
    khChart.options.scales.x.min = data[0][0];
    var xMax = data[data.length - 1][0];
    if (predCurveData.length > 0) xMax = Math.max(xMax, predCurveData[predCurveData.length - 1][0]);
    khChart.options.scales.x.max = xMax;
    khChart.update();
  }

  function updateGranHistChart() {
    if (!granHistChart || !granHistoryData || granHistoryData.length === 0) return;
    // data: [[ts, r2, eqML, endpointPH, method, khGran, khEndpoint, noiseMv, reversals, conf, khCI], ...]
    granHistChart.data.datasets[0].data = granHistoryData.map(function(p) { return {x: p[0], y: p[1]}; }); // R2
    granHistChart.data.datasets[1].data = granHistoryData.map(function(p) { return {x: p[0], y: p[3]}; }); // endpointPH
    // Color interpolation points red
    var r2Colors = granHistoryData.map(function(p) { return p[4] === 1 ? '#0a84ff' : '#ff453a'; });
    var phColors = granHistoryData.map(function(p) { return p[4] === 1 ? '#ff9f0a' : '#ff453a'; });
    granHistChart.data.datasets[0].pointBackgroundColor = r2Colors;
    granHistChart.data.datasets[1].pointBackgroundColor = phColors;
    granHistChart.options.scales.x.min = granHistoryData[0][0];
    granHistChart.options.scales.x.max = granHistoryData[granHistoryData.length - 1][0];
    granHistChart.update();
  }

  // --- Charts ---
  var khChart, phChart, liveChart, granChart, granHistChart, effChart, noiseChart, precisionChart;
  var sparkKhChart, sparkPhChart;     // hero-card mini charts
  var phHistoryData = null;            // last fetched pH history (matches chart range)
  var sparkKhData = null;              // dedicated 7-day window for hero KH spark
  var sparkPhData = null;              // dedicated 7-day window for hero pH spark
  var sparkFetchPending = { kh: false, ph: false };
  var serverSlope = NaN, serverIntercept = NaN, serverSlopeT0 = 0, serverSlopeNPts = 0;
  var predCurveData = [];    // prediction curve [[ts, kh], ...]
  var predPointsData = [];   // predicted measurement points [[ts, kh], ...]
  var khHistoryData = null;  // raw kh history [[ts, val], ...]
  var granHistoryData = null; // raw gran history [[ts, r2, eqML, eph, mth, khG, khE, noiseMv, reversals, conf, khCI], ...]
  // Time-proportional X-axis: uses linear scale with Unix timestamps (seconds)
  // Returns a fresh object each call so charts don't share scale state
  function timeXScale() {
    return {
      type: 'linear',
      offset: false,
      ticks: { color: '#8e8e93', maxTicksLimit: 6, font: { size: 10 },
        callback: function(val) { return fmtDate(val); }
      },
      grid: { color: '#38383a' }
    };
  }
  var chartOpts = {
    responsive: true,
    maintainAspectRatio: false,
    animation: false,
    plugins: { legend: { display: false }, tooltip: { callbacks: { title: function(items) { if (!items.length) return ''; return fmtDate(items[0].parsed.x); } } } },
    scales: {
      x: timeXScale(),
      y: { ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } }
    }
  };

  function initCharts() {
    khChart = new Chart(document.getElementById('chart-kh'), {
      type: 'scatter',
      data: { datasets: [
        { label: 'KH', data: [], backgroundColor: '#0a84ff', borderColor: '#0a84ff', borderWidth: 0, pointRadius: 3, pointBackgroundColor: '#0a84ff', pointBorderColor: '#0a84ff', showLine: false, yAxisID: 'y', order: 1 },
        { label: 'Smooth', data: [], borderColor: '#0a84ff', borderWidth: 3, pointRadius: 0, showLine: true, cubicInterpolationMode: 'monotone', tension: 0.4, yAxisID: 'y', order: 2 },
        { label: 'Trend', data: [], borderColor: 'rgba(255,159,10,0.6)', borderWidth: 2, borderDash: [6,3], pointRadius: 0, showLine: true, tension: 0, spanGaps: true, yAxisID: 'y', order: 0 },
        { label: 'Forecast', data: [], borderColor: 'rgba(10,132,255,0.35)', borderWidth: 2, borderDash: [4,4], pointRadius: 0, showLine: true, cubicInterpolationMode: 'monotone', tension: 0.4, yAxisID: 'y', order: 2 },
        { label: 'ForecastPts', data: [], backgroundColor: 'rgba(10,132,255,0.3)', borderColor: 'rgba(10,132,255,0.3)', borderWidth: 0, pointRadius: 4, showLine: false, yAxisID: 'y', order: 1 },
      ] },
      options: {
        responsive: true, maintainAspectRatio: false, animation: false,
        plugins: { legend: { display: false }, tooltip: { callbacks: { title: function(items) { if (!items.length) return ''; return fmtDate(items[0].parsed.x); } } } },
        scales: {
          x: timeXScale(),
          y: { ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } }
        }
      }
    });
    phChart = new Chart(document.getElementById('chart-ph'), {
      type: 'scatter',
      data: { datasets: [{ data: [], borderColor: '#30d158', borderWidth: 2, pointRadius: 3, pointBackgroundColor: '#30d158', showLine: true, cubicInterpolationMode: 'monotone', tension: 0.4 }] },
      options: chartOpts
    });
    liveChart = new Chart(document.getElementById('chart-live'), {
      type: 'scatter',
      data: { datasets: [{ data: [], showLine: true, borderColor: '#ff9f0a', borderWidth: 2, pointRadius: 0, tension: 0 }] },
      options: {
        responsive: true, maintainAspectRatio: false, animation: false,
        plugins: { legend: { display: false } },
        scales: {
          x: { type: 'linear', offset: false, title: { display: true, text: 'Volume (mL)', color: '#8e8e93' }, ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } },
          y: { title: { display: true, text: 'pH', color: '#8e8e93' }, ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } }
        }
      }
    });
    granChart = new Chart(document.getElementById('chart-gran'), {
      type: 'scatter',
      data: {
        datasets: [
          { label: 'Gran F', data: [], backgroundColor: '#0a84ff', borderColor: '#0a84ff', pointRadius: 3 },
          { label: 'Fit', data: [], borderColor: '#ff9f0a', borderWidth: 2, pointRadius: 0, showLine: true },
          { label: 'Window', data: [], borderColor: 'rgba(48,209,88,0.4)', borderWidth: 1, borderDash: [4,4], pointRadius: 0, showLine: true },
          { label: '_winHigh', data: [], borderColor: 'rgba(48,209,88,0.4)', borderWidth: 1, borderDash: [4,4], pointRadius: 0, showLine: true },
          { label: 'Eq', data: [], backgroundColor: '#ff3b30', borderColor: '#ff3b30', pointRadius: 8, pointStyle: 'crossRot', showLine: false }
        ]
      },
      options: {
        responsive: true, maintainAspectRatio: false, animation: false,
        plugins: { legend: { display: true, labels: { color: '#8e8e93', font: { size: 10 }, boxWidth: 12, filter: function(item) { return item.text && item.text.charAt(0) !== '_'; } } } },
        scales: {
          x: { offset: false, title: { display: true, text: 'Volume (mL)', color: '#8e8e93' }, ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } },
          y: { title: { display: true, text: 'Gran F', color: '#8e8e93' }, ticks: { color: '#8e8e93', font: { size: 10 } }, grid: { color: '#38383a' } }
        }
      }
    });
    granHistChart = new Chart(document.getElementById('chart-gran-hist'), {
      type: 'scatter',
      data: {
        datasets: [
          { label: 'R\u00b2', data: [], borderColor: '#0a84ff', backgroundColor: 'rgba(10,132,255,0.15)', borderWidth: 2, pointRadius: 2, showLine: true, yAxisID: 'yR2', tension: 0.1 },
          { label: 'End pH', data: [], borderColor: '#ff9f0a', backgroundColor: 'rgba(255,159,10,0.15)', borderWidth: 2, pointRadius: 2, showLine: true, yAxisID: 'yRight', tension: 0.1 }
        ]
      },
      options: {
        responsive: true, maintainAspectRatio: false, animation: false,
        plugins: { legend: { display: true, labels: { color: '#8e8e93', font: { size: 10 }, boxWidth: 12 } }, tooltip: { callbacks: { title: function(items) { if (!items.length) return ''; return fmtDate(items[0].parsed.x); } } } },
        scales: {
          x: timeXScale(),
          yR2: { type: 'linear', position: 'left', min: 0.995, max: 1.0, ticks: { color: '#0a84ff', font: { size: 9 }, maxTicksLimit: 4 }, grid: { color: '#38383a' }, title: { display: true, text: 'R\u00b2', color: '#0a84ff', font: { size: 9 }, padding: { top: 0, bottom: 0 } } },
          yRight: { type: 'linear', position: 'right', ticks: { color: '#ff9f0a', font: { size: 9 } }, grid: { drawOnChartArea: false }, title: { display: true, text: 'pH', color: '#ff9f0a', font: { size: 10 } } }
        }
      }
    });
    var probeChartOpts = function(title, yLabel) {
      return {
        responsive: true, maintainAspectRatio: false, animation: false,
        plugins: {
          legend: { display: false },
          title: { display: true, text: title, color: '#8e8e93', font: { size: 11, weight: '500' }, padding: { bottom: 4 } },
          tooltip: { callbacks: { title: function(items) { if (!items.length) return ''; return fmtDate(items[0].parsed.x); } } }
        },
        scales: {
          x: { type: 'linear', ticks: { color: '#8e8e93', maxTicksLimit: 4, font: { size: 9 }, callback: function(val) { return fmtDate(val); } }, grid: { color: '#38383a' } },
          y: { title: { display: true, text: yLabel, color: '#8e8e93', font: { size: 9 } }, ticks: { color: '#8e8e93', font: { size: 9 } }, grid: { color: '#38383a' } }
        }
      };
    };
    effChart = new Chart(document.getElementById('chart-efficiency'), {
      type: 'scatter',
      data: { datasets: [{ data: [], borderColor: '#30d158', borderWidth: 2, pointRadius: 3, pointBackgroundColor: '#30d158', showLine: true, tension: 0.1 }] },
      options: probeChartOpts('Probe Asymmetry', '%')
    });
    noiseChart = new Chart(document.getElementById('chart-noise'), {
      type: 'scatter',
      data: { datasets: [{ data: [], borderColor: '#30d158', borderWidth: 2, pointRadius: 3, pointBackgroundColor: '#30d158', showLine: true, tension: 0.1 }] },
      options: probeChartOpts('Probe Noise', 'mV')
    });

    var precCanvas = document.getElementById('precision-chart');
    if (precCanvas) {
      precisionChart = new Chart(precCanvas, {
        type: 'bar',
        data: {
          labels: [],
          datasets: [
            { label: 'SD', data: [], backgroundColor: 'rgba(50,130,240,0.7)', borderRadius: 4, barPercentage: 0.6 },
            { label: 'Range', data: [], backgroundColor: 'rgba(50,130,240,0.2)', borderColor: 'rgba(50,130,240,0.5)', borderWidth: 1, borderRadius: 4, barPercentage: 0.6 }
          ]
        },
        options: {
          responsive: true, maintainAspectRatio: false,
          plugins: {
            legend: { display: true, labels: { boxWidth: 12, font: { size: 11 } } },
            title: { display: true, text: 'Precision Test History', font: { size: 13 } },
            tooltip: {
              callbacks: {
                label: function(ctx) {
                  if (ctx.datasetIndex === 0) return 'SD: \u00B1' + ctx.raw.toFixed(3) + ' dKH';
                  return 'Range: ' + ctx.raw.toFixed(2) + ' dKH';
                }
              }
            }
          },
          scales: {
            y: { beginAtZero: true, title: { display: true, text: 'dKH' }, ticks: { font: { size: 10 } } },
            x: { ticks: { font: { size: 10 }, maxRotation: 45 } }
          }
        }
      });
    }
  }

  // --- KH Chart Layer Toggles ---
  function initKHLayers() {
    // Datasets: 0=Points, 1=Smooth, 2=Trend, 3=Forecast line, 4=Forecast points
    var map = [
      ['kh-show-points', [0]],
      ['kh-show-smooth', [1]],
      ['kh-show-trend', [2]],
      ['kh-show-forecast', [3, 4]]
    ];
    // Restore saved state from localStorage
    var saved = {};
    try { saved = JSON.parse(localStorage.getItem('khLayers') || '{}'); } catch(e) {}
    map.forEach(function(entry) {
      var el = document.getElementById(entry[0]);
      if (!el) return;
      // Apply saved state if available
      if (saved.hasOwnProperty(entry[0])) el.checked = saved[entry[0]];
      // Sync chart datasets to checkbox state
      if (khChart) {
        entry[1].forEach(function(idx) {
          khChart.data.datasets[idx].hidden = !el.checked;
        });
      }
      el.addEventListener('change', function() {
        if (!khChart) return;
        entry[1].forEach(function(idx) {
          khChart.data.datasets[idx].hidden = !el.checked;
        });
        // Persist to localStorage
        var state = {};
        try { state = JSON.parse(localStorage.getItem('khLayers') || '{}'); } catch(e) {}
        state[entry[0]] = el.checked;
        localStorage.setItem('khLayers', JSON.stringify(state));
        khChart.update();
      });
    });
    // Score toggle: re-apply point colors instead of hiding a dataset
    var scoreEl = document.getElementById('kh-show-score');
    if (scoreEl) {
      if (saved.hasOwnProperty('kh-show-score')) scoreEl.checked = saved['kh-show-score'];
      scoreEl.addEventListener('change', function() {
        if (!khChart) return;
        renderKHChart();
        // Persist to localStorage
        var state = {};
        try { state = JSON.parse(localStorage.getItem('khLayers') || '{}'); } catch(e) {}
        state['kh-show-score'] = scoreEl.checked;
        localStorage.setItem('khLayers', JSON.stringify(state));
      });
    }
  }

  // --- History mode tabs (KH / pH / Gran / Live) ---
  function initTabs() {
    var tabs = document.querySelectorAll('.seg .tab[data-tab]');
    tabs.forEach(function(t) {
      t.addEventListener('click', function() {
        tabs.forEach(function(tt) { tt.classList.remove('active'); tt.setAttribute('aria-selected','false');tt.tabIndex=-1; });
        t.classList.add('active');t.setAttribute('aria-selected','true');t.tabIndex=0;
        applyHistoryMode(t.getAttribute('data-tab'));
      });
    });

    // Chart range selector
    document.querySelectorAll('.range-btn').forEach(function(btn) {
      btn.addEventListener('click', function() {
        document.querySelectorAll('.range-btn').forEach(function(b) { b.classList.remove('active'); });
        btn.classList.add('active');
        document.querySelectorAll('.range-btn').forEach(function(b){b.setAttribute('aria-pressed',String(b===btn));});
        chartDays = parseInt(btn.getAttribute('data-days'));
        if (wsOk) {
          requestHistory('kh',chartDays,'chart');
          requestHistory('ph',chartDays,'chart');
          requestHistory('gran',chartDays,'chart');
        }
      });
    });

    // Gran "Last titration curve" details — resize chart when opened
    var granDetails = document.getElementById('gran-details');
    if (granDetails) {
      granDetails.addEventListener('toggle', function() {
        if (granDetails.open && granChart) setTimeout(function() { granChart.resize(); }, 0);
      });
    }
  }

  function applyHistoryMode(sel) {
    updateHistoryStatus();
    // Hide all chart canvases inside the main chart container
    ['kh','ph','live','gran-hist'].forEach(function(id) {
      var el = document.getElementById('chart-' + id);
      if (el) el.style.display = 'none';
    });
    // Show the canvas for the selected mode
    var canvasId = (sel === 'gran') ? 'chart-gran-hist' : 'chart-' + sel;
    var canvas = document.getElementById(canvasId);
    if (canvas) canvas.style.display = 'block';

    // Toolbar visibility
    var khTrend = document.getElementById('kh-trend');
    if (khTrend) khTrend.style.display = (sel === 'kh') ? '' : 'none';
    var khLayers = document.getElementById('kh-layers');
    if (khLayers) khLayers.style.display = (sel === 'kh') ? 'flex' : 'none';
    var rangeEl = document.getElementById('chart-range');
    if (rangeEl) rangeEl.style.display = (sel === 'live') ? 'none' : 'flex';

    // Gran-only widgets
    var granInfo = document.getElementById('gran-info');
    if (granInfo) granInfo.style.display = (sel === 'gran' && granInfo.textContent) ? '' : 'none';
    var granQual = document.getElementById('gran-quality');
    if (granQual) granQual.style.display = (sel === 'gran') ? '' : 'none';
    var granDetails = document.getElementById('gran-details');
    if (granDetails) granDetails.style.display = (sel === 'gran') ? '' : 'none';

    // Resize the active chart
    if (sel === 'live' && liveChart) liveChart.resize();
    else if (sel === 'kh' && khChart) khChart.resize();
    else if (sel === 'ph' && phChart) phChart.resize();
    else if (sel === 'gran' && granHistChart) granHistChart.resize();
  }

  // Only the KH button toggles to "Abort" during a measurement. pH measurements
  // are short and don't need an abort affordance, so the pH button is left alone.
  function setMeasuringMode(active) {
    isMeasuring = !!active;
    if (!active) measPhase = 0;  // reset so updateProgress falls back to non-measurement path
    var btnKH = document.querySelector('[data-original-cmd="k"]') || document.querySelector('[data-cmd="k"]');
    if (!btnKH) return;
    if (active) {
      if (btnKH.getAttribute('data-cmd') === 'abort') return;  // already in abort mode — don't re-clobber data-original-cmd on repeat broadcasts
      btnKH.setAttribute('data-original-cmd', btnKH.getAttribute('data-cmd'));
      btnKH.setAttribute('data-cmd', 'abort');
      btnKH.textContent = 'Abort';
      btnKH.style.background = 'var(--red)';
      btnKH.style.color = '#fff';
    } else {
      var orig = btnKH.getAttribute('data-original-cmd');
      if (orig) {
        btnKH.setAttribute('data-cmd', orig);
        btnKH.removeAttribute('data-original-cmd');
      }
      btnKH.textContent = 'Measure KH';
      btnKH.style.background = '';
      btnKH.style.color = '';
    }
  }

  // --- Precision test result ---
  function checkPrecisionResult(text) {
    if (!text) return;
    var el = document.getElementById('precision-result');
    if (!el) return;
    if (text.indexOf('Precision: ') === 0 || text.indexOf('Precision test') === 0) {
      // Live update — append to status area
      var status = document.getElementById('precision-status');
      if (status) { status.textContent = text; status.style.display = 'block'; }
      // Refresh history after final result
      if (text.indexOf('Precision: ') === 0 && ws && ws.readyState === 1) {
        requestHistory('precision',7,'chart');
      }
    }
  }

  function renderPrecisionHistory(data) {
    var el = document.getElementById('precision-result');
    var chartEl = document.getElementById('precision-chart');
    if (!el) return;
    if (!data || data.length === 0) {
      el.style.display = 'none';
      if (chartEl) chartEl.style.display = 'none';
      return;
    }
    // data: [[ts, n, mean, sd, min, max, elapsedSec], ...]

    // Update chart
    if (precisionChart) {
      precisionChart.data.labels = data.map(function(r) {
        var d = new Date(r[0] * 1000);
        return d.toLocaleDateString(undefined, {month:'short', day:'numeric'});
      });
      precisionChart.data.datasets[0].data = data.map(function(r) { return r[3]; }); // SD
      precisionChart.data.datasets[1].data = data.map(function(r) { return r[5] - r[4]; }); // range (max-min)
      precisionChart.update();
      if (chartEl) chartEl.style.display = 'block';
    }

    // Update table
    var html = '<table style="width:100%;border-collapse:collapse;font-size:0.85em">';
    html += '<tr style="border-bottom:1px solid var(--border)"><th>Date</th><th>n</th><th>Mean</th><th>SD</th><th>Range</th><th>Duration</th></tr>';
    for (var i = data.length - 1; i >= 0; i--) {
      var r = data[i];
      var d = new Date(r[0] * 1000);
      var date = d.toLocaleDateString(undefined, {month:'short', day:'numeric'}) + ' ' + d.toLocaleTimeString(undefined, {hour:'2-digit', minute:'2-digit'});
      var mins = Math.floor(r[6] / 60);
      var secs = r[6] % 60;
      html += '<tr style="border-bottom:1px solid var(--border)">';
      html += '<td>' + date + '</td>';
      html += '<td style="text-align:center">' + r[1] + '</td>';
      html += '<td style="text-align:right">' + r[2].toFixed(2) + '</td>';
      html += '<td style="text-align:right;font-weight:600">\u00B1' + r[3].toFixed(3) + '</td>';
      html += '<td style="text-align:right">' + r[4].toFixed(2) + '\u2013' + r[5].toFixed(2) + '</td>';
      html += '<td style="text-align:right">' + mins + 'm' + secs + 's</td>';
      html += '</tr>';
    }
    html += '</table>';
    el.innerHTML = html;
    el.style.display = 'block';
  }

  // --- Buttons ---
  function initButtons() {
    document.querySelectorAll('.cmd-btn').forEach(function(btn) {
      if (!btn.getAttribute('data-cmd')) return; // skip non-command buttons
      btn.addEventListener('click', function() {
        var cmd = btn.getAttribute('data-cmd');
        if (!cmd) return;
        if (cmd === 'o' && !confirm('Restart the device?')) return;
        if (cmd === '7' && ezoActiveState && !confirm('EZO pH 7 calibration clears previous calibration points. Continue?')) return;
        if (!sendCommand(cmd)) return;
        if (cmd === 'H') startHWDiagUI();
        // Brief visual flash on press
        btn.style.opacity = '0.6';
        setTimeout(function() { btn.style.opacity = ''; }, 200);
      });
    });
  }

  // --- Config inputs ---
  var configSequence = 0, pendingSaves = {};
  function configTarget(key) { return document.getElementById(key === 'schedule' ? 'schedule-feedback' : 'cfg-'+key); }
  function showConfigFeedback(el, message, ok) {
    if (!el) return;
    var fb = el.id === 'schedule-feedback' ? el : el.parentElement.querySelector('.config-fb');
    if (!fb) { fb=document.createElement('span'); fb.className='config-fb'; fb.setAttribute('role','status'); el.parentElement.appendChild(fb); }
    fb.textContent=message; fb.classList.toggle('error',ok===false);
  }
  function markEdited(el) {
    el._uiDirty=true; el._revision=(el._revision||0)+1;
    if(el.id==='cfg-sample_cal_revs' && Number(el.value)!==_initSampleCalRevs){sampleCalibrationNeedsRun=true;showConfigFeedback(el,'Not saved — run sample calibration again after changing revolutions.',false);}
    else showConfigFeedback(el,'Not saved yet');
  }
  function submitConfig(key) {
    var el=configTarget(key); if (!el || el.readOnly) return;
    if(key==='sample_cal_vol' && (sampleCalibrationNeedsRun || configTarget('sample_cal_revs')._uiDirty)){showConfigFeedback(el,'Not saved — run sample calibration again with the saved revolutions.',false);return;}
    if (!el.checkValidity() || (el.type==='number' && !Number.isFinite(el.valueAsNumber))) {
      showConfigFeedback(el,'Not saved — '+(el.validationMessage || 'Enter a number.'),false); return;
    }
    if (!wsOk || !stateReady || deviceBusy) { showConfigFeedback(el,'Not saved — '+(!wsOk ? 'disconnected.' : 'device busy or synchronizing.'),false); return; }
    var value=el.type==='number' ? el.valueAsNumber : el.tagName==='SELECT' ? Number(el.value) : el.value;
    if (key==='mqtt_pass' && value==='********') return;
    var id=++configSequence;
    if (pendingSaves[key]) clearTimeout(pendingSaves[key].timer);
    var pending={id:id,revision:el._revision||0}; pendingSaves[key]=pending;
    el._uiDirty=true;
    if (!send({type:'config',key:key,value:value,requestId:id})) { delete pendingSaves[key];showConfigFeedback(el,'Not saved — disconnected.',false);return; }
    showConfigFeedback(el,'Saving…');
    if(key==='hcl_volume')document.getElementById('cancel-hcl').textContent='Close editor';
    pending.timer=setTimeout(function(){if(pendingSaves[key]===pending)showConfigFeedback(el,'Save not confirmed — reconnect or retry.',false);},10000);
  }
  function handleConfigResult(d) {
    var pending=pendingSaves[d.key],el=configTarget(d.key);
    if (!pending || d.requestId!==pending.id || !el) return;
    clearTimeout(pending.timer); delete pendingSaves[d.key];
    if ((el._revision||0)!==pending.revision) return;
    if (d.ok) {
      el._uiDirty=false;
      if (d.value!==undefined && d.key!=='mqtt_pass') el.value=d.value;
      var note=d.rebootRequired ? 'Saved — restart required' : 'Saved';
      if(d.key==='sample_cal_revs'){_initSampleCalRevs=Number(d.value);if(sampleCalibrationNeedsRun)note+=' — run sample calibration again before saving collected volume.';}
      if(d.key==='sample_cal_vol')sampleCalibrationNeedsRun=true;
      if(d.key==='device_name')note+=' · after restart: http://'+el.value+'.local';
      showConfigFeedback(el,note,true);
    } else showConfigFeedback(el,'Not saved — '+(d.reason||'device rejected the value.'),false);
  }
  // Active calibration fields are supplied by firmware; measured volumes are drafts.
  var _initCalDropsRevs = null, _initSampleCalRevs = null;
  function initConfigInputs() {
    document.querySelectorAll('[id^="cfg-"]').forEach(function(el) {
      if(el.readOnly)return;
      if(el.type==='number'||el.id==='cfg-device_name')el.required=true;
      el.addEventListener('input',function(){markEdited(el);});
      el.addEventListener('change',function(){
        if(!el._uiDirty)markEdited(el);
        if(!el.hasAttribute('data-explicit-save'))submitConfig(el.id.slice(4));
      });
    });
    document.querySelectorAll('[data-save-config]').forEach(function(b){b.addEventListener('click',function(){submitConfig(b.dataset.saveConfig);});});
  }

  // --- Schedule (dynamic add/remove) ---
  var currentSlots = [], scheduleDirty=false, scheduleRevision=0, pendingSchedule=null;
  var currentSchedMode = 0; // 0=custom, 1=interval
  var currentIntervalHours = 6;
  var currentAnchorTime = 360; // minutes from midnight
  var schedLocalUntil = 0; // suppress server updates briefly after local changes

  function renderScheduleInputs() {
    var grid = document.getElementById('sched-grid');
    grid.innerHTML = '';
    for (var i = 0; i < currentSlots.length; i++) {
      var row = document.createElement('div');
      row.className = 'sched-row';

      var inp = document.createElement('input');
      inp.type = 'time';
      inp.value = currentSlots[i] === null ? '' : minsToTime(currentSlots[i]);
      inp.setAttribute('aria-label','Measurement time '+(i+1));
      inp.dataset.idx = i;
      inp.addEventListener('change', onSchedChange);

      var rmBtn = document.createElement('button');
      rmBtn.className = 'sched-rm';
      rmBtn.textContent = '\u00d7';
      rmBtn.title = 'Remove';
      rmBtn.setAttribute('aria-label','Remove measurement time '+(i+1));
      rmBtn.dataset.idx = i;
      rmBtn.addEventListener('click', onSchedRemove);

      row.appendChild(inp);
      row.appendChild(rmBtn);
      grid.appendChild(row);
    }

    // Add button (if under max)
    var addBtn = document.getElementById('sched-add');
    if (addBtn) addBtn.style.display = (currentSlots.length < MAX_SCHEDULES) ? '' : 'none';
    applyControlState();
  }

  function updateScheduleInputs(slots) {
    if (scheduleDirty) return;
    // Same slot count: update values in-place (preserves DOM, keeps pickers open)
    var inputs = document.querySelectorAll('#sched-grid input[type=time]');
    if (inputs.length === slots.length) {
      for (var i = 0; i < slots.length; i++) {
        currentSlots[i] = slots[i];
        if (document.activeElement !== inputs[i]) {
          inputs[i].value = minsToTime(slots[i]);
        }
      }
      return;
    }
    // Slot count changed — suppress stale broadcasts briefly after local changes
    if (Date.now() < schedLocalUntil) return;
    currentSlots = slots.slice();
    renderScheduleInputs();
  }

  function onSchedChange(e) {
    var idx = parseInt(e.target.dataset.idx);
    currentSlots[idx] = timeToMins(e.target.value);
    sendSchedule();
  }

  function onSchedRemove(e) {
    var idx = parseInt(e.target.dataset.idx);
    currentSlots.splice(idx, 1);
    renderScheduleInputs();
    sendSchedule();
  }

  function onSchedAdd() {
    if (currentSlots.length >= MAX_SCHEDULES) return;
    currentSlots.push(null);
    scheduleDirty=true; scheduleRevision++;
    renderScheduleInputs();
    sendSchedule();
    // Focus the new input
    var inputs = document.querySelectorAll('#sched-grid input[type=time]');
    if (inputs.length > 0) inputs[inputs.length - 1].focus();
  }

  function sendSchedule() { sendScheduleMode(); }
  function sendScheduleMode() {
    scheduleDirty=true; scheduleRevision++;
    var el=configTarget('schedule');
    if (currentSchedMode===0 && currentSlots.some(function(t){return !Number.isInteger(t)||t<0||t>1439;})) {
      showConfigFeedback(el,'Not saved — choose a time for every slot.',false); return;
    }
    if(currentSchedMode===1 && (!Number.isInteger(currentAnchorTime) || [1,2,3,4,6,8,12,24].indexOf(currentIntervalHours)<0)) {
      showConfigFeedback(el,'Not saved — choose a valid interval and anchor time.',false);return;
    }
    if (!wsOk || !stateReady || deviceBusy) { showConfigFeedback(el,'Not saved — device unavailable.',false);return; }
    var id=++configSequence;
    pendingSchedule={id:id,revision:scheduleRevision};
    var request={type:'schedule',requestId:id,mode:currentSchedMode};
    if(currentSchedMode===0)request.slots=currentSlots;
    if(currentSchedMode===1){request.intervalHours=currentIntervalHours;request.anchorTime=currentAnchorTime;}
    send(request);
    showConfigFeedback(el,'Saving…');
    setTimeout(function(){if(pendingSchedule && pendingSchedule.id===id)showConfigFeedback(el,'Save not confirmed — retry.',false);},10000);
  }
  function handleScheduleResult(d) {
    if (!pendingSchedule || pendingSchedule.id!==d.requestId) return;
    var revision=pendingSchedule.revision; pendingSchedule=null;
    if(revision!==scheduleRevision)return;
    if(d.ok)scheduleDirty=false;
    showConfigFeedback(configTarget('schedule'),d.ok?'Saved':'Not saved — '+(d.reason||'device rejected schedule.'),d.ok);
  }

  function setSchedModeUI(mode) {
    var btns = document.querySelectorAll('.sched-mode-btn');
    btns.forEach(function(b) {
      b.classList.toggle('active', parseInt(b.dataset.mode) === mode);
    });
    var customPanel = document.getElementById('sched-custom-panel');
    var intervalPanel = document.getElementById('sched-interval-panel');
    if (customPanel) customPanel.style.display = (mode === 0) ? '' : 'none';
    if (intervalPanel) intervalPanel.style.display = (mode === 1) ? '' : 'none';
  }

  function updateIntervalPreview() {
    var el = document.getElementById('interval-preview');
    if (!el) return;
    if (currentSchedMode !== 1) { el.textContent = ''; return; }
    var intervalMins = currentIntervalHours * 60;
    if (intervalMins < 60) intervalMins = 60;
    var first = currentAnchorTime % intervalMins;
    var times = [];
    for (var t = first; t < 1440; t += intervalMins) {
      times.push(minsToTime(t));
    }
    el.textContent = 'Measurements at: ' + times.join(', ');
  }

  function initSchedule() {
    var addBtn = document.getElementById('sched-add');
    if (addBtn) addBtn.addEventListener('click', onSchedAdd);

    // Mode toggle
    document.querySelectorAll('.sched-mode-btn').forEach(function(btn) {
      btn.addEventListener('click', function() {
        currentSchedMode = parseInt(btn.dataset.mode);
        setSchedModeUI(currentSchedMode);
        updateIntervalPreview();
        sendScheduleMode();
      });
    });

    // Interval hours
    var intSel = document.getElementById('sched-interval-hours');
    if (intSel) intSel.addEventListener('change', function() {
      currentIntervalHours = parseInt(intSel.value);
      updateIntervalPreview();
      sendScheduleMode();
    });

    // Anchor time
    var anchInp = document.getElementById('sched-anchor-time');
    if (anchInp) anchInp.addEventListener('change', function() {
      currentAnchorTime = timeToMins(anchInp.value);
      updateIntervalPreview();
      sendScheduleMode();
    });
  }

  // --- Helpers ---
  function setText(id, val) {
    var el = document.getElementById(id);
    if (el) el.textContent = val;
  }

  function setInput(id, val) {
    var el = document.getElementById(id);
    if (el && !el._uiDirty && document.activeElement !== el && val !== undefined) {
      el.value = val;
    }
  }

  function setDot(name, on) {
    var el = document.getElementById('ind-' + name);
    if (el) { el.className = 'si' + (on ? ' on' : ''); el.setAttribute('aria-label',(el.title||name)+': '+(on?'connected / ready':'unavailable')); }
  }

  function fmtUptime(sec) {
    var d = Math.floor(sec / 86400);
    var h = Math.floor((sec % 86400) / 3600);
    var m = Math.floor((sec % 3600) / 60);
    if (d > 0) return d + 'd ' + h + 'h';
    if (h > 0) return h + 'h ' + m + 'm';
    return m + 'm';
  }

  function fmtDate(ts) {
    if (!ts || ts < 946684800) return '--';
    var d = new Date(ts * 1000);
    return (d.getMonth() + 1) + '/' + d.getDate() + ' ' + pad(d.getHours()) + ':' + pad(d.getMinutes());
  }

  function minsToTime(mins) {
    return pad(Math.floor(mins / 60)) + ':' + pad(mins % 60);
  }

  function timeToMins(t) {
    if (!/^\d{2}:\d{2}$/.test(t)) return null;
    var parts = t.split(':');
    return parseInt(parts[0]) * 60 + parseInt(parts[1]);
  }

  function pad(n) { return n < 10 ? '0' + n : '' + n; }

  // --- Motor Diagnostics ---
  var motorDiagRunning = null; // which button ID is running, or null

  function showMotorDiag(d) {
    var prog = document.getElementById('motor-diag-progress');
    var results = document.getElementById('motor-diag-results');
    if (prog) prog.style.display = 'none';

    // Restore all buttons
    ['btn-motor-diag-sample', 'btn-motor-diag-titrate'].forEach(function(id) {
      var b = document.getElementById(id);
      if (b) { b.disabled = false; b.textContent = b.getAttribute('data-label'); b.style.background = ''; }
    });
    motorDiagRunning = null;
    applyControlState();

    if (!results) return;
    var lines = [];
    if (d.sample) {
      lines.push('Sample: ' + (d.sample.aborted ? 'aborted at ' : 'OK up to ') + Math.round(d.sample.maxRPM) + ' RPM');
    }
    if (d.titrate) {
      lines.push('Titration: ' + (d.titrate.aborted ? 'aborted at ' : 'OK up to ') + Math.round(d.titrate.maxRPM) + ' RPM');
    }
    results.textContent = lines.join(' | ');
    results.style.display = 'block';
    try { localStorage.setItem('motorDiagResult', JSON.stringify(d)); } catch(e) {}
  }

  function initMotorDiag() { /* Commands are owned by initButtons; state confirms active operation. */ }

  function showHWDiagDone() {
    if (hwDiagTimer) { clearTimeout(hwDiagTimer); hwDiagTimer = null; }
    var status = document.getElementById('hw-diag-status');
    var results = document.getElementById('hw-diag-results');
    var btn = document.getElementById('btn-hw-diag');
    if (status) status.style.display = 'none';
    if (results) results.style.display = 'block';
    applyControlState();

    // Fetch the report to show a summary
    fetch('/api/hwdiag').then(function(r) { return r.json(); }).then(function(d) {
      var el = document.getElementById('hw-diag-summary');
      if (!el) return;
      var rows = [];
      rows.push('<table style="width:100%;font-size:0.85em;border-collapse:collapse">');
      rows.push('<thead><tr><th style="text-align:left">Test</th><th>Result</th></tr></thead><tbody>');

      var ok = function(v) { return '<span style="color:#30d158">OK</span>'; };
      var warn = function(t) { return '<span style="color:#ff9f0a">' + t + '</span>'; };
      var fail = function(t) { return '<span style="color:#ff453a">' + t + '</span>'; };
      var skip = function() { return '<span style="color:var(--text-secondary)">Skipped</span>'; };

      // System
      rows.push('<tr><td>System</td><td>' + ok() + ' (heap ' + Math.round(d.system.free_heap/1024) + 'kB)</td></tr>');

      // I2C
      if (d.i2c && !d.i2c.skipped) {
        var i2cOk = d.i2c.config_readback_ok && d.i2c.conversions_ok === d.i2c.conversions_total;
        rows.push('<tr><td>I2C / ADS1115</td><td>' + (i2cOk ? ok() : fail('Errors: ' + d.i2c.nak_count + ' NAK')) + '</td></tr>');
      } else {
        rows.push('<tr><td>I2C / ADS1115</td><td>' + skip() + '</td></tr>');
      }

      // EZO pH
      if (d.probe && d.probe.ezo) {
        var ezo = d.probe.ezo;
        var ezoStatus = ezo.test_ok ? ok() + ' (pH ' + ezo.test_ph.toFixed(1) + ', FW ' + escHtml(ezo.firmware) + ')' : fail('test read failed');
        rows.push('<tr><td>EZO pH</td><td>' + ezoStatus + '</td></tr>');
        rows.push('<tr><td>EZO Slope</td><td>Acid ' + ezo.acid_slope_pct.toFixed(1) + '% / Base ' + ezo.base_slope_pct.toFixed(1) + '% (' + ezo.cal_points + ' cal pts)</td></tr>');
      }

      // ADC Noise
      var an = d.adc_noise;
      if (an && an.ph_channel) {
        var noiseMv = an.ph_channel.stddev_mv;
        var nStatus = noiseMv < 0.5 ? ok() : noiseMv < 2.0 ? warn(noiseMv.toFixed(2) + ' mV') : fail(noiseMv.toFixed(2) + ' mV');
        rows.push('<tr><td>ADC Noise (pH)</td><td>' + nStatus + ' stddev</td></tr>');
      }
      if (an && an.noise_ph && an.noise_ph.valid) {
        var np = an.noise_ph;
        var impactColor = np.impact === 'Negligible' || np.impact === 'Low' ? '#30d158' :
                          np.impact === 'Moderate' ? '#ff9f0a' : '#ff453a';
        rows.push('<tr><td>pH Noise</td><td>&plusmn;' + np.stddev_ph.toFixed(2) + ' pH (PTP ' + np.ptp_ph.toFixed(2) + ') — <span style="color:' + impactColor + '">' + np.impact + '</span></td></tr>');
        rows.push('<tr><td>Est. KH Error</td><td>&plusmn;' + np.est_kh_pct.toFixed(1) + '% (Gran avg. over ~15 pts)</td></tr>');
      }
      if (an && an.baseline && !an.baseline.skipped) {
        rows.push('<tr><td>Noise Ratio</td><td>' + (an.noise_ratio ? an.noise_ratio.toFixed(1) + 'x' : '--') + '</td></tr>');
      }

      // Board noise (ESP32 ADC on GPIO36)
      if (d.internal_adc && !d.internal_adc.skipped && d.internal_adc.n_samples > 0) {
        rows.push('<tr><td>Board Noise (GPIO36)</td><td>stddev ' + d.internal_adc.stddev_mv.toFixed(1) + ' mV</td></tr>');
      }

      // Temperature
      if (d.temperature && !d.temperature.skipped) {
        var tErr = d.temperature.read_errors || d.temperature.crc_errors || d.temperature.power_on_reset || !Number.isFinite(d.temperature.mean_c) || (Array.isArray(d.temperature.readings) && d.temperature.readings.length < 2);
        rows.push('<tr><td>Temperature</td><td>' + (tErr ? fail('sensor error') : ok() + ' (' + d.temperature.mean_c.toFixed(1) + '&deg;C)') + '</td></tr>');
      } else {
        rows.push('<tr><td>Temperature</td><td>' + skip() + '</td></tr>');
      }

      // TMC
      if (d.tmc_drivers && !d.tmc_drivers.skipped) {
        var tmcOk = d.tmc_drivers.sample.ioin_ok && d.tmc_drivers.titrate.ioin_ok;
        var tmcOT = d.tmc_drivers.sample.overtemp || d.tmc_drivers.titrate.overtemp;
        rows.push('<tr><td>TMC2209</td><td>' + (tmcOT ? fail('overtemp') : tmcOk ? ok() : fail('UART error')) + '</td></tr>');
      } else {
        rows.push('<tr><td>TMC2209</td><td>' + skip() + '</td></tr>');
      }

      // GPIO
      if (d.gpio) {
        var gpioOk = true;
        for (var k in d.gpio) { if (!d.gpio[k].ok) gpioOk = false; }
        rows.push('<tr><td>GPIO</td><td>' + (gpioOk ? ok() : warn('unexpected pin states')) + '</td></tr>');
      }

      // Probe
      if (d.probe) {
        if (d.probe.calibrated) {
          rows.push('<tr><td>pH Probe</td><td>' + (d.probe.health === 'Good' ? ok() : d.probe.health === 'Fair' ? warn('Fair') : fail('Replace')) + '</td></tr>');
        } else {
          rows.push('<tr><td>pH Probe</td><td>' + warn('uncalibrated') + '</td></tr>');
        }
      }

      rows.push('</tbody></table>');
      el.innerHTML = rows.join('');
      try { localStorage.setItem('hwDiagDone', '1'); } catch(e) {}
    }).catch(function() {
      var el = document.getElementById('hw-diag-summary');
      if (el) el.innerHTML = '<p style="color:var(--red)">Failed to load diagnostics report</p>';
    });
  }

  var hwDiagTimer = null;

  function resetHWDiagUI() {
    var btn = document.getElementById('btn-hw-diag');
    var status = document.getElementById('hw-diag-status');
    applyControlState();
    if (status) status.style.display = 'none';
    if (hwDiagTimer) { clearTimeout(hwDiagTimer); hwDiagTimer = null; }
  }

  function startHWDiagUI() {
    var status = document.getElementById('hw-diag-status');
    var results = document.getElementById('hw-diag-results');
    if (status) status.style.display = 'block';
    if (results) results.style.display = 'none';
    try { localStorage.removeItem('hwDiagDone'); } catch(e) {}
  }
  function initHWDiag() {}

  function restoreDiagResults() {
    // Restore motor diagnostics
    try {
      var md = localStorage.getItem('motorDiagResult');
      if (md) {
        var parsed = JSON.parse(md);
        if (parsed.sample || parsed.titrate) showMotorDiag(parsed);
      }
    } catch(e) {}
    // Restore HW diagnostics
    try {
      if (localStorage.getItem('hwDiagDone')) showHWDiagDone();
    } catch(e) {}
  }

  // --- OTA Firmware Upload ---
  function initOTAUpload() {
    function uploadFile(inputId, type) {
      var input = document.getElementById(inputId);
      if (!input || !input.files.length) return;
      var file = input.files[0];
      var statusEl = document.getElementById('ota-status');
      // Basic file validation
      var name = file.name.toLowerCase();
      if (type === 'firmware' && !name.endsWith('.bin')) {
        statusEl.textContent = 'Error: Please select a .bin firmware file';
        statusEl.style.color = 'var(--red)';
        return;
      }
      if (file.size > 1900000) {
        if (!confirm('File is ' + Math.round(file.size / 1024) + ' KB — larger than expected. Continue?')) return;
      }
      var xhr = new XMLHttpRequest();
      var progSection = document.getElementById('ota-progress-section');
      var fillEl = document.getElementById('ota-progress-fill');
      var labelEl = document.getElementById('ota-progress-label');

      progSection.style.display = 'block';
      statusEl.textContent = 'Uploading ' + type + '...';
      statusEl.style.color = 'var(--text-secondary)';

      xhr.upload.onprogress = function(e) {
        if (e.lengthComputable) {
          var pct = Math.round(e.loaded / e.total * 100);
          fillEl.style.width = pct + '%';
          labelEl.textContent = pct + '%';
        }
      };
      xhr.onload = function() {
        if (xhr.status === 200) {
          try {
            var resp = JSON.parse(xhr.responseText);
            if (resp.ok) {
              statusEl.textContent = 'Success! Restarting device...';
              statusEl.style.color = 'var(--green)';
              setTimeout(function() { location.reload(); }, 15000);
            } else {
              statusEl.textContent = 'Error: ' + (resp.error || 'Unknown');
              statusEl.style.color = 'var(--red)';
            }
          } catch(e) {
            statusEl.textContent = 'Upload complete';
          }
        } else {
          statusEl.textContent = 'Upload failed (HTTP ' + xhr.status + ')';
          statusEl.style.color = 'var(--red)';
        }
      };
      xhr.onerror = function() {
        statusEl.textContent = 'Upload failed (connection error)';
        statusEl.style.color = 'var(--red)';
      };

      var formData = new FormData();
      formData.append('file', file);
      xhr.open('POST', '/api/update?type=' + type);
      var password = document.getElementById('ota-password').value;
      xhr.setRequestHeader('Authorization', 'Basic ' + btoa('admin:' + password));
      xhr.send(formData);
    }

    var btnFw = document.getElementById('btn-upload-fw');
    if (btnFw) btnFw.addEventListener('click', function() {
      uploadFile('ota-firmware', 'firmware');
    });


  }

  // ============================================================
  // ===== Page navigation (Overview / History / Setup / System) =====
  // ============================================================
  function initKeyboardTabs() {
    document.querySelectorAll('[role="tablist"]').forEach(function(list) {
      var tabs=Array.from(list.querySelectorAll('[role="tab"]'));
      tabs.forEach(function(tab,i) {
        var active=tab.classList.contains('active');tab.setAttribute('aria-selected',String(active));tab.tabIndex=active?0:-1;
        tab.addEventListener('keydown',function(e){
          var next=e.key==='Home'?0:e.key==='End'?tabs.length-1:e.key==='ArrowRight'?(i+1)%tabs.length:e.key==='ArrowLeft'?(i+tabs.length-1)%tabs.length:-1;
          if(next<0)return;e.preventDefault();tabs[next].click();tabs[next].focus();
        });
      });
    });
  }

  function initPageNav() {
    var tabs = document.querySelectorAll('.page-tab[data-page]');
    function activate(page) {
      tabs.forEach(function(t) { var selected=t.getAttribute('data-page')===page; t.classList.toggle('active',selected); t.setAttribute('aria-selected',String(selected));t.tabIndex=selected?0:-1; });
      document.querySelectorAll('.page-section').forEach(function(s) {
        s.classList.toggle('active', s.getAttribute('data-page') === page);
      });
      // Resize charts on the active page (Chart.js needs this when canvases were display:none)
      if (page === 'history') {
        var activeTab = document.querySelector('.seg .tab.active');
        if (activeTab) applyHistoryMode(activeTab.getAttribute('data-tab'));
      } else if (page === 'system') {
        if (effChart) effChart.resize();
        if (noiseChart) noiseChart.resize();
        if (precisionChart) precisionChart.resize();
      } else if (page === 'overview') {
        if (sparkKhChart) sparkKhChart.resize();
        if (sparkPhChart) sparkPhChart.resize();
      }
    }
    tabs.forEach(function(t) {
      t.addEventListener('click', function() {
        var page = t.getAttribute('data-page');
        activate(page);
        try { history.replaceState(null, '', '#' + page); } catch(e) {}
      });
    });
    // Initial page from hash, or default to overview
    var initial = (location.hash || '').replace('#', '');
    if (['overview','history','setup','system'].indexOf(initial)<0) initial = 'overview';
    activate(initial);
    window.addEventListener('hashchange', function() {
      var p = (location.hash || '').replace('#', '') || 'overview';
      if (['overview','history','setup','system'].indexOf(p)>=0) activate(p);
    });

    // Tap the time in the "Next measurement" card → Setup → Schedule accordion.
    // Card itself is no longer the link (it now hosts a Measure button at the bottom);
    // only the time text is clickable.
    var nextMeasLink = document.getElementById('next-meas-link');
    function openSchedule(e) {
      if (e) e.preventDefault();
      activate('setup');
      try { history.replaceState(null, '', '#setup'); } catch(err) {}
      var schedAcc = document.querySelector('[data-acc="sched"]');
      if (schedAcc) schedAcc.open = true;
      if (schedAcc && schedAcc.scrollIntoView) schedAcc.scrollIntoView({behavior: 'smooth', block: 'start'});
    }
    if (nextMeasLink) {
      nextMeasLink.addEventListener('click', openSchedule);
    }

    initHclEdit();
  }

  // Tap HCl card → inline edit the volume (replaces #val-hcl span with a number input).
  // Skips if the tap landed on a button (Fill) so the action button keeps its own behavior.
  function initHclEdit() {
    var edit=document.getElementById('edit-hcl'),panel=document.getElementById('hcl-editor'),input=document.getElementById('cfg-hcl_volume');
    edit.addEventListener('click',function(){panel.hidden=!panel.hidden;if(!panel.hidden)input.focus();});
    document.getElementById('cancel-hcl').addEventListener('click',function(){
      if(pendingSaves.hcl_volume){clearTimeout(pendingSaves.hcl_volume.timer);delete pendingSaves.hcl_volume;}
      input._uiDirty=false;input._revision=(input._revision||0)+1;
      input.value=Number.isFinite(hclDeviceValue)?hclDeviceValue:'';
      showConfigFeedback(input,'Current device value. A previously sent save may still apply.');
      document.getElementById('cancel-hcl').textContent='Cancel';panel.hidden=true;
    });
  }

  // ============================================================
  // ===== Live measurement banner =====
  // ============================================================
  function showLiveBanner(active, kind) {
    var banner = document.getElementById('live-banner');
    if (!banner) return;
    if (active) {
      // Once a phase is known, refreshLiveBannerProgress owns the label so it
      // doesn't flip-flop with every state broadcast. Use the generic
      // "Measuring KH…" only as a placeholder before the first phase arrives.
      if (measPhase > 0) {
        refreshLiveBannerProgress();
      } else {
        var label = document.getElementById('live-banner-label');
        if (label) label.textContent = 'Measuring ' + (kind || 'KH') + '…';
      }
      banner.classList.add('active');
    } else {
      // Share the same hide-with-grace path as non-measurement ops, so an
      // operation that starts immediately after a measurement ends doesn't
      // get its banner yanked out from under it by the trailing timer.
      scheduleBannerHide();
    }
  }
  function initLiveBanner() {
    var banner = document.getElementById('live-banner');
    if (!banner) return;
    banner.addEventListener('click', function() {
      // Switch to History → Live
      var liveTab = document.querySelector('.seg .tab[data-tab="live"]');
      var pageBtn = document.querySelector('.page-tab[data-page="history"]');
      if (pageBtn) pageBtn.click();
      if (liveTab) liveTab.click();
    });
  }

  // ============================================================
  // ===== Hero sparks (small charts on Overview) =====
  // ============================================================
  function initHeroSparks() {
    var sparkOpts = {
      responsive: true, maintainAspectRatio: false, animation: false,
      plugins: { legend: { display: false }, tooltip: { enabled: false } },
      scales: {
        x: { type: 'linear', display: false, offset: false },
        y: { display: false, offset: false }
      },
      elements: { point: { radius: 0 } }
    };
    var khEl = document.getElementById('spark-kh');
    if (khEl) {
      sparkKhChart = new Chart(khEl, {
        type: 'line',
        data: { datasets: [
          { data: [], borderColor: 'rgba(10,132,255,0.95)', borderWidth: 2, showLine: true, cubicInterpolationMode: 'monotone', tension: 0.4, fill: false },
          { data: [], borderColor: 'rgba(255,159,10,0.6)', borderDash: [4,3], borderWidth: 1.5, showLine: true, fill: false }
        ] },
        options: sparkOpts
      });
    }
    var phEl = document.getElementById('spark-ph');
    if (phEl) {
      sparkPhChart = new Chart(phEl, {
        type: 'line',
        data: { datasets: [
          { data: [], borderColor: 'rgba(48,209,88,0.95)', borderWidth: 2, showLine: true, cubicInterpolationMode: 'monotone', tension: 0.4, fill: false }
        ] },
        options: sparkOpts
      });
    }
  }
  function smoothSeries(data) {
    if (!data || data.length < 2) return [];
    // Match the History KH chart: honor user's smooth-halflife override, else auto.
    var hlInp = document.getElementById('ui-smooth-halflife');
    var hlVal = hlInp ? parseFloat(hlInp.value) : 0;
    var spanH = (data[data.length - 1][0] - data[0][0]) / 3600;
    var halfLife = (hlVal > 0) ? hlVal : Math.max(2, Math.min(24, spanH / 8));
    var fwd = [data[0][1]];
    for (var i = 1; i < data.length; i++) {
      var dtH = (data[i][0] - data[i-1][0]) / 3600;
      var alpha = 1 - Math.pow(0.5, dtH / halfLife);
      fwd.push(alpha * data[i][1] + (1 - alpha) * fwd[i-1]);
    }
    var bwd = new Array(data.length);
    bwd[data.length - 1] = data[data.length - 1][1];
    for (var i = data.length - 2; i >= 0; i--) {
      var dtH2 = (data[i+1][0] - data[i][0]) / 3600;
      var alpha2 = 1 - Math.pow(0.5, dtH2 / halfLife);
      bwd[i] = alpha2 * data[i][1] + (1 - alpha2) * bwd[i+1];
    }
    var out = [];
    for (var i = 0; i < data.length; i++) {
      out.push({ x: data[i][0], y: (fwd[i] + bwd[i]) / 2 });
    }
    return out;
  }
  function lastNDays(data, days) {
    if (!data || data.length === 0) return data || [];
    var cutoff = data[data.length - 1][0] - days * 86400;
    var out = [];
    for (var i = 0; i < data.length; i++) {
      if (data[i][0] >= cutoff) out.push(data[i]);
    }
    return out;
  }
  function setSparkRange(minId, maxId, smoothed, decimals) {
    if (!smoothed || smoothed.length === 0) return;
    var ys = smoothed.map(function(p) { return p.y; });
    var mn = Math.min.apply(null, ys);
    var mx = Math.max.apply(null, ys);
    setText(minId, mn.toFixed(decimals));
    setText(maxId, mx.toFixed(decimals));
  }
  function renderHeroKhSpark() {
    if (!sparkKhChart) return;
    if (!sparkKhData || sparkKhData.length < 2) {
      sparkKhChart.data.datasets[0].data=(sparkKhData||[]).map(function(p){return{x:p[0],y:p[1]};});
      sparkKhChart.data.datasets[1].data=[];sparkKhChart.update('none');
      setText('spark-kh-min',sparkKhData && sparkKhData.length?sparkKhData[0][1].toFixed(1):'--');
      setText('spark-kh-max',sparkKhData && sparkKhData.length?sparkKhData[0][1].toFixed(1):'--');return;
    }
    var window = lastNDays(sparkKhData, 7);
    if (window.length < 2) window = sparkKhData;
    var smoothed = smoothSeries(window);
    sparkKhChart.data.datasets[0].data = smoothed;
    // Trend line — same server slope/intercept as the main chart
    var trend = [];
    if (!isNaN(serverSlope) && !isNaN(serverIntercept) && serverSlopeT0 > 0) {
      var first = window[0][0];
      var last = window[window.length - 1][0];
      trend = [
        { x: first, y: serverSlope * ((first - serverSlopeT0) / 86400) + serverIntercept },
        { x: last,  y: serverSlope * ((last  - serverSlopeT0) / 86400) + serverIntercept }
      ];
    }
    sparkKhChart.data.datasets[1].data = trend;
    sparkKhChart.update('none');
    setSparkRange('spark-kh-min', 'spark-kh-max', smoothed, 1);
  }
  function renderHeroPhSpark() {
    if (!sparkPhChart) return;
    if (!sparkPhData || sparkPhData.length < 2) {
      sparkPhChart.data.datasets[0].data=(sparkPhData||[]).map(function(p){return{x:p[0],y:p[1]};});sparkPhChart.update('none');
      setText('spark-ph-min',sparkPhData && sparkPhData.length?sparkPhData[0][1].toFixed(2):'--');
      setText('spark-ph-max',sparkPhData && sparkPhData.length?sparkPhData[0][1].toFixed(2):'--');return;
    }
    var window = lastNDays(sparkPhData, 7);
    if (window.length < 2) window = sparkPhData;
    var smoothed = smoothSeries(window);
    sparkPhChart.data.datasets[0].data = smoothed;
    sparkPhChart.update('none');
    setSparkRange('spark-ph-min', 'spark-ph-max', smoothed, 2);
  }

  // ============================================================
  // ===== Status pills, trend arrow, network status, alerts =====
  // ============================================================
  function setKhStatusPill(kh) {
    var p = document.getElementById('kh-status-pill');
    if (!p) return;
    p.classList.remove('ok','warn','alert');
    if (!kh || kh <= 0) { p.querySelector('span:not(.dot)') ? null : null; p.innerHTML = '<span class="dot"></span>--'; return; }
    var cls = (kh >= 7 && kh <= 11) ? 'ok' : (kh >= 6 && kh <= 13) ? 'warn' : 'alert';
    var label = (cls === 'ok') ? 'in range' : (cls === 'warn') ? 'check' : 'out of range';
    p.classList.add(cls);
    p.innerHTML = '<span class="dot"></span>' + label;
  }
  function setPhStatusPill(ph) {
    var p = document.getElementById('ph-status-pill');
    if (!p) return;
    p.classList.remove('ok','warn','alert');
    if (!ph || ph <= 0) { p.innerHTML = '<span class="dot"></span>--'; return; }
    var cls = (ph >= 7.8 && ph <= 8.5) ? 'ok' : (ph >= 7.4 && ph <= 8.7) ? 'warn' : 'alert';
    var label = (cls === 'ok') ? 'in range' : (cls === 'warn') ? 'check' : 'out of range';
    p.classList.add(cls);
    p.innerHTML = '<span class="dot"></span>' + label;
  }
  function setKhTrendArrow(slope) {
    var meta = document.getElementById('kh-trend-meta');
    if (!meta) return;
    var arrow = '—'; // em-dash
    if (!isNaN(slope) && Math.abs(slope) > 0.005) arrow = (slope > 0) ? '↑' : '↓';
    meta.firstChild && (meta.firstChild.nodeValue = arrow + ' ');
  }
  function updateNetworkStatus(d) {
    var el = document.getElementById('sys-stat-network');
    if (!el) return;
    el.classList.remove('ok','warn','alert');
    var stText = el.querySelector('span:last-child');
    var both = (d.wifiOk && d.mqttOk);
    var some = (d.wifiOk || d.mqttOk);
    var cls = both ? 'ok' : some ? 'warn' : 'alert';
    var label = both ? 'OK' : some ? (d.wifiOk ? 'WiFi only' : 'MQTT only') : 'Offline';
    el.classList.add(cls);
    if (stText) stText.textContent = label;
  }
  // Alerts strip — accumulate from various state updates, dedup by key
  var _alertState = { hcl: false, probe: false, calOld: false, motor: false, failed: false, storage: false, stale: false, sensor: false };
  function updateAlerts(d) {
    var alerts = document.getElementById('alerts');
    if (!alerts) return;
    [['motor_fault','motor'],['measurement_failed','failed'],['storage_fault','storage'],['measurementStale','stale']].forEach(function(pair){if(d[pair[0]]!==undefined)_alertState[pair[1]]=!!d[pair[0]];});
    if(d.phSensorReady!==undefined)_alertState.sensor=!d.phSensorReady;
    if (d.hclVol !== undefined) _alertState.hcl = (d.hclVol >= 0 && d.hclVol < 200);
    if (d.probeHealth !== undefined) _alertState.probe = (d.probeHealth === 'Replace');
    if (d.calAge !== undefined) _alertState.calOld = (d.calAge >= 30);
    var html = '';
    [['motor','Pump fault — check System before measuring'],['failed','Latest KH test failed — accepted value is unchanged'],['storage','Storage fault — export evidence and check free space'],['sensor','Selected pH sensor unavailable — measurement blocked'],['stale','Accepted KH is stale or its timestamp is unavailable']].forEach(function(pair){if(_alertState[pair[0]])html+='<div class="alert alert-red"><span class="a-dot"></span><span class="a-text">'+pair[1]+'</span></div>';});
    if (_alertState.hcl) html += '<div class="alert alert-red"><span class="a-dot"></span><span class="a-text">HCl tank low — refill soon</span></div>';
    if (_alertState.probe) html += '<div class="alert alert-red"><span class="a-dot"></span><span class="a-text">pH probe needs replacement</span></div>';
    if (_alertState.calOld) html += '<div class="alert warn"><span class="a-dot"></span><span class="a-text">pH calibration is over 30 days old</span></div>';
    alerts.innerHTML = html;
  }
  function fmtAgo(sec) {
    if (sec < 60) return sec + 's ago';
    if (sec < 3600) return Math.floor(sec/60) + 'm ago';
    if (sec < 86400) return Math.floor(sec/3600) + 'h ago';
    return Math.floor(sec/86400) + 'd ago';
  }

  function init() {
    initCharts();
    initHeroSparks();
    initKHLayers();
    initTabs();
    initPageNav();
    initKeyboardTabs();
    initLiveBanner();
    initButtons();
    initConfigInputs();
    // Smooth half-life UI-only setting (localStorage)
    var hlInp = document.getElementById('ui-smooth-halflife');
    if (hlInp) {
      try { var stored = localStorage.getItem('smoothHalfLife'); if (stored !== null) hlInp.value = stored; } catch(e) {}
      hlInp.addEventListener('change', function() {
        try { localStorage.setItem('smoothHalfLife', hlInp.value); } catch(e) {}
        renderKHChart();
        // Brief save feedback
        var fb = hlInp.parentNode.querySelector('.save-fb');
        if (!fb) {
          fb = document.createElement('span');
          fb.className = 'save-fb';
          fb.style.cssText = 'font-size:.75em;color:#30d158;margin-left:6px;transition:opacity .4s';
          hlInp.parentNode.appendChild(fb);
        }
        fb.textContent = 'Saved';
        fb.style.opacity = '1';
        clearTimeout(fb._t);
        fb._t = setTimeout(function() { fb.style.opacity = '0'; }, 1500);
      });
    }
    initSchedule();
    initMotorDiag();
    initHWDiag();
    restoreDiagResults();
    initOTAUpload();
    applyControlState();
    setInterval(updateFreshness,30000);
    connect();
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();
