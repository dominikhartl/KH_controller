#include "ha_discovery.h"
#include "config_store.h"
#include "scheduler.h"
#include "wifi_manager.h"
#include "web_server.h"
#include "measurement.h"
#include "motors.h"
#include "temperature.h"
#include <config.h>
#include <ArduinoJson.h>

extern char deviceName[];
#include <time.h>
#include <math.h>

// Config state topics
char topicCfgTitVol[60];
char topicCfgSamVol[60];
char topicCfgCorrF[60];
char topicCfgHclMol[60];
char topicCfgHclVol[60];
char topicCfgCalDrops[60];
char topicCfgFastPH[60];
char topicCfgEpMethod[60];
char topicCfgMinStartPH[60];
char topicCfgStabTimeout[60];
char topicCfgSched[8][60];
char topicCfgSchedMode[60];
char topicCfgIntervalHours[60];
char topicCfgAnchorTime[60];
char topicCfgMeasTemp[60];
char topicDiagnostics[60];
char topicMeasuring[60];
char topicNextMeas[60];

// Set command topics
static char topicCfgTitVolSet[60];
static char topicCfgCorrFSet[60];
static char topicCfgHclMolSet[60];
static char topicCfgHclVolSet[60];
static char topicCfgCalDropsSet[60];
static char topicCfgFastPHSet[60];
static char topicCfgEpMethodSet[60];
static char topicCfgMinStartPHSet[60];
static char topicCfgStabTimeoutSet[60];
static char topicCfgSchedSet[8][60];
static char topicCfgSchedModeSet[60];
static char topicCfgIntervalHoursSet[60];
static char topicCfgMeasTempSet[60];
static char topicCfgAnchorTimeSet[60];

static const char* availability_topic = nullptr;
static char availTopic[60];
static char deviceIdLower[32]; // lowercase deviceName for HA discovery paths

static void initTopics() {
  strncpy(deviceIdLower, deviceName, sizeof(deviceIdLower) - 1);
  deviceIdLower[sizeof(deviceIdLower) - 1] = '\0';
  for (char* p = deviceIdLower; *p; p++) *p = tolower(*p);

  snprintf(availTopic, sizeof(availTopic), "%s/availability", deviceName);
  availability_topic = availTopic;

  snprintf(topicCfgTitVol, sizeof(topicCfgTitVol), "%s/config/titration_vol", deviceName);
  snprintf(topicCfgSamVol, sizeof(topicCfgSamVol), "%s/config/sample_vol", deviceName);
  snprintf(topicCfgCorrF, sizeof(topicCfgCorrF), "%s/config/correction_factor", deviceName);
  snprintf(topicCfgHclMol, sizeof(topicCfgHclMol), "%s/config/hcl_molarity", deviceName);
  snprintf(topicCfgHclVol, sizeof(topicCfgHclVol), "%s/config/hcl_volume", deviceName);
  snprintf(topicCfgCalDrops, sizeof(topicCfgCalDrops), "%s/config/cal_drops", deviceName);
  snprintf(topicCfgTitVolSet, sizeof(topicCfgTitVolSet), "%s/config/titration_vol/set", deviceName);
  snprintf(topicCfgCorrFSet, sizeof(topicCfgCorrFSet), "%s/config/correction_factor/set", deviceName);
  snprintf(topicCfgHclMolSet, sizeof(topicCfgHclMolSet), "%s/config/hcl_molarity/set", deviceName);
  snprintf(topicCfgHclVolSet, sizeof(topicCfgHclVolSet), "%s/config/hcl_volume/set", deviceName);
  snprintf(topicCfgCalDropsSet, sizeof(topicCfgCalDropsSet), "%s/config/cal_drops/set", deviceName);
  snprintf(topicCfgFastPH, sizeof(topicCfgFastPH), "%s/config/fast_ph", deviceName);
  snprintf(topicCfgFastPHSet, sizeof(topicCfgFastPHSet), "%s/config/fast_ph/set", deviceName);
  snprintf(topicCfgEpMethod, sizeof(topicCfgEpMethod), "%s/config/endpoint_method", deviceName);
  snprintf(topicCfgEpMethodSet, sizeof(topicCfgEpMethodSet), "%s/config/endpoint_method/set", deviceName);
  snprintf(topicCfgMinStartPH, sizeof(topicCfgMinStartPH), "%s/config/min_start_ph", deviceName);
  snprintf(topicCfgMinStartPHSet, sizeof(topicCfgMinStartPHSet), "%s/config/min_start_ph/set", deviceName);
  snprintf(topicCfgStabTimeout, sizeof(topicCfgStabTimeout), "%s/config/stab_timeout", deviceName);
  snprintf(topicCfgStabTimeoutSet, sizeof(topicCfgStabTimeoutSet), "%s/config/stab_timeout/set", deviceName);
  snprintf(topicCfgMeasTemp, sizeof(topicCfgMeasTemp), "%s/config/meas_temp", deviceName);
  snprintf(topicCfgMeasTempSet, sizeof(topicCfgMeasTempSet), "%s/config/meas_temp/set", deviceName);
  snprintf(topicDiagnostics, sizeof(topicDiagnostics), "%s/diagnostics", deviceName);
  snprintf(topicMeasuring, sizeof(topicMeasuring), "%s/measuring", deviceName);
  snprintf(topicNextMeas, sizeof(topicNextMeas), "%s/next_measurement", deviceName);

  for (int i = 0; i < 8; i++) {
    snprintf(topicCfgSched[i], sizeof(topicCfgSched[i]), "%s/config/sched_%d", deviceName, i);
    snprintf(topicCfgSchedSet[i], sizeof(topicCfgSchedSet[i]), "%s/config/sched_%d/set", deviceName, i);
  }

  snprintf(topicCfgSchedMode, sizeof(topicCfgSchedMode), "%s/config/sched_mode", deviceName);
  snprintf(topicCfgSchedModeSet, sizeof(topicCfgSchedModeSet), "%s/config/sched_mode/set", deviceName);
  snprintf(topicCfgIntervalHours, sizeof(topicCfgIntervalHours), "%s/config/interval_hours", deviceName);
  snprintf(topicCfgIntervalHoursSet, sizeof(topicCfgIntervalHoursSet), "%s/config/interval_hours/set", deviceName);
  snprintf(topicCfgAnchorTime, sizeof(topicCfgAnchorTime), "%s/config/anchor_time", deviceName);
  snprintf(topicCfgAnchorTimeSet, sizeof(topicCfgAnchorTimeSet), "%s/config/anchor_time/set", deviceName);
}

// Helper: convert minutes from midnight to "HH:MM" string
static void minsToTimeStr(uint16_t mins, char* buf, size_t len) {
  snprintf(buf, len, "%02d:%02d", mins / 60, mins % 60);
}

// Helper: convert "HH:MM" string to minutes from midnight
static uint16_t timeStrToMins(const char* str) {
  int h = 0, m = 0;
  if (sscanf(str, "%d:%d", &h, &m) != 2) return 0;
  return (uint16_t)(h * 60 + m);
}

static void addDeviceBlock(JsonObject& doc) {
  JsonObject dev = doc["dev"].to<JsonObject>();
  JsonArray ids = dev["ids"].to<JsonArray>();
  ids.add(deviceIdLower);
  dev["name"] = deviceName;
  dev["mf"] = "DIY";
  dev["mdl"] = deviceName;
  dev["sw"] = FW_VERSION;
  char cuBuf[64];
  snprintf(cuBuf, sizeof(cuBuf), "http://%s.local/", deviceIdLower);
  dev["cu"] = cuBuf;
}

// Cooperative wait that services MQTT during the gap so the TCP buffer drains.
// Plain delay() blocks PubSubClient::loop() and lets the TCP buffer back up,
// which is the actual failure mode during the discovery burst.
static void mqttPacedDelay(unsigned long ms) {
  unsigned long end = millis() + ms;
  while (millis() < end) {
    mqttManager.getClient().loop();
    delay(10);
  }
}

static void publishDiscoveryPayload(const char* discoveryTopic, JsonDocument& doc) {
  char buf[768];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  bool ok = mqttManager.publish(discoveryTopic, buf, true);
  if (!ok) {
    // Retry once — TCP buffer may be full from rapid discovery burst
    mqttPacedDelay(200);
    ok = mqttManager.publish(discoveryTopic, buf, true);
    if (!ok) {
      Serial.printf("HA Discovery FAILED: %s (len=%u)\n", discoveryTopic, (unsigned)len);
    }
  }
  mqttPacedDelay(150);  // pace burst so HA broker / TCP buffer can drain
}

// Common header for all entity discovery payloads: sets name, uniq_id, avty_t.
// The uid buffer must outlive `doc` (ArduinoJson stores the pointer, not a copy).
static void beginDiscoveryPayload(JsonDocument& doc, const char* id, const char* name,
                                   char* uidOut, size_t uidLen) {
  snprintf(uidOut, uidLen, "%s_%s", deviceIdLower, id);
  doc["name"] = name;
  doc["uniq_id"] = uidOut;
  doc["avty_t"] = availability_topic;
}

// Common footer: attach device block, publish to homeassistant/<entityType>/<deviceId>/<id>/config.
static void finishDiscoveryPayload(JsonDocument& doc, const char* entityType, const char* id) {
  JsonObject root = doc.as<JsonObject>();
  addDeviceBlock(root);
  char discTopic[128];
  snprintf(discTopic, sizeof(discTopic), "homeassistant/%s/%s/%s/config", entityType, deviceIdLower, id);
  publishDiscoveryPayload(discTopic, doc);
}

static void publishSensorDiscovery(const char* id, const char* name, const char* statTopic,
                                    const char* unit, const char* devClass,
                                    const char* valTpl, const char* entityCat,
                                    const char* statClass = "measurement") {
  JsonDocument doc;
  char uid[64];
  beginDiscoveryPayload(doc, id, name, uid, sizeof(uid));
  doc["stat_t"] = statTopic;
  if (unit) doc["unit_of_meas"] = unit;
  if (devClass) doc["dev_cla"] = devClass;
  if (valTpl) doc["val_tpl"] = valTpl;
  if (entityCat) doc["ent_cat"] = entityCat;
  if (statClass) doc["stat_cla"] = statClass;
  finishDiscoveryPayload(doc, "sensor", id);
}

static void publishNumberDiscovery(const char* id, const char* name,
                                    const char* statTopic, const char* cmdTopic,
                                    float minVal, float maxVal, float step,
                                    const char* unit) {
  JsonDocument doc;
  char uid[64];
  beginDiscoveryPayload(doc, id, name, uid, sizeof(uid));
  doc["stat_t"] = statTopic;
  doc["cmd_t"] = cmdTopic;
  doc["min"] = minVal;
  doc["max"] = maxVal;
  doc["step"] = step;
  if (unit) doc["unit_of_meas"] = unit;
  doc["mode"] = "box";
  doc["ent_cat"] = "config";
  finishDiscoveryPayload(doc, "number", id);
}

static void publishButtonDiscovery(const char* id, const char* name,
                                    const char* cmdTopic, const char* payload,
                                    const char* entityCat) {
  JsonDocument doc;
  char uid[64];
  beginDiscoveryPayload(doc, id, name, uid, sizeof(uid));
  doc["cmd_t"] = cmdTopic;
  doc["pl_prs"] = payload;
  if (entityCat) doc["ent_cat"] = entityCat;
  finishDiscoveryPayload(doc, "button", id);
}

static void publishSelectDiscovery(const char* id, const char* name,
                                    const char* statTopic, const char* cmdTopic,
                                    const char** options, uint8_t optCount) {
  JsonDocument doc;
  char uid[64];
  beginDiscoveryPayload(doc, id, name, uid, sizeof(uid));
  doc["stat_t"] = statTopic;
  doc["cmd_t"] = cmdTopic;
  doc["ent_cat"] = "config";
  JsonArray opts = doc["options"].to<JsonArray>();
  for (uint8_t i = 0; i < optCount; i++) opts.add(options[i]);
  finishDiscoveryPayload(doc, "select", id);
}

void publishAllDiscovery() {
  initTopics();

  char cmdTopic[50];
  snprintf(cmdTopic, sizeof(cmdTopic), "%s/cmd", deviceName);
  char khValueTopic[50];
  snprintf(khValueTopic, sizeof(khValueTopic), "%s/kh_value", deviceName);
  char startPhTopic[50];
  snprintf(startPhTopic, sizeof(startPhTopic), "%s/startPH", deviceName);
  char mesPhTopic[50];
  snprintf(mesPhTopic, sizeof(mesPhTopic), "%s/mes_pH", deviceName);
  char errorTopic[50];
  snprintf(errorTopic, sizeof(errorTopic), "%s/error", deviceName);
  char messageTopic[50];
  snprintf(messageTopic, sizeof(messageTopic), "%s/message", deviceName);

  // Sensors
  publishSensorDiscovery("khv3_kh", "KH", khValueTopic, "dKH", nullptr, nullptr, nullptr);
  { char smoothTopic[50];
    snprintf(smoothTopic, sizeof(smoothTopic), "%s/kh_smooth", deviceName);
    publishSensorDiscovery("khv3_kh_smooth", "KH Smoothed", smoothTopic, "dKH", nullptr, nullptr, nullptr);
  }
  publishSensorDiscovery("khv3_ph", "pH", startPhTopic, "pH", nullptr, nullptr, nullptr);
  { char confTopic[50];
    snprintf(confTopic, sizeof(confTopic), "%s/confidence", deviceName);
    publishSensorDiscovery("khv3_confidence", "Measurement Confidence", confTopic, nullptr, nullptr, nullptr, "diagnostic");
  }
  { char slopeTopic[50];
    snprintf(slopeTopic, sizeof(slopeTopic), "%s/kh_slope", deviceName);
    publishSensorDiscovery("khv3_kh_slope", "KH Trend", slopeTopic, "dKH/day", nullptr, nullptr, nullptr);
  }
  { char devTopic[50];
    snprintf(devTopic, sizeof(devTopic), "%s/kh_deviation", deviceName);
    publishSensorDiscovery("khv3_kh_deviation", "KH Deviation", devTopic, "dKH", nullptr, nullptr, "diagnostic");
  }
  // Quality metrics
  { char t[50]; snprintf(t, sizeof(t), "%s/gran_r2", deviceName);
    publishSensorDiscovery("khv3_gran_r2", "Gran R\u00b2", t, nullptr, nullptr, nullptr, "diagnostic"); }
  // KH CI sensor removed — user preference

  publishSensorDiscovery("khv3_mes_ph", "Measured pH", mesPhTopic, "pH", nullptr, nullptr, nullptr);
  publishSensorDiscovery("khv3_rssi", "WiFi Signal", topicDiagnostics, "dBm", "signal_strength",
                          "{{ value_json.rssi }}", "diagnostic");
  publishSensorDiscovery("khv3_uptime", "Uptime", topicDiagnostics, "s", "duration",
                          "{{ value_json.uptime }}", "diagnostic");

  // Probe health sensors
  publishSensorDiscovery("khv3_probe_asym", "Probe Asymmetry", topicDiagnostics, "%", nullptr,
                          "{{ value_json.probe_asymmetry }}", "diagnostic");
  publishSensorDiscovery("khv3_cal_age", "Calibration Age", topicDiagnostics, "d", nullptr,
                          "{{ value_json.cal_age }}", "diagnostic");
  // Sample/Titration Pump Cal Age sensors removed — user preference
  publishSensorDiscovery("khv3_water_temp", "Water Temperature", topicDiagnostics, "°C", "temperature",
                          "{{ value_json.water_temp }}", nullptr);

  // Probe health text sensor (no unit, no state_class)
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_probe_health", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Probe Health";
    doc["stat_t"] = topicDiagnostics;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["val_tpl"] = "{{ value_json.probe_health }}";
    doc["ent_cat"] = "diagnostic";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/sensor/%s/probe_health/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Text sensors (no unit, no state_class)
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_error", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Last Error";
    doc["stat_t"] = errorTopic;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["ent_cat"] = "diagnostic";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/sensor/%s/error/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_message", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Last Message";
    doc["stat_t"] = messageTopic;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["ent_cat"] = "diagnostic";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/sensor/%s/message/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Binary sensor - connectivity
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_connectivity", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Connectivity";
    doc["stat_t"] = availability_topic;
    doc["uniq_id"] = uid;
    doc["dev_cla"] = "connectivity";
    doc["pl_on"] = "online";
    doc["pl_off"] = "offline";
    doc["ent_cat"] = "diagnostic";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/binary_sensor/%s/connectivity/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Binary sensor - KH deviation alert (problem class)
  {
    char alertTopic[50];
    snprintf(alertTopic, sizeof(alertTopic), "%s/kh_deviation_alert", deviceName);
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_kh_deviation_alert", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "KH Deviation Alert";
    doc["stat_t"] = alertTopic;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["dev_cla"] = "problem";
    doc["pl_on"] = "ALERT";
    doc["pl_off"] = "OK";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/binary_sensor/%s/kh_deviation_alert/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Stale entity cleanup removed — all old entities already purged from HA

  // Number inputs
  publishNumberDiscovery("khv3_tit_vol", "Titration Volume",
                          topicCfgTitVol, topicCfgTitVolSet, 0.1, 50.0, 0.1, "mL");
  // Sample volume is read-only — computed from pump calibration (revs / revsPerML)
  publishSensorDiscovery("khv3_sam_vol", "Sample Volume",
                          topicCfgSamVol, "mL", nullptr, nullptr, "config", nullptr);
  publishNumberDiscovery("khv3_corr_f", "Correction Factor",
                          topicCfgCorrF, topicCfgCorrFSet, 0.5, 2.0, 0.01, nullptr);
  publishNumberDiscovery("khv3_hcl_mol", "HCl Molarity",
                          topicCfgHclMol, topicCfgHclMolSet, 0.001, 1.0, 0.001, "mol/L");
  publishNumberDiscovery("khv3_hcl_vol", "HCl Volume",
                          topicCfgHclVol, topicCfgHclVolSet, 0, 5000, 1, "mL");
  publishNumberDiscovery("khv3_cal_drops", "Titration Cal Revolutions",
                          topicCfgCalDrops, topicCfgCalDropsSet, 10, 200, 1, "rev");
  publishNumberDiscovery("khv3_fast_ph", "Fast Phase pH",
                          topicCfgFastPH, topicCfgFastPHSet, 4.5, 7.0, 0.1, "pH");
  publishNumberDiscovery("khv3_min_start_ph", "Min Start pH",
                          topicCfgMinStartPH, topicCfgMinStartPHSet, 6.0, 9.0, 0.1, "pH");
  publishNumberDiscovery("khv3_stab_timeout", "Stabilization Timeout",
                          topicCfgStabTimeout, topicCfgStabTimeoutSet, 500, 5000, 100, "ms");
  publishNumberDiscovery("khv3_meas_temp", "Measurement Temperature",
                          topicCfgMeasTemp, topicCfgMeasTempSet, 0.0, 40.0, 0.5, "°C");

  {
    const char* epOpts[] = {"Gran", "Fixed"};
    publishSelectDiscovery("khv3_ep_method", "Endpoint Method",
                            topicCfgEpMethod, topicCfgEpMethodSet,
                            epOpts, 2);
  }

  // Schedule text inputs (HH:MM format)
  for (int i = 0; i < 8; i++) {
    char id[20], name[30], uid[64];
    snprintf(id, sizeof(id), "sched_%d", i);
    snprintf(uid, sizeof(uid), "%s_sched_%d", deviceIdLower, i);
    snprintf(name, sizeof(name), "Schedule %d", i + 1);

    JsonDocument doc;
    doc["name"] = name;
    doc["stat_t"] = topicCfgSched[i];
    doc["cmd_t"] = topicCfgSchedSet[i];
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["pattern"] = "^([01]?[0-9]|2[0-3]):[0-5][0-9]$";
    doc["ent_cat"] = "config";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);

    char discTopic[128];
    snprintf(discTopic, sizeof(discTopic), "homeassistant/text/%s/%s/config", deviceIdLower, id);
    publishDiscoveryPayload(discTopic, doc);
  }

  // Schedule mode select
  {
    const char* modeOpts[] = {"custom", "interval", "never"};
    publishSelectDiscovery("khv3_sched_mode", "Schedule Mode",
                            topicCfgSchedMode, topicCfgSchedModeSet,
                            modeOpts, 3);
  }

  // Interval hours select
  {
    const char* intOpts[] = {"1", "2", "3", "4", "6", "8", "12", "24"};
    publishSelectDiscovery("khv3_interval_hours", "Interval Hours",
                            topicCfgIntervalHours, topicCfgIntervalHoursSet,
                            intOpts, 8);
  }

  // Anchor time text input
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_anchor_time", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Anchor Time";
    doc["stat_t"] = topicCfgAnchorTime;
    doc["cmd_t"] = topicCfgAnchorTimeSet;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["pattern"] = "^([01]?[0-9]|2[0-3]):[0-5][0-9]$";
    doc["ent_cat"] = "config";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/text/%s/anchor_time/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Buttons
  publishButtonDiscovery("khv3_btn_kh", "Measure KH", cmdTopic, "k", nullptr);
  publishButtonDiscovery("khv3_btn_ph", "Measure pH", cmdTopic, "p", nullptr);
  publishButtonDiscovery("khv3_btn_sample", "Wash Sample", cmdTopic, "s", "diagnostic");
  publishButtonDiscovery("khv3_btn_titration", "Calibrate Titration Pump", cmdTopic, "t", "config");
  publishButtonDiscovery("khv3_btn_fill", "Fill HCl", cmdTopic, "f", nullptr);
  // "Measure Voltage" removed — debug-only function not in web UI
  publishButtonDiscovery("khv3_btn_cal4", "Calibrate pH 4", cmdTopic, "4", "config");
  publishButtonDiscovery("khv3_btn_cal7", "Calibrate pH 7", cmdTopic, "7", "config");
  publishButtonDiscovery("khv3_btn_cal10", "Calibrate pH 10", cmdTopic, "10", "config");
  publishButtonDiscovery("khv3_btn_restart", "Restart", cmdTopic, "o", nullptr);
  publishButtonDiscovery("khv3_btn_abort", "Abort Measurement", cmdTopic, "abort", nullptr);
  publishButtonDiscovery("khv3_btn_clean", "Clean Tube", cmdTopic, "cw", "diagnostic");

  // Measuring binary sensor — shows if a KH measurement is in progress
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_measuring", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Measuring";
    doc["stat_t"] = topicMeasuring;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["dev_cla"] = "running";
    doc["pl_on"] = "ON";
    doc["pl_off"] = "OFF";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/binary_sensor/%s/measuring/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  // Next measurement time sensor
  {
    char uid[64];
    snprintf(uid, sizeof(uid), "%s_next_meas", deviceIdLower);
    JsonDocument doc;
    doc["name"] = "Next Measurement";
    doc["stat_t"] = topicNextMeas;
    doc["uniq_id"] = uid;
    doc["avty_t"] = availability_topic;
    doc["icon"] = "mdi:clock-outline";
    JsonObject root = doc.as<JsonObject>();
    addDeviceBlock(root);
    char dt[128];
    snprintf(dt, sizeof(dt), "homeassistant/sensor/%s/next_meas/config", deviceIdLower);
    publishDiscoveryPayload(dt, doc);
  }

  Serial.printf("HA Discovery published (%s, MQTT %s)\n",
                 deviceName, mqttManager.isConnected() ? "connected" : "DISCONNECTED");

  // Subscribe to config set topics
  mqttManager.subscribe(topicCfgTitVolSet);
  mqttManager.subscribe(topicCfgCorrFSet);
  mqttManager.subscribe(topicCfgHclMolSet);
  mqttManager.subscribe(topicCfgHclVolSet);
  mqttManager.subscribe(topicCfgCalDropsSet);
  mqttManager.subscribe(topicCfgFastPHSet);
  mqttManager.subscribe(topicCfgEpMethodSet);
  mqttManager.subscribe(topicCfgMinStartPHSet);
  mqttManager.subscribe(topicCfgStabTimeoutSet);
  mqttManager.subscribe(topicCfgMeasTempSet);
  for (int i = 0; i < 8; i++) {
    mqttManager.subscribe(topicCfgSchedSet[i]);
  }
  mqttManager.subscribe(topicCfgSchedModeSet);
  mqttManager.subscribe(topicCfgIntervalHoursSet);
  mqttManager.subscribe(topicCfgAnchorTimeSet);
}

void publishAllConfigStates() {
  mqttManager.publish(topicCfgTitVol, String(configStore.getTitrationVolume(), 1).c_str(), true);
  { float rpm = configStore.getSampleCalRevsPerML();
    float samVol = (rpm > 0) ? (float)configStore.getSampleCalRevolutions() / rpm : 0;
    mqttManager.publish(topicCfgSamVol, String(samVol, 1).c_str(), true);
  }
  mqttManager.publish(topicCfgCorrF, String(configStore.getCorrectionFactor(), 2).c_str(), true);
  mqttManager.publish(topicCfgHclMol, String(configStore.getHClMolarity(), 3).c_str(), true);
  mqttManager.publish(topicCfgHclVol, String(configStore.getHClVolume(), 0).c_str(), true);
  mqttManager.publish(topicCfgCalDrops, String(configStore.getCalUnits() / 100).c_str(), true);
  mqttManager.publish(topicCfgFastPH, String(configStore.getFastTitrationPH(), 1).c_str(), true);
  mqttManager.publish(topicCfgEpMethod,
                      (configStore.getEndpointMethod() == 1) ? "Fixed" : "Gran", true);
  mqttManager.publish(topicCfgMinStartPH, String(configStore.getMinStartPH(), 1).c_str(), true);
  mqttManager.publish(topicCfgStabTimeout, String(configStore.getStabilizationTimeout()).c_str(), true);
  mqttManager.publish(topicCfgMeasTemp, String(configStore.getMeasTempC(), 1).c_str(), true);

  for (int i = 0; i < 8; i++) {
    char timeBuf[6];
    minsToTimeStr(configStore.getScheduleTime(i), timeBuf, sizeof(timeBuf));
    mqttManager.publish(topicCfgSched[i], timeBuf, true);
  }

  // Schedule mode
  {
    uint8_t m = configStore.getScheduleMode();
    const char* ms = (m == 2) ? "never" : (m == 1) ? "interval" : "custom";
    mqttManager.publish(topicCfgSchedMode, ms, true);
  }
  mqttManager.publish(topicCfgIntervalHours,
                      String(configStore.getIntervalHours()).c_str(), true);
  {
    char timeBuf[6];
    minsToTimeStr(configStore.getAnchorTime(), timeBuf, sizeof(timeBuf));
    mqttManager.publish(topicCfgAnchorTime, timeBuf, true);
  }
}

void publishDiagnostics() {
  JsonDocument doc;
  doc["rssi"] = wifiManager.getRSSI();
  doc["uptime"] = millis() / 1000;
  doc["heap"] = ESP.getFreeHeap();
  extern uint32_t heapMin;
  doc["heap_min"] = heapMin;

  // Probe health metrics
  float asym = getProbeAsymmetry();
  doc["probe_asymmetry"] = isnan(asym) ? 0 : asym;
  doc["probe_health"] = getProbeHealth();

  doc["water_temp"] = getWaterTemperatureC();

  // Calibration age in days
  uint32_t calTs = configStore.getCalTimestamp();
  time_t now = time(nullptr);
  if (calTs > 0 && now > 1000000000) {
    doc["cal_age"] = (int)((now - calTs) / 86400);
  } else {
    doc["cal_age"] = -1;  // No calibration timestamp recorded
  }

  // Pump calibration ages removed from HA (still visible in web UI)

  char buf[640];
  serializeJson(doc, buf, sizeof(buf));
  mqttManager.publish(topicDiagnostics, buf, true);
}

void handleConfigSet(const char* topic, const char* payload) {
  ConfigMutationGuard mutationGuard;
  if (!mutationGuard) return;
  float val = atof(payload);
  if (!isfinite(val)) return;

  if (strcmp(topic, topicCfgTitVolSet) == 0) {
    if (val < 1 || val > 100) return;
    if (configStore.getPendingTitrationCalUnits() > 0) {
      if (!configStore.savePendingTitrationCalibration(val)) return;
      configStore.setTitrationCalTimestamp((uint32_t)time(nullptr));
      configStore.setSlopeRatioBase(NAN);
    } else configStore.setTitrationVolume(val);
    mqttManager.publish(topicCfgTitVol, String(val, 1).c_str(), true);
  } else if (strcmp(topic, topicCfgCorrFSet) == 0) {
    configStore.setCorrectionFactor(val);
    mqttManager.publish(topicCfgCorrF, String(val, 2).c_str(), true);
  } else if (strcmp(topic, topicCfgHclMolSet) == 0) {
    configStore.setHClMolarity(val);
    mqttManager.publish(topicCfgHclMol, String(val, 3).c_str(), true);
  } else if (strcmp(topic, topicCfgHclVolSet) == 0) {
    configStore.setHClVolume(val);
    mqttManager.publish(topicCfgHclVol, String(val, 0).c_str(), true);
  } else if (strcmp(topic, topicCfgCalDropsSet) == 0) {
    return; // Active replay units cannot be edited separately from volume.
  } else if (strcmp(topic, topicCfgFastPHSet) == 0) {
    configStore.setFastTitrationPH(val);
    mqttManager.publish(topicCfgFastPH, String(val, 1).c_str(), true);
  } else if (strcmp(topic, topicCfgEpMethodSet) == 0) {
    uint8_t method = (strcmp(payload, "Fixed") == 0) ? 1 : 0;
    configStore.setEndpointMethod(method);
    mqttManager.publish(topicCfgEpMethod, (method == 1) ? "Fixed" : "Gran", true);
  } else if (strcmp(topic, topicCfgMinStartPHSet) == 0) {
    configStore.setMinStartPH(val);
    mqttManager.publish(topicCfgMinStartPH, String(val, 1).c_str(), true);
  } else if (strcmp(topic, topicCfgStabTimeoutSet) == 0) {
    configStore.setStabilizationTimeout((int)val);
    setStabilizationTimeoutMs(configStore.getStabilizationTimeout());
    mqttManager.publish(topicCfgStabTimeout, String(configStore.getStabilizationTimeout()).c_str(), true);
  } else if (strcmp(topic, topicCfgMeasTempSet) == 0) {
    configStore.setMeasTempC(val);
    mqttManager.publish(topicCfgMeasTemp, String(val, 1).c_str(), true);
  } else if (strcmp(topic, topicCfgSchedModeSet) == 0) {
    uint8_t mode = (strcmp(payload, "interval") == 0) ? 1 :
                    (strcmp(payload, "never") == 0) ? 2 : 0;
    configStore.setScheduleMode(mode);
    scheduler.resetDailyFlags();
    const char* modeStr = (mode == 2) ? "never" : (mode == 1) ? "interval" : "custom";
    mqttManager.publish(topicCfgSchedMode, modeStr, true);
  } else if (strcmp(topic, topicCfgIntervalHoursSet) == 0) {
    uint8_t h = (uint8_t)atoi(payload);
    if (configStore.setIntervalHours(h)) {
      scheduler.resetDailyFlags();
    }
    mqttManager.publish(topicCfgIntervalHours, String(configStore.getIntervalHours()).c_str(), true);
  } else if (strcmp(topic, topicCfgAnchorTimeSet) == 0) {
    uint16_t mins = timeStrToMins(payload);
    configStore.setAnchorTime(mins);
    scheduler.resetDailyFlags();
    char timeBuf[6];
    minsToTimeStr(mins, timeBuf, sizeof(timeBuf));
    mqttManager.publish(topicCfgAnchorTime, timeBuf, true);
  } else {
    // Check schedule topics (payload is "HH:MM" string)
    for (int i = 0; i < 8; i++) {
      if (strcmp(topic, topicCfgSchedSet[i]) == 0) {
        uint16_t mins = timeStrToMins(payload);
        configStore.setScheduleTime(i, mins);
        // Expand schedule count if setting a slot beyond current count
        uint8_t currentCount = configStore.getScheduleCount();
        if (i >= currentCount) {
          configStore.setScheduleCount(i + 1);
        }
        char timeBuf[6];
        minsToTimeStr(mins, timeBuf, sizeof(timeBuf));
        mqttManager.publish(topicCfgSched[i], timeBuf, true);
        break;
      }
    }
  }

  // Push updated config to WebSocket clients immediately
  broadcastState();
}

