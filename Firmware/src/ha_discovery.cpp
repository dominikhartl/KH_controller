extern void publishError(const char*);
#include "ha_discovery.h"
#include "ha_input.h"
#include "monitoring_payload.h"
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
static char topicRecovery[60];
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
  snprintf(topicRecovery,sizeof(topicRecovery),"%s/health",deviceName);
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
  const unsigned long start = millis();
  while (millis() - start < ms) {
    mqttManager.getClient().loop();
    delay(10);
  }
}

static bool discoveryDeliveryFailed=false;
bool wasDiscoveryDelivered(){return !discoveryDeliveryFailed;}
static void publishDiscoveryPayload(const char* discoveryTopic, JsonDocument& doc) {
  char buf[768];
  if(measureJson(doc)>=sizeof(buf)){discoveryDeliveryFailed=true;return;}
  size_t len = serializeJson(doc, buf, sizeof(buf));
  bool ok = mqttManager.publish(discoveryTopic, buf, true);
  if (!ok) {
    // Retry once — TCP buffer may be full from rapid discovery burst
    mqttPacedDelay(200);
    ok = mqttManager.publish(discoveryTopic, buf, true);
    if (!ok) {
      discoveryDeliveryFailed=true;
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
  discoveryDeliveryFailed=false;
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

  // Retire old HA entities; local calibration/history remain untouched.
  const char* retiredEntities[] = {"sensor/khv3_confidence","sensor/khv3_mes_ph","sensor/khv3_probe_asym","number/khv3_tit_vol","sensor/khv3_sam_vol","number/khv3_corr_f","number/khv3_hcl_mol","number/khv3_cal_drops","number/khv3_fast_ph","number/khv3_min_start_ph","number/khv3_stab_timeout","number/khv3_meas_temp","select/khv3_ep_method","button/khv3_btn_sample","button/khv3_btn_titration","button/khv3_btn_fill","button/khv3_btn_cal4","button/khv3_btn_cal7","button/khv3_btn_cal10","button/khv3_btn_clean","sensor/message","text/sched_0","text/sched_1","text/sched_2","text/sched_3","text/sched_4","text/sched_5","text/sched_6","text/sched_7"};
  for (const char* entry : retiredEntities) {
    String path(entry); int slash=path.indexOf('/');
    String topic="homeassistant/"+path.substring(0,slash)+"/"+deviceIdLower+"/"+path.substring(slash+1)+"/config";
    mqttManager.publish(topic.c_str(), "", true);
    mqttPacedDelay(30);
  }
  const char* retiredStates[] = {"confidence","mes_pH","message","config/sample_vol","config/titration_vol","config/correction_factor","config/hcl_molarity","config/cal_drops","config/fast_ph","config/endpoint_method","config/min_start_ph","config/stab_timeout","config/meas_temp","config/sched_0","config/sched_1","config/sched_2","config/sched_3","config/sched_4","config/sched_5","config/sched_6","config/sched_7"};
  for (const char* suffix : retiredStates) {
    String topic=String(deviceName)+"/"+suffix;
    mqttManager.publish(topic.c_str(), "", true);
    if (String(suffix).startsWith("config/")) mqttManager.publish((topic+"/set").c_str(), "", true);
    mqttPacedDelay(30);
  }

  // Sensors
  publishSensorDiscovery("khv3_kh", "KH", khValueTopic, "dKH", nullptr, nullptr, nullptr);
  // Retire the former smoothed entity and its retained state on reconnect.
  { char topic[128];
    snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/khv3_kh_smooth/config", deviceIdLower);
    mqttManager.publish(topic, "", true);
    snprintf(topic, sizeof(topic), "%s/kh_smooth", deviceName);
    mqttManager.publish(topic, "", true);
  }
  publishSensorDiscovery("last_accepted_time", "Last accepted KH time", topicRecovery,
                         nullptr,"timestamp","{{ as_datetime(value_json.last_accepted) if value_json.last_accepted >= 1700000000 else none }}","diagnostic",nullptr);
  publishSensorDiscovery("last_sample_time", "Sample pH acquisition time", topicRecovery,
                         nullptr,"timestamp","{{ as_datetime(value_json.last_sample) if value_json.last_sample >= 1700000000 else none }}","diagnostic",nullptr);
  publishSensorDiscovery("measurement_age", "KH measurement age", topicRecovery,
                         "s","duration","{{ value_json.measurement_age_s }}","diagnostic");
  for (const char* id : {"measurement_stale", "ph_sensor_fault"}) {
    JsonDocument doc; char uid[64], tpl[120];
    beginDiscoveryPayload(doc,id,!strcmp(id,"measurement_stale")?"KH measurement stale":"pH acquisition fault",uid,sizeof(uid));
    doc["stat_t"]=topicRecovery;doc["dev_cla"]="problem";doc["ent_cat"]="diagnostic";
    snprintf(tpl,sizeof(tpl),"{{ 'ON' if value_json.%s else 'OFF' }}",id);
    doc["val_tpl"]=tpl;doc["pl_on"]="ON";doc["pl_off"]="OFF";
    finishDiscoveryPayload(doc,"binary_sensor",id);
  }
  publishSensorDiscovery("khv3_ph", "Sample pH", startPhTopic, "pH", nullptr, nullptr, nullptr);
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


  publishSensorDiscovery("khv3_rssi", "WiFi Signal", topicDiagnostics, "dBm", "signal_strength",
                          "{{ value_json.rssi }}", "diagnostic");
  publishSensorDiscovery("khv3_uptime", "Uptime", topicDiagnostics, "s", "duration",
                          "{{ value_json.uptime }}", "diagnostic");

  // Probe health sensors

  publishSensorDiscovery("khv3_cal_age", "Calibration Age", topicDiagnostics, "d", nullptr,
                          "{{ value_json.cal_age }}", "diagnostic");
  // Sample/Titration Pump Cal Age sensors removed — user preference
  publishSensorDiscovery("khv3_water_temp", "Water Temperature", topicRecovery, "°C", "temperature",
                          "{{ value_json.water_temp }}", nullptr);

  publishSensorDiscovery("khv3_temperature_source", "Temperature source", topicRecovery,
                          nullptr, nullptr, "{{ value_json.temperature_source }}", "diagnostic", nullptr);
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
  // Retained monitoring state is separate from the historical Last Error text.
  const char* ids[]={"problem","motor_fault","measurement_failed","temperature_fallback","storage_fault","recovering","unmonitored_driver"};
  const char* names[]={"Controller Problem","Motor Fault","Measurement Failed","Temperature Fallback","Diagnostic Storage Fault","Recovery Active","Unmonitored Driver"};
  for(unsigned i=0;i<7;++i){
    JsonDocument doc;char uid[64],valueTemplate[96];
    beginDiscoveryPayload(doc,ids[i],names[i],uid,sizeof(uid));
    doc["stat_t"]=topicRecovery;doc["ent_cat"]="diagnostic";
    if(i!=5 && i!=6)doc["dev_cla"]="problem";
    snprintf(valueTemplate,sizeof(valueTemplate),"{{ 'ON' if value_json.%s else 'OFF' }}",ids[i]);
    doc["val_tpl"]=valueTemplate;doc["pl_on"]="ON";doc["pl_off"]="OFF";
    finishDiscoveryPayload(doc,"binary_sensor",ids[i]);
  }
  publishSensorDiscovery("motor_fault_reason","Motor Fault Reason",topicRecovery,nullptr,nullptr,"{{ value_json.motor_fault_reason }}","diagnostic",nullptr);
  publishSensorDiscovery("temperature_recovery","Temperature Recovery",topicRecovery,nullptr,nullptr,"{{ value_json.temperature_state }}","diagnostic",nullptr);
  publishSensorDiscovery("error_sequence","Error Sequence",topicRecovery,nullptr,nullptr,"{{ value_json.error_sequence }}","diagnostic",nullptr);
  publishSensorDiscovery("last_error_time","Last Error Unix Time",topicRecovery,nullptr,nullptr,"{{ value_json.last_error_timestamp }}","diagnostic",nullptr);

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

  // Sample volume is read-only — computed from pump calibration (revs / revsPerML)



  publishNumberDiscovery("khv3_hcl_vol", "Acid remaining",
                          topicCfgHclVol, topicCfgHclVolSet, 0, 20000, 1, "mL");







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



  // "Measure Voltage" removed — debug-only function not in web UI



  publishButtonDiscovery("khv3_btn_restart", "Restart", cmdTopic, "o", "diagnostic");
  publishButtonDiscovery("khv3_btn_abort", "Abort Measurement", cmdTopic, "abort", nullptr);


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
  mqttManager.subscribe(topicCfgHclVolSet);
  mqttManager.subscribe(topicCfgSchedModeSet);
  mqttManager.subscribe(topicCfgIntervalHoursSet);
  mqttManager.subscribe(topicCfgAnchorTimeSet);
}

void publishAllConfigStates() {
  mqttManager.publish(topicCfgHclVol, String(configStore.getHClVolume(), 0).c_str(), true);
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
  doc["probe_health"] = getProbeHealth();

  doc["water_temp"] = getWaterTemperatureC();
  doc["temperature_source"] = hasTemperatureSensor() ? "sensor" : "manual fallback";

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
  mqttManager.publish(topicCfgHclVol, String(configStore.getHClVolume(), 0).c_str(), true);
}

void handleConfigSet(const char* topic, const char* payload) {
  if (strcmp(topic, topicCfgHclVolSet) && strcmp(topic, topicCfgSchedModeSet) &&
      strcmp(topic, topicCfgIntervalHoursSet) && strcmp(topic, topicCfgAnchorTimeSet)) return;
  ConfigMutationGuard mutationGuard;
  if (!mutationGuard) return;
  configStore.beginWriteCheck();

  if (strcmp(topic, topicCfgHclVolSet) == 0) {
    float val;
    if (!HAInput::volume(payload, val)) return;
    configStore.setHClVolume(val);
    updateCachedHClVol(configStore.getHClVolume());
    mqttManager.publish(topicCfgHclVol, String(configStore.getHClVolume(), 0).c_str(), true);
  } else if (strcmp(topic, topicCfgSchedModeSet) == 0) {
    uint8_t mode;
    if (!HAInput::mode(payload, mode)) return;
    configStore.setScheduleMode(mode);
    scheduler.resetDailyFlags();
    mode=configStore.getScheduleMode();
    const char* modeStr = (mode == 2) ? "never" : (mode == 1) ? "interval" : "custom";
    mqttManager.publish(topicCfgSchedMode, modeStr, true);
  } else if (strcmp(topic, topicCfgIntervalHoursSet) == 0) {
    uint8_t h;
    if (!HAInput::interval(payload, h)) return;
    if (configStore.setIntervalHours(h)) {
      scheduler.resetDailyFlags();
    }
    mqttManager.publish(topicCfgIntervalHours, String(configStore.getIntervalHours()).c_str(), true);
  } else if (strcmp(topic, topicCfgAnchorTimeSet) == 0) {
    uint16_t mins;
    if (!HAInput::anchor(payload, mins)) return;
    configStore.setAnchorTime(mins);
    scheduler.resetDailyFlags();
    char timeBuf[6];
    minsToTimeStr(configStore.getAnchorTime(), timeBuf, sizeof(timeBuf));
    mqttManager.publish(topicCfgAnchorTime, timeBuf, true);
  }

  if (!configStore.writesSucceeded()) publishError("Settings could not be saved to NVS");
  // Push updated config to WebSocket clients immediately
  broadcastState();
}


// Called from loopTask and its cooperative yields; never from AsyncTCP.
// Failed/offline publication is retried and reconnect/birth forces a complete snapshot.
void publishRecoveryMonitoring(bool force) {
  static bool connected=false,pending=false;
  static uint32_t lastTry=0,lastSent=0;
  static char previous[1900]={};
  bool online=mqttManager.isConnected();
  if(!online){connected=false;return;}
  if(!topicRecovery[0])return;
  force=force||!connected;connected=true;
  pending=pending||force;
  uint32_t now=millis();if(!force&&(uint32_t)(now-lastTry)<1000)return;lastTry=now;
  JsonDocument doc;auto s=copyRecoveryStatus();auto t=copyTemperatureStatus();
  static float fallback=23;static bool legacy=false;
  if(!motorsAreMoving()){fallback=configStore.getMeasTempC();legacy=configStore.getDriverMode(true)==2||configStore.getDriverMode(false)==2;}
  fillRecoveryPayload(doc.to<JsonObject>(),s,t,fallback,legacy);
  const Observation accepted=getAcceptedObservation();
  ObservationState observationState; observationState.accepted=accepted;
  static uint32_t maximumAge=86400;
  if (!motorsAreMoving()) maximumAge=scheduler.freshnessLimitSeconds();
  const uint32_t epochNow=(uint32_t)time(nullptr);
  const bool stale=observationState.stale(epochNow,maximumAge);
  doc["last_accepted"]=accepted.completedTimestamp;
  doc["last_sample"]=accepted.sampleTimestamp;
  if (accepted.completedTimestamp>=1700000000U && epochNow>=accepted.completedTimestamp) doc["measurement_age_s"]=epochNow-accepted.completedTimestamp;
  else doc["measurement_age_s"]=nullptr;
  doc["measurement_stale"]=stale; doc["ph_sensor_fault"]=!isPHAcquisitionReady();
  doc["active_ph_sensor"]=getActivePHSensor();
  doc["accepted_run_id"]=accepted.runId;
  doc["problem"]=doc["problem"].as<bool>() || stale || !isPHAcquisitionReady();
  char payload[1900];if(measureJson(doc)>=sizeof(payload))return;
  serializeJson(doc,payload,sizeof(payload));
  if(!pending&&!force&&!strcmp(payload,previous)&&(uint32_t)(now-lastSent)<30000)return;
  char errorTopic[60];snprintf(errorTopic,sizeof(errorTopic),"%s/error",deviceName);
  pending=true;
  bool stateOk=mqttManager.publish(topicRecovery,payload,true);
  bool errorOk=mqttManager.publish(errorTopic,s.lastError[0]?s.lastError:"None",true);
  if(stateOk&&errorOk){pending=false;snprintf(previous,sizeof(previous),"%s",payload);lastSent=now;}
}
