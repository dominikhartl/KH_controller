extern bool isAbortRequested();
#include "ui_validation.h"
#include "web_server.h"
#include "ha_discovery.h"
#include "measurement.h"
#include "motors.h"
#include "config_store.h"
#include "owner_queue.h"
#include "backup_lease.h"
#include "evidence_policy.h"
#include "wifi_manager.h"
#include "mqtt_manager.h"
#include "scheduler.h"
#include "stirrer.h"
#include "temperature.h"
#include "fault_store.h"
#include "tmc_driver.h"
#include "hw_diagnostics.h"
#include "setup_page.h"
#include "titration_program.h"
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <Update.h>
#include <config.h>
#include <pins.h>
#include <time.h>
#include <math.h>
#include <esp_task_wdt.h>
#include <atomic>
#include <memory>
#include <cstdlib>

#include "storage_policy.h"

static int diagFloat(char* buf, size_t len, float val, int dec);
extern float getCurrentMeasurementTemperatureC();
extern char deviceName[];
extern char MQmespH[];
extern void requestAbort();
extern void publishError(const char* errorMessage);
extern volatile uint32_t heapMin;
extern char lastCrashInfo[];

float lastConfidence = NAN;

// RTC memory survives INT_WDT/panic — tracks which FS operation was running
RTC_NOINIT_ATTR char fsCrashHint[48];
RTC_NOINIT_ATTR uint32_t fsCrashMagic;
static const uint32_t FS_CRASH_MAGIC = 0xF5C0DEAD;

static void setFSCrashHint(const char* hint) {
  strncpy(fsCrashHint, hint, sizeof(fsCrashHint) - 1);
  fsCrashHint[sizeof(fsCrashHint) - 1] = '\0';
  fsCrashMagic = FS_CRASH_MAGIC;
}

static void clearFSCrashHint() { fsCrashMagic = 0; }

const char* getFSCrashHint() {
  return (fsCrashMagic == FS_CRASH_MAGIC) ? fsCrashHint : nullptr;
}

// Write a string to flash in chunks with yield() between them
static void chunkedWrite(File& fw, const String& data) {
  const char* p = data.c_str();
  size_t remaining = data.length();
  while (remaining > 0) {
    size_t chunk = (remaining > 512) ? 512 : remaining;
    fw.write((const uint8_t*)p, chunk);
    p += chunk;
    remaining -= chunk;
    if (remaining > 0) {
      yield();
      esp_task_wdt_reset();
    }
  }
}

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// The library holds its client-list mutex throughout textAll().
void safeTextAll(const char* msg, size_t len) { ws.textAll(msg, len); }
void safeTextAll(const char* msg) { safeTextAll(msg, strlen(msg)); }

// Thread-safety: WS_EVT_CONNECT fires on Core 0 (AsyncTCP task).
// broadcastState/sendMesData/sendLogData/sendGranData must only run on Core 1 (loopTask)
// to avoid racing on static buffers, NVS reads, and ws.textAll().
// On connect, queue IDs so simultaneous clients each receive retained data.
static constexpr unsigned WS_INIT_QUEUE_SIZE = 16;
static uint32_t pendingWSClients[WS_INIT_QUEUE_SIZE];
static std::atomic<unsigned> pendingWSHead{0};
static std::atomic<unsigned> pendingWSTail{0};
// Config changes from the web UI (Core 0) set this flag instead of calling broadcastState directly.
static std::atomic<bool> stateDirty{false};

// Deferred history requests: WebSocket handler (Core 0) enqueues parameters,
// loop() on Core 1 does the actual file I/O and JSON serialization.
// Ring buffer of 4 slots handles the typical connect burst (kh, ph, gran, precision).
struct PendingHistoryReq {
  uint32_t clientId;
  char sensor[12];
  int days;
  uint32_t requestId;
};
static const int HIST_QUEUE_SIZE = 8;  // Ring buffer holds N-1 items; need >=5 for the 4 connect-burst requests
static PendingHistoryReq histQueue[HIST_QUEUE_SIZE];
static std::atomic<int> histQueueHead{0};  // next write position (Core 0)
static std::atomic<int> histQueueTail{0};  // next read position (Core 1)

// In-memory buffer for live titration pH data (survives page reload)
// When full, downsamples by averaging pairs -> halves count, then continues
static const uint16_t MES_BUF_MAX = 1500;
struct MesPoint { float ml; float ph; float mV; };
static MesPoint mesBuffer[MES_BUF_MAX];
static uint16_t mesCount = 0;

// In-memory ring buffer for event log entries (survives page reload)
static const uint8_t LOG_BUF_MAX = 40;
struct LogEntry {
  char type;       // 'm' = msg, 'e' = error
  String text;    // Keep the complete message, including UTF-8 and diagnostic values.
  uint32_t ts;     // epoch seconds
  uint32_t measurement; // 0 = system/other; scoped measurement identity
};
static LogEntry logBuffer[LOG_BUF_MAX];
static uint8_t logCount = 0;   // total entries stored (up to LOG_BUF_MAX)
static uint8_t logHead = 0;    // next write position
ActivityContext measurementActivity;
static uint32_t activityMeasurement() {
  // AsyncTCP config/rejection messages are not measurement events.
  return xPortGetCoreID() == 1 ? measurementActivity.current() : 0;
}

// In-memory cache for last Gran measurement (replayed to new clients on connect)
static const uint8_t GRAN_BUF_MAX = 50;
struct GranBufPoint { float ml; float f; };
static GranBufPoint granBuffer[GRAN_BUF_MAX];
static uint8_t granBufCount = 0;
static float granBufR2 = 0;
static float granBufEqML = 0;
static bool granBufUsed = false;
static float granBufWinLowML = 0, granBufWinHighML = 0;
static float granBufSlopeML = 0, granBufIntercept = 0;
static GranWindowResult granBufWindows[MAX_GRAN_WINDOWS];
static uint8_t granBufNWindows = 0;

// Cached KH slope — updated after each measurement, avoids filesystem reads in broadcastState()
static float cachedKHSlope = NAN;
static float cachedKHIntercept = NAN;
static uint32_t cachedSlopeT0 = 0;
static float cachedSlopeCI = NAN;
static int cachedSlopeNPts = 0;

// Cached prediction curve for chart forecast visualization
static const int PRED_CURVE_MAX = 25;
static const int PRED_POINTS_MAX = 4;
static uint32_t predCurveTs[PRED_CURVE_MAX];
static float predCurveKH[PRED_CURVE_MAX];
static int predCurveCount = 0;
static uint32_t predPointTs[PRED_POINTS_MAX];
static float predPointKH[PRED_POINTS_MAX];
static int predPointCount = 0;

// Cached NVS values for broadcastStateLight() — zero NVS reads during light broadcasts.
// Written on Core 1 (loopTask) only; reads on Core 1 (broadcastStateLight). No cross-core sync needed.
static float cachedKH = 0;
static float cachedLastStartPH = 0;
static float cachedHClVol = 0;
static float cachedFallbackTemp = 23;
static uint32_t acceptedKHTs = 0, samplePHTs = 0, chamberPHTs = 0;
static ObservationState observations;
static uint32_t curveRunId = 0;
Observation getAcceptedObservation() { return observations.accepted; }
void recordChamberPHTimestamp() { if (isfinite(pH)) chamberPHTs=(uint32_t)time(nullptr); }

void initBroadcastCache() {
  cachedKH = configStore.getLastKH();
  cachedLastStartPH = configStore.getLastStartPH();
  cachedHClVol = configStore.getHClVolume();
  cachedFallbackTemp = configStore.getMeasTempC();
  observations.accepted=configStore.getObservation(true);
  observations.latest=configStore.getObservation(false);
  acceptedKHTs=observations.accepted.completedTimestamp;
  samplePHTs=observations.accepted.sampleTimestamp;
  // Legacy values remain visible, with unknown acquisition time rather than inferred freshness.
}
void updateCachedKH(float kh, uint32_t completedAt) { cachedKH = kh; acceptedKHTs = completedAt; }
void updateCachedLastStartPH(float sph) { cachedLastStartPH = sph; }
void recordSamplePHTimestamp(uint32_t acquiredAt) { samplePHTs = acquiredAt; }
void updateCachedHClVol(float vol) { cachedHClVol = vol; }

// Last measurement result (for diagnostics download)
static KHResult lastKHResult = {};
static bool hasLastKHResult = false;
static uint32_t lastMeasTimestamp = 0;

static Observation observationFrom(const KHResult& r) {
  Observation o; o.runId=r.runId; o.sampleTimestamp=r.sampleTimestamp; o.completedTimestamp=r.completedTimestamp;
  o.kh=r.khValue; o.samplePH=r.startPH; o.temperature=r.measurementTemp;
  o.flags=(r.rawRun?Observation::Raw:0)|(r.suspect?Observation::Flagged:0)|(r.hardwareFault?Observation::HardwareFault:0)|(r.temperatureFromSensor?Observation::SensorTemperature:0);
  return o;
}
void storeLastKHResult(const KHResult& r) {
  lastKHResult = r;
  hasLastKHResult = true;
  lastMeasTimestamp = r.completedTimestamp;
  observations.recordAttempt(observationFrom(r));
  if (!configStore.saveObservation(observations.latest,false)) {markEvidenceStorageFault();publishError("Latest attempt could not be persisted");}
}
bool acceptKHObservation(const KHResult& r) {
  const Observation o=observationFrom(r);
  if(!o.valid())return false;
  if(!configStore.saveObservation(o,true)) {
    markEvidenceStorageFault();publishError("Accepted observation could not be persisted; previous control value retained");return false;
  }
  observations.accept(o);
  updateCachedKH(o.kh,o.completedTimestamp);
  updateCachedLastStartPH(o.samplePH);
  recordSamplePHTimestamp(o.sampleTimestamp);
  return true;
}

// Analysis data points (pH < 5.0 subset used for Gran/interpolation)
static TitrationPoint analysisBuf[MAX_TITRATION_POINTS];
static int analysisCount = 0;

void storeAnalysisPoints(const TitrationPoint* points, int count) {
  analysisCount = (count > MAX_TITRATION_POINTS) ? MAX_TITRATION_POINTS : count;
  memcpy(analysisBuf, points, analysisCount * sizeof(TitrationPoint));
}

int copyAnalysisPoints(TitrationPoint* points, int capacity) {
  int count = min(analysisCount, capacity);
  if (count > 0) memcpy(points, analysisBuf, count * sizeof(TitrationPoint));
  return count;
}

// Forward declarations for command/config handlers from main
extern std::atomic<int> units;
extern std::atomic<int> currentMeasPhase;
extern float startPH;
extern void calibrateTitrationPump();
extern void subtractHCl(int unitsUsed);
extern void publishMessage(const char* message);
extern void publishError(const char* errorMessage);

// Internal forward declarations
static void handleWebSocketMessage(AsyncWebSocketClient* client, void* arg, uint8_t* data, size_t len);
static void sendMesData(AsyncWebSocketClient* client);
static void sendLogData(AsyncWebSocketClient* client);
static void sendGranData(AsyncWebSocketClient* client);
static void processHistoryRequest(const PendingHistoryReq& req);

static void addLogEntry(char type, const char* text, uint32_t measurement = 0) {
  LogEntry& e = logBuffer[logHead];
  e.type = type;
  e.measurement = measurement;
  e.text = text;
  e.ts = (uint32_t)time(nullptr);
  logHead = (logHead + 1) % LOG_BUF_MAX;
  if (logCount < LOG_BUF_MAX) logCount++;
}

static void sendLogData(AsyncWebSocketClient* client) {
  // Send empty snapshots too, so reboot/reconnect clears old browser entries.
  // Walk ring buffer oldest-first
  uint8_t start = (logCount < LOG_BUF_MAX) ? 0 : logHead;
  JsonDocument doc;
  doc["type"] = "logData";
  JsonArray arr = doc["entries"].to<JsonArray>();
  for (uint8_t i = 0; i < logCount; i++) {
    uint8_t idx = (start + i) % LOG_BUF_MAX;
    JsonObject entry = arr.add<JsonObject>();
    entry["t"] = (logBuffer[idx].type == 'e') ? "error" : "msg";
    entry["text"] = logBuffer[idx].text;
    entry["ts"] = logBuffer[idx].ts;
    entry["measurement"] = logBuffer[idx].measurement;
  }

  // Allocate the measured JSON length: long messages and metadata must not
  // silently truncate the snapshot into invalid JSON.
  String payload;
  payload.reserve(measureJson(doc) + 1);
  serializeJson(doc, payload);
  client->text(payload);
}

static void sendMesData(AsyncWebSocketClient* client) {
  if (mesCount == 0) return;

  // Send in chunks of 400 points to avoid huge stack allocations
  static const uint16_t CHUNK = 400;
  uint16_t totalChunks = (mesCount + CHUNK - 1) / CHUNK;

  for (uint16_t c = 0; c < totalChunks; c++) {
    uint16_t start = c * CHUNK;
    uint16_t end = min((uint16_t)(start + CHUNK), mesCount);

    JsonDocument doc;
    doc["type"] = "mesData";
    doc["runId"] = curveRunId;
    doc["chunk"] = c;
    doc["total"] = totalChunks;
    JsonArray dataArr = doc["data"].to<JsonArray>();
    for (uint16_t i = start; i < end; i++) {
      JsonArray point = dataArr.add<JsonArray>();
      point.add(mesBuffer[i].ml);
      point.add(mesBuffer[i].ph);
      point.add(mesBuffer[i].mV);
    }

    size_t jsonLen = measureJson(doc) + 1;
    char* buf = (char*)malloc(jsonLen);
    if (buf) {
      serializeJson(doc, buf, jsonLen);
      client->text(buf);
      free(buf);
    }
  }
}

static void sendGranData(AsyncWebSocketClient* client) {
  if (granBufCount == 0) return;

  JsonDocument doc;
  doc["type"] = "granData";
  doc["curveRunId"]=curveRunId;
  doc["r2"] = granBufR2;
  doc["eqML"] = granBufEqML;
  doc["used"] = granBufUsed;
  if (granBufWinLowML > 0) doc["winLowML"] = granBufWinLowML;
  if (granBufWinHighML > 0) doc["winHighML"] = granBufWinHighML;
  if (granBufSlopeML != 0) doc["slope"] = granBufSlopeML;
  if (granBufIntercept != 0) doc["intercept"] = granBufIntercept;

  JsonArray pts = doc["points"].to<JsonArray>();
  for (uint8_t i = 0; i < granBufCount; i++) {
    JsonArray pt = pts.add<JsonArray>();
    pt.add(granBuffer[i].ml);
    pt.add(granBuffer[i].f);
  }

  if (granBufNWindows > 0) {
    JsonArray wins = doc["windows"].to<JsonArray>();
    for (uint8_t i = 0; i < granBufNWindows; i++) {
      JsonArray w = wins.add<JsonArray>();
      w.add(granBufWindows[i].low);
      w.add(granBufWindows[i].high);
      w.add(granBufWindows[i].r2);
      w.add(granBufWindows[i].valid ? 1 : 0);
      w.add(serialized(String(granBufWindows[i].eqUnits, 2)));
    }
  }

  static char buf[2048];
  size_t written = serializeJson(doc, buf, sizeof(buf));
  if (written > 0) client->text(buf);
}

// Backup holds both operation and fault-journal leases through filesystem upload.
struct BackupMutex {
  portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
  void lock(){portENTER_CRITICAL(&mux);}
  void unlock(){portEXIT_CRITICAL(&mux);}
};
static BackupLease<BackupMutex> backupLease;
static std::atomic<bool> filesystemAvailable{false};
void setFilesystemAvailable(bool ready){filesystemAvailable.store(ready);}
bool isFilesystemAvailable(){return filesystemAvailable.load();}
bool isBackupLeaseActive(){return backupLease.active();}
static void releaseBackupLocks(){unlockFaultFiles();endConfigMutation();}
bool tryPinBackupLease(){return backupLease.pin([]{return millis();});}
void unpinBackupLease(){backupLease.unpin([]{return millis();},releaseBackupLocks);}
static bool uploadAuthenticated(AsyncWebServerRequest* request);
static void serviceBackupLease(){backupLease.expire([]{return millis();},releaseBackupLocks);}
static bool fillBackupManifest(JsonDocument& doc) {
  if(!isFilesystemAvailable() || !LittleFS.totalBytes())return false;
  auto files=doc["files"].to<JsonArray>();
  const char* paths[]={"/history/kh.csv","/history/ph.csv","/history/gran.csv","/history/precision.csv","/history/last_titration.prog","/history/attempts.csv","/history/attempt_sources.csv","/diagnostics/faults-a.bin","/diagnostics/faults-b.bin"};
  for(auto path:paths){
    if(!LittleFS.exists(path))continue;
    File f=LittleFS.open(path,"r");if(!f)return false;
    auto entry=files.add<JsonObject>();entry["path"]=path;entry["size"]=f.size();f.close();
  }
  return !doc.overflowed();
}
struct WebMessage { uint32_t clientId; uint16_t length; char bytes[768]; };
static OwnerQueue<WebMessage,8> webMessages;
static void enqueueWebMessage(AsyncWebSocketClient* client, void* arg, uint8_t* data, size_t len) {
  auto* frame=static_cast<AwsFrameInfo*>(arg);
  if (!frame->final || frame->index || frame->len!=len || frame->opcode!=WS_TEXT || len>=sizeof(WebMessage::bytes)) { client->close(); return; }
  JsonDocument doc;
  if (deserializeJson(doc,data,len)) return;
  if (!strcmp(doc["type"] | "","cmd") && !strcmp(doc["cmd"] | "","abort")) { requestAbort(); return; }
  const char* type=doc["type"]|"";
  if(isDeviceBusy() && (!strcmp(type,"cmd") || !strcmp(type,"config") || !strcmp(type,"schedule"))) {
    JsonDocument reply;reply["type"]=!strcmp(type,"config")?"configResult":!strcmp(type,"schedule")?"scheduleResult":"error";
    reply["requestId"]=doc["requestId"]|0U;reply["key"]=doc["key"]|"";reply["ok"]=false;
    reply["reason"]="Device busy; request was not queued.";reply["text"]="Device busy; request was not queued.";
    String payload;serializeJson(reply,payload);client->text(payload);return;
  }
  WebMessage message{}; message.clientId=client->id(); message.length=len;
  memcpy(message.bytes,data,len);
  if (!webMessages.push(message)) client->close(); // Reconnect makes an unacknowledged write explicit.
}
static void serviceWebMessages() {
  WebMessage message;
  while (webMessages.pop(message)) {
    auto* client=ws.client(message.clientId);
    if (!client || client->status()!=WS_CONNECTED) continue;
    AwsFrameInfo frame{}; frame.final=true; frame.len=message.length; frame.opcode=WS_TEXT;
    handleWebSocketMessage(client,&frame,reinterpret_cast<uint8_t*>(message.bytes),message.length);
  }
}

void onWebSocketEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                      AwsEventType type, void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      // Defer data sending to loopTask (Core 1) — calling broadcastState/sendMesData
      // from the AsyncTCP task (Core 0) races on static buffers and ws.textAll()
      {
        unsigned head = pendingWSHead.load(std::memory_order_relaxed);
        unsigned next = (head + 1) % WS_INIT_QUEUE_SIZE;
        if (next == pendingWSTail.load(std::memory_order_acquire)) {
          client->close(); // Let the browser reconnect instead of leaving it uninitialized.
        } else {
          pendingWSClients[head] = client->id();
          pendingWSHead.store(next, std::memory_order_release);
        }
      }
      break;
    case WS_EVT_DISCONNECT:
      break;
    case WS_EVT_DATA:
      enqueueWebMessage(client, arg, data, len);
      break;
    case WS_EVT_PONG:
    case WS_EVT_ERROR:
      break;
  }
}

// Read one line from a File into a fixed buffer (no heap allocation).
// Returns line length, or 0 if no data / empty line.
static int readCSVLine(File& f, char* buf, int bufSize) {
  int len = 0;
  while (f.available() && len < bufSize - 1) {
    char ch = f.read();
    if (ch == '\n') break;
    if (ch == '\r') continue;
    buf[len++] = ch;
  }
  buf[len] = '\0';
  return len;
}

static void sendHistoryFailure(uint32_t clientId, const char* sensor, uint32_t requestId, const char* reason) {
  AsyncWebSocketClient* client=ws.client(clientId);
  if(!client || client->status()!=WS_CONNECTED)return;
  JsonDocument reply; reply["type"]="history";reply["sensor"]=sensor;
  reply["requestId"]=requestId;reply["error"]=reason;
  String payload;serializeJson(reply,payload);client->text(payload);
}

// Process a deferred getHistory request on Core 1.
// Uses sscanf for CSV parsing (zero heap allocation) instead of String::substring().
static void processHistoryRequest(const PendingHistoryReq& req) {
  if (ESP.getFreeHeap() < HEAP_CRITICAL_THRESHOLD) {
    sendHistoryFailure(req.clientId,req.sensor,req.requestId,"Device memory low");
    Serial.printf("WARNING: History request skipped, heap=%u\n", ESP.getFreeHeap());
    return;
  }

  const char* sensor = req.sensor;
  int days = req.days;
  uint32_t clientId = req.clientId;

  // Validate sensor name (alphanumeric only, prevents path traversal)
  for (const char* p = sensor; *p; p++) {
    if (!isalnum(*p)) return;
  }

  char filename[32];
  snprintf(filename, sizeof(filename), "/history/%s.csv", sensor);
  if (!LittleFS.exists(filename)) {
    AsyncWebSocketClient* c=ws.client(clientId);
    if (c && c->status()==WS_CONNECTED) {
      JsonDocument empty; empty["type"]="history"; empty["sensor"]=sensor;
      empty["requestId"]=req.requestId; empty["data"].to<JsonArray>();
      String payload; serializeJson(empty,payload); c->text(payload);
    }
    return;
  }
  File f = LittleFS.open(filename, "r");
  if (!f) {sendHistoryFailure(clientId,sensor,req.requestId,"Could not read history");return;}

  uint32_t cutoff = (uint32_t)time(nullptr) - ((uint32_t)days * 86400UL);

  AsyncWebSocketClient* client = ws.client(clientId);
  if (!client || client->status() != WS_CONNECTED) {
    f.close();
    return;
  }

  JsonDocument resp;
  resp["type"] = "history";
  resp["sensor"] = sensor;
  resp["requestId"] = req.requestId;
  JsonArray dataArr = resp["data"].to<JsonArray>();

  char line[256];

  if (strcmp(sensor, "precision") == 0) {
    while (f.available()) {
      if (readCSVLine(f, line, sizeof(line)) == 0) continue;
      uint32_t ts; int n, elapsedSec;
      float mean, sd, vmin, vmax;
      if (sscanf(line, "%u,%d,%f,%f,%f,%f,%d", &ts, &n, &mean, &sd, &vmin, &vmax, &elapsedSec) != 7) continue;
      if (ts < cutoff) continue;
      if (dataArr.size() >= 150) dataArr.remove(0);
      JsonArray pt = dataArr.add<JsonArray>();
      pt.add(ts); pt.add(n); pt.add(mean); pt.add(sd); pt.add(vmin); pt.add(vmax); pt.add(elapsedSec);
    }
  } else if (strcmp(sensor, "gran") == 0) {
    while (f.available()) {
      if (readCSVLine(f, line, sizeof(line)) == 0) continue;
      uint32_t ts;
      float r2, eq, eph, conf = 0, khG = 0, khE = 0, noiseMv = 0, ci = 0;
      float dropUL = 0, titRPM = 0, sPH = 0, aEff = 0, wLo = 0, wHi = 0, slopeR = 0;
      int mth = 0, reversals = 0;
      int parsed = sscanf(line, "%u,%f,%f,%f,%d,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f,%f,%f,%f",
                          &ts, &r2, &eq, &eph, &mth, &conf, &khG, &khE,
                          &noiseMv, &reversals, &dropUL, &titRPM, &ci, &sPH, &aEff, &wLo, &wHi, &slopeR);
      if (parsed < 4) continue;
      if (ts < cutoff) continue;
      // JSON field order matches existing browser expectations; index 11 = slope ratio
      if (dataArr.size() >= 150) dataArr.remove(0);
      JsonArray pt = dataArr.add<JsonArray>();
      pt.add(ts); pt.add(r2); pt.add(eq); pt.add(eph);
      pt.add(mth); pt.add(khG); pt.add(khE);
      pt.add(noiseMv); pt.add(reversals); pt.add(conf); pt.add(ci);
      pt.add(parsed >= 18 ? slopeR : 0);
    }
  } else {
    // KH/pH CSV: timestamp,value
    while (f.available()) {
      if (readCSVLine(f, line, sizeof(line)) == 0) continue;
      uint32_t ts; float val;
      if (sscanf(line, "%u,%f", &ts, &val) != 2) continue;
      if (ts < cutoff) continue;
      if (dataArr.size() >= 150) dataArr.remove(0);
      JsonArray pt = dataArr.add<JsonArray>();
      pt.add(ts); pt.add(val);
    }
  }
  f.close();

  String payload;
  payload.reserve(measureJson(resp)+1);
  serializeJson(resp,payload);
  client->text(payload);
}

// Called from loop() on Core 1 only — sends initial state to newly connected WebSocket clients
// and processes deferred broadcastState requests from config handlers.
void handlePendingWSClient() {
  serviceBackupLease();
  serviceWebMessages();
  while (pendingWSTail.load(std::memory_order_relaxed) != pendingWSHead.load(std::memory_order_acquire)) {
    unsigned tail = pendingWSTail.load(std::memory_order_relaxed);
    uint32_t id = pendingWSClients[tail];
    pendingWSTail.store((tail + 1) % WS_INIT_QUEUE_SIZE, std::memory_order_release);
    AsyncWebSocketClient* c = ws.client(id);
    if (c && c->status() == WS_CONNECTED) {
      broadcastState();
      sendMesData(c);
      sendLogData(c);
      sendGranData(c);
    }
  }
  if (stateDirty.exchange(false, std::memory_order_acquire)) {
    broadcastState();
  }
  // Drain pending history request queue (up to HIST_QUEUE_SIZE per loop iteration)
  while (histQueueTail.load(std::memory_order_acquire) != histQueueHead.load(std::memory_order_acquire)) {
    int tail = histQueueTail.load(std::memory_order_relaxed);
    processHistoryRequest(histQueue[tail]);
    histQueueTail.store((tail + 1) % HIST_QUEUE_SIZE, std::memory_order_release);
  }
}

static void handleWebSocketMessage(AsyncWebSocketClient* client, void* arg, uint8_t* data, size_t len) {
  AwsFrameInfo* info = (AwsFrameInfo*)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, (char*)data, len);
    if (err) return;

    const char* type = doc["type"];
    if (!type) return;
    auto mutationResult = [&](bool ok, const char* reason = "") {
      JsonDocument reply;
      const bool config = strcmp(type,"config")==0;
      reply["type"] = config ? "configResult" : "scheduleResult";
      reply["requestId"] = doc["requestId"] | 0U;
      if (ok && !configStore.writesSucceeded()) { ok=false; reason="Storage write failed; settings were not fully saved. Reload and retry."; }
      reply["ok"] = ok;
      reply["reason"] = reason;
      const char* key = doc["key"] | "";
      if (config) {
        reply["key"] = key;
        if(ok && strcmp(key,"mqtt_pass")!=0)reply["value"]=doc["value"];
        reply["rebootRequired"] = ok && (strcmp(key,"device_name")==0 || strcmp(key,"timezone")==0 || strcmp(key,"ph_sensor")==0 || strncmp(key,"mqtt_",5)==0);
      }
      String payload; serializeJson(reply,payload); client->text(payload);
    };
    const bool mutation = strcmp(type, "config") == 0 || strcmp(type, "schedule") == 0;
    ConfigMutationGuard mutationGuard(mutation);
    if (mutation && !mutationGuard) {
      mutationResult(false,"Device busy; try again when idle.");
      return;
    }

    if (mutation) configStore.beginWriteCheck();
    if (strcmp(type, "cmd") == 0) {
      const char* cmd = doc["cmd"];
      if (cmd) executeCommand(cmd);
    } else if (strcmp(type, "config") == 0) {
      const char* key = doc["key"];
      if (!key) return;
      if (!doc["value"].is<JsonVariant>()) return;

      // Helper: send config result to the requesting client
      auto sendConfigResult = [&](const char*, bool ok) {
        mutationResult(ok,ok ? "" : "Value outside supported range or calibration could not be saved.");
      };

      // Device name is a string config — handle separately
      if (strcmp(key, "device_name") == 0) {
        const char* name = doc["value"].as<const char*>();
        if (name && strlen(name) >= 1 && strlen(name) <= 20) {
          // Validate: alphanumeric and hyphens only
          bool valid = true;
          for (const char* p = name; *p; p++) {
            if (!isalnum(*p) && *p != '-') { valid = false; break; }
          }
          if (valid) {
            configStore.setDeviceName(name);
            sendConfigResult(key, true);
            addLogEntry('m', "Device name changed. Reboot to apply.");
            stateDirty.store(true, std::memory_order_release);
          } else {
            sendConfigResult(key, false);
          }
        } else {
          sendConfigResult(key, false);
        }
        return;
      }
      if (strcmp(key, "timezone") == 0) {
        const char* tz = doc["value"].as<const char*>();
        if (tz && strlen(tz) >= 3 && strlen(tz) <= 45) {
          configStore.setTimezone(tz);
          sendConfigResult(key, true);
          addLogEntry('m', "Timezone changed. Reboot to apply.");
        } else {
          sendConfigResult(key, false);
        }
        return;
      }
      if (strcmp(key, "mqtt_server") == 0 || strcmp(key, "mqtt_user") == 0 || strcmp(key, "mqtt_pass") == 0) {
        const char* val = doc["value"].as<const char*>();
        size_t maxLength=strcmp(key,"mqtt_server")==0 ? 63 : 31;
        if (!val || strlen(val)>maxLength) {sendConfigResult(key,false);return;}
        char srv[65], user[33], pass[33];
        configStore.getMqttServer(srv, sizeof(srv));
        configStore.getMqttUsername(user, sizeof(user));
        configStore.getMqttPassword(pass, sizeof(pass));
        int port = configStore.getMqttPort();
        if (strcmp(key, "mqtt_server") == 0) strncpy(srv, val, sizeof(srv) - 1);
        else if (strcmp(key, "mqtt_user") == 0) strncpy(user, val, sizeof(user) - 1);
        else if (strcmp(key, "mqtt_pass") == 0) strncpy(pass, val, sizeof(pass) - 1);
        configStore.setMqttConfig(srv, port, user, pass);
        sendConfigResult(key, true);
        addLogEntry('m', "MQTT config changed. Reboot to apply.");
        stateDirty.store(true, std::memory_order_release);
        return;
      }
      if (strcmp(key, "mqtt_port") == 0) {
        if(!doc["value"].is<double>() || !validUIConfigNumber(key,doc["value"].as<double>())) {sendConfigResult(key,false);return;}
        int port = doc["value"].as<int>();
        if (port < 1 || port > 65535) { sendConfigResult(key, false); return; }
        char srv[65], user[33], pass[33];
        configStore.getMqttServer(srv, sizeof(srv));
        configStore.getMqttUsername(user, sizeof(user));
        configStore.getMqttPassword(pass, sizeof(pass));
        configStore.setMqttConfig(srv, port, user, pass);
        sendConfigResult(key, true);
        addLogEntry('m', "MQTT config changed. Reboot to apply.");
        stateDirty.store(true, std::memory_order_release);
        return;
      }

      if(!doc["value"].is<double>() || !validUIConfigNumber(key,doc["value"].as<double>())) {sendConfigResult(key,false);return;}
      float value = doc["value"];
      if (!isfinite(value)) { sendConfigResult(key, false); return; }
      bool saved = true;

      if (strcmp(key, "titration_vol") == 0 && value >= 1 && value <= 100) {
        if (configStore.getPendingTitrationCalUnits() > 0) {
          saved = configStore.savePendingTitrationCalibration(value);
          if (saved) {
            configStore.setTitrationCalTimestamp((uint32_t)time(nullptr));
          }
        } else configStore.setTitrationVolume(value);
      }
      else if (strcmp(key, "correction_factor") == 0 && value >= 0.5f && value <= 2.0f) configStore.setCorrectionFactor(value);
      else if (strcmp(key, "hcl_molarity") == 0 && value > 0 && value <= 1) configStore.setHClMolarity(value);
      else if (strcmp(key, "hcl_volume") == 0 && value >= 0) { configStore.setHClVolume(value); cachedHClVol = configStore.getHClVolume(); }
      else if (strcmp(key, "cal_drops") == 0) saved = false; // unit count belongs to the staged replay
      else if (strcmp(key, "fast_ph") == 0 && value >= GRAN_REGION_PH && value <= 7.0f) configStore.setFastTitrationPH(value);
      else if (strcmp(key, "endpoint_method") == 0) configStore.setEndpointMethod((uint8_t)value);
      else if (strcmp(key, "min_start_ph") == 0 && value >= 6.0f && value <= 9.0f) configStore.setMinStartPH(value);
      else if (strcmp(key, "stab_timeout") == 0) {
        configStore.setStabilizationTimeout((int)value);
        setStabilizationTimeoutMs(configStore.getStabilizationTimeout());
      }
      else if (strcmp(key, "mix_delay") == 0) {
        configStore.setMixDelay((int)value);
      }
      else if (strcmp(key, "gran_min_r2") == 0 && value >= 0.990f && value <= 1.000f) {
        configStore.setGranMinR2(value);
      }
      else if (strcmp(key, "num_washes") == 0) { configStore.setNumWashes((int)value); }
      else if (strcmp(key, "scavenge") == 0) { configStore.setScavengeEnabled((int)value != 0); }
      else if (strcmp(key, "drop_ul") == 0) { configStore.setDropVolumeUL(value); }
      else if (strcmp(key, "gran_readings") == 0) { configStore.setGranReadings((int)value); }
      else if (strcmp(key, "kh_ema_alpha") == 0) { publishError("KH smoothing has been retired; MQTT publishes actual KH"); }
      else if (strcmp(key, "gran_burst_rpm") == 0)   { configStore.setGranBurstRPM(value); }
      else if (strcmp(key, "gran_burst_accel") == 0) { configStore.setGranBurstAccel((uint32_t)value); }
      else if (strcmp(key, "fast_phase_rpm") == 0) { configStore.setFastPhaseRPM(value); }
      else if (strcmp(key, "sample_pump_rpm") == 0 && value >= 20.0f && value <= 250.0f) { configStore.setSamplePumpRPM(value); }
      else if (strcmp(key, "sample_cal_revs") == 0 && (int)value >= 50) {
        configStore.setSampleCalRevolutions((int)value);
      }
      else if (strcmp(key, "sample_cal_vol") == 0 && value > 0.1f) {
        // User entered measured volume from sample pump calibration
        int calRevs = configStore.getPendingSampleCalRevolutions();
        float oldRPM = configStore.getSampleCalRevsPerML();
        float oldVol = (oldRPM > 0) ? (float)calRevs / oldRPM : 0;
        float revsPerML = (float)calRevs / value;
        if (!configStore.savePendingSampleCalibration(value)) {
          publishError("Run sample calibration successfully before saving its measured volume");
          sendConfigResult(key, false);
          return;
        }
        char buf[96];
        snprintf(buf, sizeof(buf), "Sample pump: %.2f revs/mL (%.1f -> %.1f mL @ %d revs)",
                 revsPerML, oldVol, value, calRevs);
        addLogEntry('m', buf);
        stateDirty.store(true, std::memory_order_release);
      }
      else if (strcmp(key, "fill_brst_n") == 0) { configStore.setFillBurstCount((int)value); }
      else if (strcmp(key, "fill_pls_n") == 0)  { configStore.setFillPulseCount((int)value); }
      else if (strcmp(key, "max_acid_ml") == 0) { publishError("Acid limit is calculated automatically from calibration"); }
      else if (strcmp(key, "fast_step_ul") == 0) { configStore.setFastStepUL((int)value); }
      else if (strcmp(key, "meas_temp_c") == 0) { configStore.setMeasTempC(value); }
      else if (strcmp(key, "buf_ph4") == 0 && value >= 3.0f && value <= 5.0f) {
        configStore.setBufferPH4(value); updateCalibrationFit();
      }
      else if (strcmp(key, "buf_ph7") == 0 && value >= 6.0f && value <= 8.0f) {
        configStore.setBufferPH7(value); updateCalibrationFit();
      }
      else if (strcmp(key, "buf_ph10") == 0 && value >= 9.0f && value <= 11.0f) {
        configStore.setBufferPH10(value); updateCalibrationFit();
      }
      else if (strcmp(key, "slope_hours") == 0) {
        configStore.setSlopeWindowHours((int)value);
        computeKHSlope();  // refresh cached slope with new window
        computePredictionCurve();
      }
      else if (strcmp(key, "ph_sensor") == 0) {
        configStore.setPhSensorType((uint8_t)(int)value);
        addLogEntry('m', "pH sensor setting changed. Reboot to apply.");
      }
      else if (strcmp(key, "use_ads1115") == 0) {
        // Legacy: map boolean to sensor type for backward compatibility
        configStore.setPhSensorType((int)value == 1 ? PH_SENSOR_ADS1115 : PH_SENSOR_INTERNAL);
        addLogEntry('m', "pH sensor setting changed. Reboot to apply.");
      }
      else if (strcmp(key,"sample_driver_mode")==0) { configStore.setDriverMode(true,(uint8_t)value); }
      else if (strcmp(key,"titrate_driver_mode")==0) { configStore.setDriverMode(false,(uint8_t)value); }
      else if (strcmp(key, "sample_spreadcycle") == 0) {
        configStore.setSampleSpreadCycle((int)value == 1);
        // Applied by the owner task during the next preflight.
      }
      else if (strcmp(key, "titrate_spreadcycle") == 0) {
        configStore.setTitrateSpreadCycle((int)value == 1);
        // Applied by the owner task during the next preflight.
      }
      else {
        saved = false;
      }

      sendConfigResult(key, saved);
      if (saved) {
        stateDirty.store(true, std::memory_order_release);
      }
    } else if (strcmp(type, "schedule") == 0) {
      bool valid=true;
      if(!doc["mode"].isNull()) valid=doc["mode"].is<int>() && doc["mode"].as<int>()>=0 && doc["mode"].as<int>()<=2;
      if(!doc["intervalHours"].isNull()) {
        int h=doc["intervalHours"].as<int>();
        valid=valid && doc["intervalHours"].is<int>() && (h==1||h==2||h==3||h==4||h==6||h==8||h==12||h==24);
      }
      if(!doc["anchorTime"].isNull()) valid=valid && doc["anchorTime"].is<int>() && doc["anchorTime"].as<int>()>=0 && doc["anchorTime"].as<int>()<=1439;
      if(!doc["slots"].isNull()) {
        valid=valid && doc["slots"].is<JsonArray>() && doc["slots"].size()<=8;
        for(JsonVariant t:doc["slots"].as<JsonArray>()) valid=valid && t.is<int>() && t.as<int>()>=0 && t.as<int>()<=1439;
      }
      if(!valid){mutationResult(false,"Invalid schedule; choose valid times and interval.");return;}
      auto schedule=configStore.getScheduleConfig();
      if(!doc["mode"].isNull())schedule.mode=doc["mode"].as<uint8_t>();
      if(!doc["intervalHours"].isNull())schedule.interval=doc["intervalHours"].as<uint8_t>();
      if(!doc["anchorTime"].isNull())schedule.anchor=doc["anchorTime"].as<uint16_t>();
      if(!doc["slots"].isNull()) {
        schedule.count=doc["slots"].size();
        for(uint8_t i=0;i<schedule.count;++i)schedule.slots[i]=doc["slots"][i].as<uint16_t>();
      }
      if(!configStore.saveScheduleConfig(schedule)){mutationResult(false,"Schedule could not be saved.");return;}
      scheduler.resetDailyFlags();
      publishAllConfigStates();
      stateDirty.store(true, std::memory_order_release);
      mutationResult(true);
    } else if (strcmp(type, "getHistory") == 0) {
      // Defer to Core 1 — file I/O + JSON serialization too heavy for AsyncTCP stack
      const char* sensor = doc["sensor"];
      if (!sensor || strlen(sensor) > 10) return;
      int days = doc["days"] | 7;
      if (days < 1) days = 1;
      if (days > 90) days = 90;
      int head = histQueueHead.load(std::memory_order_relaxed);
      int next = (head + 1) % HIST_QUEUE_SIZE;
      if (next != histQueueTail.load(std::memory_order_acquire)) {
        histQueue[head].clientId = client->id();
        strncpy(histQueue[head].sensor, sensor, sizeof(histQueue[head].sensor) - 1);
        histQueue[head].sensor[sizeof(histQueue[head].sensor) - 1] = '\0';
        histQueue[head].days = days;
        histQueue[head].requestId = doc["requestId"] | 0U;
        histQueueHead.store(next, std::memory_order_release);
      } else sendHistoryFailure(client->id(),sensor,doc["requestId"] | 0U,"History queue full");
    }
  }
}

void calibratePH(int bufferPH) {
  if (!isPHAcquisitionReady()) { publishError("Configured pH sensor unavailable"); return; }
  // Read temperature for buffer pH compensation (DS18B20 → fallback to config)
  float calTemp=NAN;
  bool sensorTemperature=acquireTemperature(10000,3000,calTemp);
  if(!sensorTemperature){calTemp=configStore.getMeasTempC();publishMessage("Calibration temperature: configured fallback");}
  else publishMessage("Calibration temperature: fresh sensor reading");
  if(isAbortRequested()){publishError("Calibration cancelled");return;}
  if (!isfinite(calTemp)) { publishError("Calibration rejected: invalid temperature"); return; }

  char calMsg[64];
  snprintf(calMsg, sizeof(calMsg), "Calibrating pH %d at %.1f°C...", bufferPH, calTemp);
  publishMessage(calMsg);

  // EZO pH: calibration is handled by the EZO circuit itself
  if (isEZOActive()) {
    const char* calPoint;
    switch (bufferPH) {
      case 7:  calPoint = "mid";  break;
      case 4:  calPoint = "low";  break;
      case 10: calPoint = "high"; break;
      default: return;
    }

    startStirrer();
    delay(STIRRER_WARMUP_MS);

    // Let EZO stabilize on buffer solution with a few reads
    for (int i = 0; i < 5; i++) {
      if (isAbortRequested() || !isfinite(ezoReadPH(calTemp))) { stopStirrer(); publishError("Calibration cancelled or sensor unavailable"); return; }
    }
    if (isAbortRequested()) { stopStirrer(); return; }

    float actualPH = bufferPHAtTemp(bufferPH, calTemp);
    bool ok = ezoCalibrate(calPoint, actualPH);
    stopStirrer();

    if (ok) {
      configStore.setCalTempC(calTemp);
      ezoQueryCalStatus();
      uint32_t now = (uint32_t)time(nullptr);
      if (now > MIN_VALID_EPOCH) configStore.setCalTimestamp(now);

      char msg[48];
      snprintf(msg, sizeof(msg), "EZO calibrated %s (pH %.2f)", calPoint, actualPH);
      publishMessage(msg);

      // Report probe health from EZO slope
      char reason[96];
      const char* health = getProbeHealthDetail(reason, sizeof(reason));
      if (strcmp(health, "Good") != 0) {
        char hBuf[128];
        snprintf(hBuf, sizeof(hBuf), "Warning: Probe %s — %s", health, reason);
        publishError(hBuf);
      }
      broadcastState();  // Push updated slopes and health to UI
    } else {
      publishError("EZO calibration failed — check probe and buffer");
    }
    return;
  }

  // Analog probe calibration (ADS1115 or internal ADC)
  startStirrer();
  delay(STIRRER_WARMUP_MS);
  float v = measureVoltage(isExternalADCActive() ? 20 : 100);
  float minV = v, maxV = v;
  bool valid = isfinite(v);
  for (int i = 0; i < 4; ++i) {
    float next = measureVoltage(isExternalADCActive() ? 20 : 100);
    valid = valid && isfinite(next);
    minV = fminf(minV, next); maxV = fmaxf(maxV, next);
    v += next;
  }
  v /= 5;
  stopStirrer();
  if (isAbortRequested()) { publishError("Calibration cancelled; previous calibration preserved"); return; }
  if (!valid || !validCalibrationVoltage(v, maxV - minV, calTemp)) {
    publishError("Calibration rejected: invalid or unstable voltage; previous calibration preserved");
    return;
  }
  const uint32_t calibrationTime=(uint32_t)time(nullptr);
  const bool ext=isExternalADCActive();
  if (isAbortRequested() || !configStore.saveAnalogCalibration(ext,bufferPH,v,calTemp,calibrationTime)) {
    publishError("Calibration not saved; previous calibration preserved"); return;
  }
  voltage_4PH=ext?configStore.getVoltage4PHExt():configStore.getVoltage4PH();
  voltage_7PH=ext?configStore.getVoltage7PHExt():configStore.getVoltage7PH();
  voltage_10PH=ext?configStore.getVoltage10PHExt():configStore.getVoltage10PH();
  float actualPH=bufferPHAtTemp(bufferPH,calTemp);
  updateCalibrationFit();
  uint32_t now = (uint32_t)time(nullptr);
  if (now > MIN_VALID_EPOCH) {
    configStore.setCalTimestamp(now);
    if (isCalibrationValid()) configStore.addSlopeEntry(now, getAcidSlope(), getProbeAsymmetry());
  }
  char msg[32];
  snprintf(msg, sizeof(msg), "Calibrated pH %.2f", actualPH);
  publishMessage(msg);
  if (isCalibrationValid()) {
    char reason[96];
    const char* health = getProbeHealthDetail(reason, sizeof(reason));
    if (strcmp(health, "Good") != 0) {
      char hBuf[128];
      snprintf(hBuf, sizeof(hBuf), "Warning: Probe %s — %s", health, reason);
      publishError(hBuf);
    }
  }
}

extern void queueCommand(char cmd);

void executeCommand(const char* cmd) {
  if (!cmd) return;
  if (strcmp(cmd, "abort") != 0 && isDeviceBusy()) {
    publishError("Device busy: command rejected"); return;
  }
  if (strcmp(cmd, "measure_raw") == 0 || strcmp(cmd, "R") == 0) {
    queueCommand('R'); return;
  }
  if (strcmp(cmd, "k") == 0 || strcmp(cmd, "t") == 0) {
    // Defer long-running ops to loopTask — running them on the AsyncTCP
    // task blocks WebSocket/WiFi processing and causes watchdog resets
    queueCommand(cmd[0]);
    return;
  } else if (strcmp(cmd, "p") == 0) {
    // Defer to loopTask — measurePH blocks ~7s (stabilization + 100 readings)
    queueCommand('p');
    return;
  } else if (strcmp(cmd, "f") == 0 || strcmp(cmd, "s") == 0 || strcmp(cmd, "r") == 0 || strcmp(cmd, "v") == 0) {
    // Defer motor/ADC ops to loopTask — these block for seconds
    queueCommand(cmd[0]);
    return;
  } else if (strcmp(cmd, "m") == 0) {
    // Defer to loopTask — startStirrer() has a 1s kick delay
    queueCommand('m');
    return;
  } else if (strcmp(cmd, "e") == 0) {
    // Defer to loopTask — keep AsyncTCP task free
    queueCommand('e');
    return;
  } else if (strcmp(cmd, "d") == 0) {
    // Defer motor diagnostics to loopTask — runs motors for ~30s
    queueCommand('d');
    return;
  } else if (strcmp(cmd, "ds") == 0) {
    // Sample pump diagnostics only
    queueCommand('B');
    return;
  } else if (strcmp(cmd, "dt") == 0) {
    // Titration pump diagnostics only
    queueCommand('C');
    return;
  } else if (strcmp(cmd, "dispfast") == 0) {
    // Single-mode dispense test: fast-phase replica (gravimetric)
    queueCommand('X');
    return;
  } else if (strcmp(cmd, "dispgran") == 0) {
    // Single-mode dispense test: Gran bursts, 200ms spacing
    queueCommand('Y');
    return;
  } else if (strcmp(cmd, "dispgranslow") == 0) {
    // Single-mode dispense test: Gran bursts, realistic 7s spacing
    queueCommand('Z');
    return;
  } else if (strcmp(cmd, "H") == 0) {
    // Defer hardware diagnostics to loopTask — runs ~90-120s
    queueCommand('H');
    return;
  } else if (strcmp(cmd, "precision") == 0) {
    // Defer precision test to loopTask — runs 3 full measurements (~2+ hours)
    queueCommand('P');
    return;
  } else if (strcmp(cmd, "gran_test") == 0) {
    // Defer Gran burst test to loopTask — dispenses 5 burst drops
    queueCommand('G');
    return;
  } else if (strcmp(cmd, "abort") == 0) {
    requestAbort();
    publishMessage("Aborting measurement...");
    return;
  } else if (strcmp(cmd, "cs") == 0) {
    // Defer sample pump calibration to loopTask
    queueCommand('S');
    return;
  } else if (strcmp(cmd, "cw") == 0) {
    // Defer tube cleaning to loopTask
    queueCommand('W');
    return;
  } else if (strcmp(cmd, "resetwifi") == 0) {
    ConfigMutationGuard guard; if (!guard) return;
    configStore.clearWifiCredentials();
    publishMessage("WiFi credentials cleared. Restarting into AP mode...");
    delay(500);
    ESP.restart();
  } else if (strcmp(cmd, "o") == 0) {
    ConfigMutationGuard guard; if (!guard) return;
    publishMessage("Restarting...");
    delay(100);
    ESP.restart();
  } else if (strcmp(cmd, "4") == 0 || strcmp(cmd, "7") == 0 || strcmp(cmd, "10") == 0) {
    // Defer to loopTask — calibratePH blocks ~10s (stirrer warmup + voltage measurement)
    queueCommand(strcmp(cmd, "10") == 0 ? 'A' : cmd[0]);  // '4','7','A' (A=pH10)
    return;
  }
  stateDirty.store(true, std::memory_order_release);
}

void broadcastTitrationStart(uint32_t runId) {
  curveRunId=runId;
  mesCount = 0;
  granBufCount = 0;
  granBufR2=granBufEqML=granBufWinLowML=granBufWinHighML=granBufSlopeML=granBufIntercept=0;
  granBufUsed=false;granBufNWindows=0;
  safeTextAll("{\"type\":\"mesStart\"}");
}

extern const char* currentUIOperation();

void broadcastState() {
  if (ws.count() == 0) return;

  JsonDocument doc;
  doc["type"] = "state";
  doc["busy"] = isDeviceBusy();
  doc["operation"] = currentUIOperation();
  doc["khTs"] = acceptedKHTs; doc["samplePhTs"] = samplePHTs;
  const auto& latest=observations.latest;
  if (latest.runId) {
    JsonObject a=doc["latestAttempt"].to<JsonObject>();
    a["runId"]=latest.runId; a["ts"]=latest.completedTimestamp;
    if (isfinite(latest.kh)) a["value"]=latest.kh;
    a["status"]=observations.accepted.runId==latest.runId ? "accepted" : !isfinite(latest.kh) || (latest.flags&Observation::HardwareFault) ? "failed" : latest.flags&Observation::Raw ? "raw" : "flagged";
    a["reason"]=latest.flags&Observation::HardwareFault ? "Hardware fault" : observations.accepted.runId!=latest.runId ? "Control value unchanged; see selected result" : "";
  }
  doc["runId"]=latest.runId;
  doc["rawRun"]=bool(latest.flags&Observation::Raw);
  doc["acceptedRunId"]=observations.accepted.runId;
  doc["curveRunId"]=curveRunId;
  doc["chamberPhTs"]=chamberPHTs;
  doc["measurementStale"]=observations.stale((uint32_t)time(nullptr),scheduler.freshnessLimitSeconds());
  doc["phSensorReady"]=isPHAcquisitionReady();
  doc["activePhSensor"]=getActivePHSensor();
  doc["deviceName"] = deviceName;
  doc["fwVersion"] = FW_VERSION;
  doc["ph"] = pH;
  doc["startPh"] = startPH;
  doc["units"] = units.load();
  doc["kh"] = cachedKH;
  doc["lastStartPh"] = cachedLastStartPH;
  doc["hclVol"] = configStore.getHClVolume();
  doc["rssi"] = wifiManager.getRSSI();
  doc["uptime"] = millis() / 1000;
  doc["freeHeap"] = ESP.getFreeHeap();
  doc["heapMin"] = heapMin;
  doc["mqttOk"] = mqttManager.isConnected();
  doc["wifiOk"] = wifiManager.isConnected();
  doc["ntpOk"] = scheduler.isTimeSynced();
  doc["nextMeas"] = scheduler.getNextMeasurementTime();
  auto temperature=copyTemperatureStatus();
  doc["water_temp"] = temperature.value;
  doc["measurement_temp_c"] = hasLastKHResult?lastKHResult.measurementTemp:NAN;
  doc["measurement_temperature_source"]=!hasLastKHResult||!isfinite(lastKHResult.measurementTemp)?"unavailable":lastKHResult.temperatureFromSensor?"sensor":"configured fallback";
  doc["temp_sensor"] = temperature.valid;
  doc["temperature_state"]=temperatureStateName(temperature.state);
  doc["temperature_age_s"]=temperature.sequence?(int)(temperature.ageMs/1000):-1;
  cachedFallbackTemp=configStore.getMeasTempC();
  doc["temperature_fallback_c"]=cachedFallbackTemp;
  auto recovery=copyRecoveryStatus();
  doc["storage_fault"]=recovery.storageFault;
  doc["motor_fault"]=recovery.motorFault;doc["recovery_active"]=recovery.recovering;
  doc["last_fault"]=recovery.lastError;doc["measurement_failed"]=recovery.measurementFailed;
  doc["lastCrash"]=lastCrashInfo;
  doc["sample_driver_mode"]=configStore.getDriverMode(true);doc["titrate_driver_mode"]=configStore.getDriverMode(false);
  doc["tmc"] = isTMCDetected();
  doc["stirrer"] = isStirrerRunning();
  doc["measuring"] = isMeasuringKH.load();
  doc["measPhase"] = currentMeasPhase.load();

  // KH trend slope (dKH/day) and regression parameters for client trend line
  doc["khSlope"]=nullptr;doc["khIntercept"]=nullptr;doc["slopeCI"]=nullptr;
  doc["khSlopeT0"]=cachedSlopeT0;doc["slopeNPts"]=cachedSlopeNPts;
  if (!isnan(cachedKHSlope)) {
    doc["khSlope"] = serialized(String(cachedKHSlope, 4));
    doc["khIntercept"] = serialized(String(cachedKHIntercept, 3));
    doc["khSlopeT0"] = cachedSlopeT0;
    doc["slopeNPts"] = cachedSlopeNPts;
    if (!isnan(cachedSlopeCI)) doc["slopeCI"] = serialized(String(cachedSlopeCI, 3));
  }

  // Prediction curve for chart forecast visualization
  doc["predCurve"].to<JsonArray>();
  if (predCurveCount > 0) {
    JsonArray pc = doc["predCurve"].to<JsonArray>();
    for (int i = 0; i < predCurveCount; i++) {
      JsonArray pt = pc.add<JsonArray>();
      pt.add(predCurveTs[i]);
      pt.add(serialized(String(predCurveKH[i], 2)));
    }
  }
  doc["predPoints"].to<JsonArray>();
  if (predPointCount > 0) {
    JsonArray pp = doc["predPoints"].to<JsonArray>();
    for (int i = 0; i < predPointCount; i++) {
      JsonArray pt = pp.add<JsonArray>();
      pt.add(predPointTs[i]);
      pt.add(serialized(String(predPointKH[i], 2)));
    }
  }

  if (!isnan(lastConfidence)) doc["confidence"] = lastConfidence;
  if (!isnan(lastKHResult.khCI)) doc["khCI"] = serialized(String(lastKHResult.khCI, 3));

  // Probe health
  JsonObject probe = doc["probe"].to<JsonObject>();
  probe["ezo"] = isEZOActive();
  probe["acidEff"] = getAcidEfficiency();
  probe["alkEff"] = getAlkalineEfficiency();
  probe["asymmetry"] = getProbeAsymmetry();
  if (isEZOActive()) {
    probe["calPoints"] = getEZOCalPoints();
  } else {
    probe["response"] = getLastStabilizationMs();
    probe["mV"] = voltage;
    probe["v4"] = voltage_4PH;
    probe["v7"] = voltage_7PH;
    probe["v10"] = voltage_10PH;
    float avgNoise = getAvgStabNoiseMv();
    if (avgNoise > 0) probe["noise"] = serialized(String(avgNoise, 1));
  }
  probe["health"] = getProbeHealth();
  uint32_t calTs = configStore.getCalTimestamp();
  if (calTs > 0) {
    time_t now = time(nullptr);
    probe["calAge"] = (now > (time_t)calTs) ? (int)((now - calTs) / 86400) : 0;
  } else {
    probe["calAge"] = -1;  // never calibrated
  }

  // Asymmetry history over calibrations
  ConfigStore::SlopeEntry slopeHist[ConfigStore::MAX_SLOPE_HISTORY];
  int slopeCount = configStore.getSlopeHistory(slopeHist, ConfigStore::MAX_SLOPE_HISTORY);
  if (slopeCount > 0) {
    JsonArray eh = probe["effHist"].to<JsonArray>();
    for (int i = 0; i < slopeCount; i++) {
      JsonArray entry = eh.add<JsonArray>();
      entry.add(slopeHist[i].timestamp);
      entry.add((int)(slopeHist[i].asymmetry * 10.0f + 0.5f) / 10.0f);  // 1 decimal
    }
  }

  // Config values
  JsonObject cfg = doc["config"].to<JsonObject>();
  cfg["device_name"] = deviceName;
  cfg["titration_vol"] = configStore.getTitrationVolume();
  cfg["correction_factor"] = configStore.getCorrectionFactor();
  cfg["hcl_molarity"] = configStore.getHClMolarity();
  cfg["hcl_volume"] = configStore.getHClVolume();
  cfg["cal_drops"] = configStore.getCalUnits();
  cfg["pending_titration_units"] = configStore.getPendingTitrationCalUnits();
  cfg["fast_ph"] = configStore.getFastTitrationPH();
  cfg["endpoint_method"] = configStore.getEndpointMethod();
  cfg["min_start_ph"] = configStore.getMinStartPH();
  cfg["stab_timeout"] = configStore.getStabilizationTimeout();
  cfg["mix_delay"] = configStore.getMixDelay();
  cfg["gran_min_r2"] = configStore.getGranMinR2();
  cfg["drop_ul"] = configStore.getDropVolumeUL();
  cfg["gran_burst_rpm"]  = configStore.getGranBurstRPM();
  cfg["gran_burst_accel"] = configStore.getGranBurstAccel();
  cfg["fast_phase_rpm"] = configStore.getFastPhaseRPM();
  cfg["sample_pump_rpm"] = configStore.getSamplePumpRPM();
  cfg["sample_cal_revs_per_ml"] = configStore.getSampleCalRevsPerML();
  cfg["sample_cal_revs"] = configStore.getSampleCalRevolutions();
  cfg["pending_sample_revs"] = configStore.getPendingSampleCalRevolutions();
  { float rpm = configStore.getSampleCalRevsPerML();
    int calRevs = configStore.getSampleCalRevolutions();
    cfg["sample_cal_vol"] = (rpm > 0) ? (float)calRevs / rpm : 0;
  }
  cfg["fill_brst_n"] = configStore.getFillBurstCount();
  cfg["fill_pls_n"] = configStore.getFillPulseCount();
  cfg["max_acid_ml"] = configStore.getMaxAcidML();
  cfg["fast_step_ul"] = configStore.getFastStepUL();
  cfg["meas_temp_c"] = configStore.getMeasTempC();
  cfg["buf_ph4"] = configStore.getBufferPH4();
  cfg["buf_ph7"] = configStore.getBufferPH7();
  cfg["buf_ph10"] = configStore.getBufferPH10();
  cfg["slope_hours"] = configStore.getSlopeWindowHours();
  cfg["num_washes"] = configStore.getNumWashes();
  cfg["scavenge"] = configStore.getScavengeEnabled() ? 1 : 0;
  cfg["gran_readings"] = configStore.getGranReadings();
  cfg["kh_ema_alpha"] = configStore.getKHEMAAlpha();
  cfg["timezone"] = configStore.getTimezone();
  { char mqSrv[65], mqUser[33];
    configStore.getMqttServer(mqSrv, sizeof(mqSrv));
    configStore.getMqttUsername(mqUser, sizeof(mqUser));
    cfg["mqtt_server"] = mqSrv;
    cfg["mqtt_port"] = configStore.getMqttPort();
    cfg["mqtt_user"] = mqUser;
    // Don't send password — show placeholder instead
    char mqPass[33];
    configStore.getMqttPassword(mqPass, sizeof(mqPass));
    cfg["mqtt_pass"] = strlen(mqPass) > 0 ? "********" : "";
  }
  cfg["ph_sensor"] = configStore.getPhSensorType();
  cfg["ph_sensor_name"] = getActivePHSensor();
  cfg["ads_active"] = isExternalADCActive();
  cfg["ads_fallback"] = isExternalADCFallback();
  cfg["ezo_active"] = isEZOActive();
  if (isEZOActive()) {
    cfg["ezo_cal_points"] = getEZOCalPoints();
    cfg["ezo_acid_slope"] = getEZOAcidSlope();
    cfg["ezo_base_slope"] = getEZOBaseSlope();
  }
  cfg["sample_driver_mode"]=configStore.getDriverMode(true);cfg["titrate_driver_mode"]=configStore.getDriverMode(false);
  cfg["sample_spreadcycle"] = configStore.getSampleSpreadCycle();
  cfg["titrate_spreadcycle"] = configStore.getTitrateSpreadCycle();

  // Pump calibration ages (days, -1 = never)
  time_t nowTs = time(nullptr);
  uint32_t sampCalTs = configStore.getSampleCalTimestamp();
  cfg["sample_cal_age"] = (sampCalTs > 0 && nowTs > (time_t)sampCalTs) ? (int)((nowTs - sampCalTs) / 86400) : -1;
  uint32_t titCalTs = configStore.getTitrationCalTimestamp();
  cfg["titration_cal_age"] = (titCalTs > 0 && nowTs > (time_t)titCalTs) ? (int)((nowTs - titCalTs) / 86400) : -1;

  // Schedule
  doc["schedMode"] = configStore.getScheduleMode();
  doc["intervalHours"] = configStore.getIntervalHours();
  doc["anchorTime"] = configStore.getAnchorTime();

  JsonArray sched = doc["schedule"].to<JsonArray>();
  uint8_t count = configStore.getScheduleCount();
  for (uint8_t i = 0; i < count; i++) {
    sched.add(configStore.getScheduleTime(i));
  }

  String payload;
  payload.reserve(measureJson(doc)+1);
  serializeJson(doc,payload);
  safeTextAll(payload.c_str());
}

// Lightweight state broadcast for use during motor/measurement yield callbacks.
// Uses cached temperature: no OneWire conversion may delay motor or sampling yields.
// Sends only RAM-resident values — zero NVS reads, no JsonDocument, no heap alloc.
// KH/lastStartPh/hclVol are cached in RAM at boot and after each measurement.
void broadcastStateLight() {
  if (ws.count() == 0) return;

  static char buf[768];
  char phText[16], startText[16], tempText[16];
  diagFloat(phText, sizeof(phText), pH, 3);
  diagFloat(startText, sizeof(startText), startPH, 2);
  const auto temperature=copyTemperatureStatus();
  const auto recovery=copyRecoveryStatus();
  diagFloat(tempText, sizeof(tempText), temperature.value, 1);
  int n = snprintf(buf, sizeof(buf),
    "{\"type\":\"state\",\"ph\":%s,\"startPh\":%s,\"units\":%d,"
    "\"uptime\":%lu,\"freeHeap\":%lu,\"heapMin\":%lu,"
    "\"operation\":\"%s\",\"busy\":%s,\"measuring\":%s,\"measPhase\":%d,\"rssi\":%d,"
    "\"wifiOk\":%s,\"mqttOk\":%s,\"ntpOk\":%s,"
    "\"stirrer\":%s,\"water_temp\":%s,\"temp_sensor\":%s,"
    "\"temperature_state\":\"%s\",\"temperature_age_s\":%ld,\"temperature_fallback_c\":%.1f,\"recovery_active\":%s,"
    "\"kh\":%.2f,\"lastStartPh\":%.2f,\"hclVol\":%.1f",
    phText, startText, units.load(),
    millis() / 1000,
    (unsigned long)ESP.getFreeHeap(), (unsigned long)heapMin,
    currentUIOperation(), isDeviceBusy() ? "true" : "false",
    isMeasuringKH.load() ? "true" : "false",
    currentMeasPhase.load(),
    wifiManager.getRSSI(),
    wifiManager.isConnected() ? "true" : "false",
    mqttManager.isConnected() ? "true" : "false",
    scheduler.isTimeSynced() ? "true" : "false",
    isStirrerRunning() ? "true" : "false",
    tempText,
    temperature.valid ? "true" : "false",
    temperatureStateName(temperature.state),temperature.sequence?(long)(temperature.ageMs/1000):-1L,cachedFallbackTemp,recovery.recovering?"true":"false",
    cachedKH, cachedLastStartPH, cachedHClVol);
  if(n<0 || (size_t)n>=sizeof(buf)-1)return;
  if (lastCrashInfo[0]) {
    n += snprintf(buf + n, sizeof(buf) - n, ",\"lastCrash\":\"%s\"", lastCrashInfo);
  }
  if(n<0 || (size_t)n>=sizeof(buf)-1)return;
  snprintf(buf + n, sizeof(buf) - n, "}");
  safeTextAll(buf);
}

void broadcastTitrationPH(float phVal, int unitsVal) {
  // Convert units to mL on the firmware side (avoids JS sync issues)
  float calU = (float)configStore.getCalUnits();
  float titV = configStore.getTitrationVolume();
  float ml = (calU > 0) ? ((float)unitsVal / calU * titV) : 0;

  // Downsample when buffer is full: average pairs to halve the count
  if (mesCount >= MES_BUF_MAX) {
    uint16_t pairs = mesCount / 2;
    for (uint16_t i = 0; i < pairs; i++) {
      mesBuffer[i].ml = mesBuffer[i * 2 + 1].ml; // keep later volume
      mesBuffer[i].ph = (mesBuffer[i * 2].ph + mesBuffer[i * 2 + 1].ph) / 2.0f;
      mesBuffer[i].mV = (mesBuffer[i * 2].mV + mesBuffer[i * 2 + 1].mV) / 2.0f;
    }
    // Preserve last point if odd count
    if (mesCount % 2 != 0) {
      mesBuffer[pairs] = mesBuffer[mesCount - 1];
      mesCount = pairs + 1;
    } else {
      mesCount = pairs;
    }
  }

  mesBuffer[mesCount].ml = ml;
  mesBuffer[mesCount].ph = phVal;
  mesBuffer[mesCount].mV = voltage;
  mesCount++;

  if (ws.count() == 0) return;

  JsonDocument doc;
  doc["type"] = "mesPh";
  doc["ph"] = phVal;
  doc["ml"] = ml;
  doc["mV"] = voltage;

  char buf[96];
  serializeJson(doc, buf, sizeof(buf));
  safeTextAll(buf);
}

void broadcastMessage(const char* msg) {
  uint32_t measurement = activityMeasurement();
  addLogEntry('m', msg, measurement);
  if (ws.count() == 0) return;
  JsonDocument doc;
  doc["type"] = "msg";
  doc["text"] = msg;
  doc["ts"] = (uint32_t)time(nullptr);
  doc["measurement"] = measurement;
  String payload;
  serializeJson(doc, payload);
  safeTextAll(payload.c_str());
}

void broadcastError(const char* msg) {
  if (!msg || msg[0] == '\0') return;  // Skip empty errors
  uint32_t measurement = activityMeasurement();
  addLogEntry('e', msg, measurement);
  if (ws.count() == 0) return;
  JsonDocument doc;
  doc["type"] = "error";
  doc["text"] = msg;
  doc["ts"] = (uint32_t)time(nullptr);
  doc["measurement"] = measurement;
  String payload;
  serializeJson(doc, payload);
  safeTextAll(payload.c_str());
}

void broadcastMotorDiag(const char* json) {
  if (ws.count() == 0) return;
  safeTextAll(json);
}

void broadcastProgress(int percent) {
  if (ws.count() == 0) return;
  char buf[32];
  snprintf(buf, sizeof(buf), "{\"type\":\"progress\",\"pct\":%d}", percent);
  safeTextAll(buf);
}

void broadcastRawJson(const char* json) {
  if (ws.count() == 0) return;
  safeTextAll(json);
}

void broadcastGranData(float r2, float eqML, bool usedGran,
                       float* pointsML, float* pointsF, int nPts,
                       float winLowML, float winHighML,
                       float slopeML, float intercept,
                       GranWindowResult* windows, int nWindows) {
  // Cache for replay to new WebSocket clients
  granBufR2 = r2;
  granBufEqML = eqML;
  granBufUsed = usedGran;
  granBufWinLowML = winLowML;
  granBufWinHighML = winHighML;
  granBufSlopeML = slopeML;
  granBufIntercept = intercept;
  granBufCount = (uint8_t)min(nPts, (int)GRAN_BUF_MAX);
  for (uint8_t i = 0; i < granBufCount; i++) {
    granBuffer[i] = { pointsML[i], pointsF[i] };
  }
  granBufNWindows = (uint8_t)min(nWindows, (int)MAX_GRAN_WINDOWS);
  if (windows) {
    for (uint8_t i = 0; i < granBufNWindows; i++) granBufWindows[i] = windows[i];
  } else {
    granBufNWindows = 0;
  }

  if (ws.count() == 0 || nPts == 0) return;

  JsonDocument doc;
  doc["type"] = "granData";
  doc["curveRunId"]=curveRunId;
  doc["r2"] = r2;
  doc["eqML"] = eqML;
  doc["used"] = usedGran;
  if (winLowML > 0) doc["winLowML"] = winLowML;
  if (winHighML > 0) doc["winHighML"] = winHighML;
  if (slopeML != 0) doc["slope"] = slopeML;
  if (intercept != 0) doc["intercept"] = intercept;

  JsonArray pts = doc["points"].to<JsonArray>();
  for (int i = 0; i < nPts; i++) {
    JsonArray pt = pts.add<JsonArray>();
    pt.add(pointsML[i]);
    pt.add(pointsF[i]);
  }

  if (nWindows > 0 && windows) {
    JsonArray wins = doc["windows"].to<JsonArray>();
    for (int i = 0; i < nWindows; i++) {
      JsonArray w = wins.add<JsonArray>();
      w.add(windows[i].low);
      w.add(windows[i].high);
      w.add(windows[i].r2);
      w.add(windows[i].valid ? 1 : 0);
      w.add(serialized(String(windows[i].eqUnits, 2))); // KH value (reused field)
      w.add(serialized(String(windows[i].eqSE, 4)));   // SE of equivalence point
    }
  }

  char buf[3072];
  size_t written = serializeJson(doc, buf, sizeof(buf));
  if (written > 0) safeTextAll(buf, written);
}

// Preserve earlier evidence; stop explicitly instead of filling the filesystem.
bool appendEvidenceLine(const char* path,const char* line) {
  const size_t length=strlen(line);
  File old=LittleFS.open(path,"r"); const size_t before=old?old.size():0;
  bool complete=true;
  if(before){old.seek(before-1);complete=old.read()=='\n';}
  old.close();
  if(!complete || !evidenceCanAppend(before,length,LittleFS.totalBytes()-LittleFS.usedBytes())) {
    markEvidenceStorageFault();publishError("History storage full or incomplete; export and archive evidence before continuing logging");return false;
  }
  File f=LittleFS.open(path,"a");
  if(!f){markEvidenceStorageFault();publishError("Could not open history for saving");return false;}
  const size_t written=f.print(line); f.flush(); const size_t after=f.size(); f.close();
  if(!evidenceWriteComplete(before,length,written,after)) {
    markEvidenceStorageFault();publishError("History write incomplete; previous evidence retained");return false;
  }
  return true;
}

// LittleFS rename replaces the destination atomically. Never unlink the original first.
static void pruneHistoryFile(const char* filename, uint32_t cutoff) {
  File source = LittleFS.open(filename, "r");
  if (!source) return;
  // Retained files are chronological: do not rewrite flash if nothing has expired.
  String first=source.readStringUntil('\n');
  int comma=first.indexOf(',');
  if(comma<0 || (uint32_t)first.substring(0,comma).toInt()>=cutoff){source.close();return;}
  source.seek(0);
  if(LittleFS.totalBytes()-LittleFS.usedBytes()<source.size()+EVIDENCE_RESERVE){source.close();markEvidenceStorageFault();return;}
  String temporary = String(filename) + ".tmp";
  File target = LittleFS.open(temporary, "w");
  if (!target) { source.close(); return; }
  bool ok = true;
  while (source.available()) {
    String line = source.readStringUntil('\n');
    yield();
    int comma = line.indexOf(',');
    if (comma < 0 || (uint32_t)line.substring(0, comma).toInt() < cutoff) continue;
    line += "\n";
    if (target.print(line) != line.length()) { ok = false; break; }
  }
  target.flush(); target.close(); source.close();
  if (!ok || !LittleFS.rename(temporary, filename)) {
    LittleFS.remove(temporary);
    publishError("History pruning failed; original retained");
  }
}

void appendHistory(const char* sensor, float value, uint32_t ts) {
  uint32_t retentionCutoff;
  if (!historyCutoff(ts, 10, retentionCutoff)) return; // before ANY filesystem mutation

  if (!sensor || strlen(sensor) > 10) return;
  char filename[32];
  snprintf(filename, sizeof(filename), "/history/%s.csv", sensor);

  // Ensure directory exists
  if (!LittleFS.exists("/history")) {
    if (!LittleFS.mkdir("/history")) {
      Serial.println("Error: failed to create /history directory");
      return;
    }
  }

  pruneHistoryFile(filename, retentionCutoff);

  if (ts < MIN_VALID_EPOCH) {
    // NTP not yet synced — warn user that data won't be saved
    Serial.printf("WARNING: Skipping history write for %s — NTP not synced (ts=%u)\n", sensor, ts);
    publishError("Warning: Time not synced (NTP) — measurement not saved to history");
    return;
  }

  char line[64];snprintf(line,sizeof(line),"%u,%.2f\n",ts,value);
  appendEvidenceLine(filename,line);
}

void appendGranHistory(float r2, float eqML, float endpointPH, bool usedGran, float confidence, float khGran, float khEndpoint, float probeNoiseMv, int phReversals, float dropUL, float titrationRPM, float khCI, uint32_t ts, float startPH, float acidEff, float winLow, float winHigh, float slopeRatio) {
  uint32_t retentionCutoff;
  if (!historyCutoff(ts, 10, retentionCutoff)) return; // before ANY filesystem mutation

  const char* filename = "/history/gran.csv";

  if (!LittleFS.exists("/history")) {
    if (!LittleFS.mkdir("/history")) {
      Serial.println("Error: failed to create /history directory");
      return;
    }
  }

  pruneHistoryFile(filename, retentionCutoff);

  if (ts < MIN_VALID_EPOCH) return;  // NTP not synced

  setFSCrashHint("appendGran");
  char line[512];
    snprintf(line,sizeof(line),"%u,%.5f,%.3f,%.2f,%d,%.2f,%.2f,%.2f,%.2f,%d,%.1f,%.1f,%.3f,%.2f,%.1f,%.2f,%.2f,%.3f\n", ts, r2, eqML, endpointPH, usedGran ? 1 : 0, confidence,
             isnan(khGran) ? 0.0f : khGran, isnan(khEndpoint) ? 0.0f : khEndpoint,
             isnan(probeNoiseMv) ? 0.0f : probeNoiseMv, phReversals, dropUL, titrationRPM,
             isnan(khCI) ? 0.0f : khCI,
             isnan(startPH) ? 0.0f : startPH,
             isnan(acidEff) ? 0.0f : acidEff,
             winLow, winHigh, slopeRatio);
  appendEvidenceLine(filename,line);
  clearFSCrashHint();
}

// --- Titration step program persistence (for calibration replay) ---
// The serialize/parse scratch is malloc'd transiently (a few KB, called only at
// measurement end / calibration start) — DRAM static segment is tight, so nothing
// is held permanently.

void saveTitrationProgram(const TitrationStep* steps, int len) {
  if (len <= 0) return;
  if (!LittleFS.exists("/history")) {
    if (!LittleFS.mkdir("/history")) {
      Serial.println("Error: failed to create /history for titration program");
      return;
    }
  }
  size_t cap = TITR_PROG_HEADER_BYTES + (size_t)len * TITR_STEP_WIRE_BYTES;
  uint8_t* buf = (uint8_t*)malloc(cap);
  if (!buf) { Serial.println("Warning: titration program buffer alloc failed"); return; }
  size_t n = titrationProgramSerialize(buf, cap, steps, len, (uint32_t)time(nullptr));
  if (n == 0) { free(buf); Serial.println("Warning: titration program serialize failed"); return; }
  setFSCrashHint("saveTitrProg");
  const char* temporary="/history/last_titration.prog.tmp";
  bool ok=false;
  if(LittleFS.totalBytes()-LittleFS.usedBytes()>=n+EVIDENCE_RESERVE) {
    File f=LittleFS.open(temporary,"w");
    if(f){ok=f.write(buf,n)==n;f.flush();ok=ok&&f.size()==n;f.close();}
    if(ok)ok=LittleFS.rename(temporary,"/history/last_titration.prog");
  }
  if(!ok){LittleFS.remove(temporary);markEvidenceStorageFault();publishError("Could not save titration program; previous program retained");}
  clearFSCrashHint();
  free(buf);
}

int loadTitrationProgram(TitrationStep* out, int maxSteps) {
  if (!LittleFS.exists("/history/last_titration.prog")) return 0;
  File f = LittleFS.open("/history/last_titration.prog", "r");
  if (!f) return 0;
  size_t sz = f.size();
  size_t cap = TITR_PROG_HEADER_BYTES + (size_t)maxSteps * TITR_STEP_WIRE_BYTES;
  if (sz == 0 || sz > cap) { f.close(); return 0; }
  uint8_t* buf = (uint8_t*)malloc(sz);
  if (!buf) { f.close(); return 0; }
  size_t rd = f.read(buf, sz);
  f.close();
  int c = (rd == sz) ? titrationProgramParse(buf, rd, out, maxSteps, nullptr) : -1;
  free(buf);
  return (c > 0) ? c : 0;
}

void appendPrecisionHistory(uint32_t ts, int n, float mean, float sd, float vmin, float vmax, unsigned long elapsedSec, float sdDetrended, float trendPerHour) {
  uint32_t retentionCutoff;
  if (!historyCutoff(ts, 90, retentionCutoff)) return; // before ANY filesystem mutation

  const char* filename = "/history/precision.csv";

  if (!LittleFS.exists("/history")) {
    if (!LittleFS.mkdir("/history")) return;
  }

  pruneHistoryFile(filename, retentionCutoff);

  if (ts < MIN_VALID_EPOCH) return;

  char line[256];
    snprintf(line,sizeof(line),"%u,%d,%.2f,%.3f,%.2f,%.2f,%lu,%.3f,%.3f\n", ts, n, mean, sd, vmin, vmax, elapsedSec, sdDetrended, trendPerHour);
  appendEvidenceLine(filename,line);
}

int getRecentKHValues(float* outValues, int maxCount) {
  const char* filename = "/history/kh.csv";
  if (!LittleFS.exists(filename)) return 0;

  File f = LittleFS.open(filename, "r");
  if (!f) return 0;

  // Read all values into a ring buffer to get the last N
  int cap = (maxCount > 10) ? 10 : maxCount;
  float ring[10];
  int count = 0;
  int head = 0;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    yield();
    if (line.length() == 0) continue;
    int comma = line.indexOf(',');
    if (comma < 0) continue;
    float val = line.substring(comma + 1).toFloat();
    if (val <= 0) continue;

    ring[head] = val;
    head = (head + 1) % cap;
    if (count < cap) count++;
  }
  f.close();

  // Copy ring buffer oldest-first into output
  int start = (count < cap) ? 0 : head;
  for (int i = 0; i < count; i++) {
    outValues[i] = ring[(start + i) % cap];
  }
  return count;
}

int getRecentKHValuesWithTime(uint32_t* outTimestamps, float* outValues, int maxCount) {
  const char* filename = "/history/kh.csv";
  if (!LittleFS.exists(filename)) return 0;

  File f = LittleFS.open(filename, "r");
  if (!f) return 0;

  int cap = (maxCount > 30) ? 30 : maxCount;
  uint32_t tsRing[30];
  float valRing[30];
  int count = 0;
  int head = 0;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    yield();
    if (line.length() == 0) continue;
    int comma = line.indexOf(',');
    if (comma < 0) continue;
    uint32_t ts = (uint32_t)strtoul(line.c_str(), nullptr, 10);
    float val = line.substring(comma + 1).toFloat();
    if (val <= 0 || ts < 1700000000UL) continue;

    tsRing[head] = ts;
    valRing[head] = val;
    head = (head + 1) % cap;
    if (count < cap) count++;
  }
  f.close();

  int start = (count < cap) ? 0 : head;
  for (int i = 0; i < count; i++) {
    outTimestamps[i] = tsRing[(start + i) % cap];
    outValues[i] = valRing[(start + i) % cap];
  }
  return count;
}

// Compute KH trend slope (dKH/day) from configurable lookback window using OLS on all raw points.
// Returns NAN if insufficient data (< 3 points).
float computeKHSlope() {
  cachedKHSlope=NAN;cachedKHIntercept=NAN;cachedSlopeCI=NAN;cachedSlopeT0=0;cachedSlopeNPts=0;
  const char* filename = "/history/kh.csv";
  if (!LittleFS.exists(filename)) return NAN;

  uint32_t now = (uint32_t)time(nullptr);
  if (now < MIN_VALID_EPOCH) return NAN;
  int slopeHours = configStore.getSlopeWindowHours();
  uint32_t cutoff = now - ((uint32_t)slopeHours * 3600);

  // Read recent KH values with timestamps
  static const int MAX_PTS = 200;
  uint32_t ts[MAX_PTS];
  float kh[MAX_PTS];
  int n = 0;

  File f = LittleFS.open(filename, "r");
  if (!f) return NAN;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    yield();
    if (line.length() == 0) continue;
    int comma = line.indexOf(',');
    if (comma < 0) continue;
    uint32_t t = line.substring(0, comma).toInt();
    float v = line.substring(comma + 1).toFloat();
    if (t >= cutoff && t <= now && isfinite(v) && v > 0 && v <= 12) {
      if(n==MAX_PTS){memmove(ts,ts+1,(MAX_PTS-1)*sizeof(*ts));memmove(kh,kh+1,(MAX_PTS-1)*sizeof(*kh));--n;}
      ts[n] = t;
      kh[n] = v;
      n++;
    }
  }
  f.close();

  if (n < 3) {
    Serial.printf("computeKHSlope: only %d points in %dh window (need 3)\n", n, slopeHours);
    return NAN;
  }

  // OLS regression on all raw points: x = time in days relative to first point
  double t0 = (double)ts[0];
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (int i = 0; i < n; i++) {
    double x = ((double)ts[i] - t0) / 86400.0;
    double y = (double)kh[i];
    sx += x; sy += y; sxx += x * x; sxy += x * y;
  }
  double denom = (double)n * sxx - sx * sx;
  if (fabs(denom) < 1e-12) return NAN;

  double slope = ((double)n * sxy - sx * sy) / denom;
  double intercept = (sy - slope * sx) / (double)n;

  // Residual SE and 95% CI on slope
  double Sxx = sxx - sx * sx / (double)n;
  double ssRes = 0;
  for (int i = 0; i < n; i++) {
    double x = ((double)ts[i] - t0) / 86400.0;
    double r = (double)kh[i] - (slope * x + intercept);
    ssRes += r * r;
  }
  double se = (n > 2) ? sqrt(ssRes / (double)(n - 2)) : 0;

  cachedKHSlope = (float)slope;
  cachedKHIntercept = (float)intercept;
  cachedSlopeT0 = ts[0];
  cachedSlopeNPts = n;
  cachedSlopeCI = (Sxx > 0 && se > 0) ? (float)(1.96 * se / sqrt(Sxx)) : NAN;
  Serial.printf("computeKHSlope: %.4f dKH/day (%d pts, t0=%u, intercept=%.3f)\n",
                cachedKHSlope, n, cachedSlopeT0, cachedKHIntercept);
  return cachedKHSlope;
}

// Get fractional local hour (0.0–23.99) from a Unix timestamp
static float predLocalHourFrac(uint32_t ts) {
  time_t t = (time_t)ts;
  struct tm tm;
  localtime_r(&t, &tm);
  return tm.tm_hour + tm.tm_min / 60.0f;
}

// Solve 4×4 system via Gaussian elimination with partial pivoting (same as main.cpp copy)
static bool predSolve4x4(float aug[4][5]) {
  for (int col = 0; col < 4; col++) {
    int best = col;
    float bestVal = fabsf(aug[col][col]);
    for (int row = col + 1; row < 4; row++) {
      if (fabsf(aug[row][col]) > bestVal) { bestVal = fabsf(aug[row][col]); best = row; }
    }
    if (best != col) {
      for (int k = 0; k < 5; k++) { float tmp = aug[col][k]; aug[col][k] = aug[best][k]; aug[best][k] = tmp; }
    }
    if (fabsf(aug[col][col]) < 1e-9f) return false;
    for (int row = col + 1; row < 4; row++) {
      float f = aug[row][col] / aug[col][col];
      for (int k = col; k < 5; k++) aug[row][k] -= f * aug[col][k];
    }
  }
  for (int row = 3; row >= 0; row--) {
    for (int k = row + 1; k < 4; k++) aug[row][4] -= aug[row][k] * aug[k][4];
    aug[row][4] /= aug[row][row];
  }
  return true;
}

// Evaluate 4-param model at a given timestamp
static float evalPredModel(float a, float b, float c, float d, uint32_t t0, uint32_t ts) {
  float x = (float)(ts - t0) / 3600.0f;
  float angle = 2.0f * M_PI * predLocalHourFrac(ts) / 24.0f;
  return a + b * x + c * sinf(angle) + d * cosf(angle);
}

// Evaluate 2-param model at a given timestamp
static float evalLinearModel(float slope, float intercept, uint32_t t0, uint32_t ts) {
  float x = (float)(ts - t0) / 3600.0f;
  return intercept + slope * x;
}

void computePredictionCurve() {
  predCurveCount = 0;
  predPointCount = 0;

  const char* filename = "/history/kh.csv";
  if (!LittleFS.exists(filename)) return;

  uint32_t now = (uint32_t)time(nullptr);
  if (now < MIN_VALID_EPOCH) return;
  int slopeHours = configStore.getSlopeWindowHours();
  uint32_t cutoff = now - ((uint32_t)slopeHours * 3600);

  // Read history within slope window
  static const int MAX_PTS = 200;
  uint32_t ts[MAX_PTS];
  float kh[MAX_PTS];
  int n = 0;

  File f = LittleFS.open(filename, "r");
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    yield();
    if (line.length() == 0) continue;
    int comma = line.indexOf(',');
    if (comma < 0) continue;
    uint32_t t = line.substring(0, comma).toInt();
    float v = line.substring(comma + 1).toFloat();
    if (t >= cutoff && t <= now && isfinite(v) && v > 0 && v <= 12) {
      if(n==MAX_PTS){memmove(ts,ts+1,(MAX_PTS-1)*sizeof(*ts));memmove(kh,kh+1,(MAX_PTS-1)*sizeof(*kh));--n;}
      ts[n] = t; kh[n] = v; n++;
    }
  }
  f.close();

  if (n < 3) return;

  uint32_t t0 = ts[0];
  uint32_t lastTs = ts[n - 1];
  bool useDiurnal = false;
  float a = 0, b = 0, c = 0, d = 0;

  // Try 4-parameter fit if enough data
  if (n >= KH_DIURNAL_MIN_POINTS) {
    float XtX[4][4] = {};
    float Xty[4] = {};
    for (int i = 0; i < n; i++) {
      float x1 = (float)(ts[i] - t0) / 3600.0f;
      float angle = 2.0f * M_PI * predLocalHourFrac(ts[i]) / 24.0f;
      float row[4] = { 1.0f, x1, sinf(angle), cosf(angle) };
      for (int j = 0; j < 4; j++) {
        for (int k = j; k < 4; k++) XtX[j][k] += row[j] * row[k];
        Xty[j] += row[j] * kh[i];
      }
    }
    for (int j = 0; j < 4; j++)
      for (int k = 0; k < j; k++) XtX[j][k] = XtX[k][j];

    float aug[4][5];
    for (int j = 0; j < 4; j++) {
      for (int k = 0; k < 4; k++) aug[j][k] = XtX[j][k];
      aug[j][4] = Xty[j];
    }

    if (predSolve4x4(aug)) {
      a = aug[0][4]; b = aug[1][4]; c = aug[2][4]; d = aug[3][4];
      if (fabsf(b) <= 1.0f) {
        useDiurnal = true;
      }
    }
  }

  // Fall back to 2-param linear if diurnal fit failed
  float linSlope = 0, linIntercept = 0;
  if (!useDiurnal) {
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < n; i++) {
      double x = ((double)ts[i] - (double)t0) / 3600.0;
      double y = (double)kh[i];
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    double dn = (double)n * sxx - sx * sx;
    if (fabs(dn) < 1e-12) return;
    linSlope = (float)(((double)n * sxy - sx * sy) / dn);
    linIntercept = (float)((sy - (double)linSlope * sx) / (double)n);
    if (fabsf(linSlope) > 1.0f) return;
  }

  // Generate curve points: hourly from last measurement to +24h
  for (int h = 0; h <= 24 && predCurveCount < PRED_CURVE_MAX; h++) {
    uint32_t pt = lastTs + (uint32_t)h * 3600;
    predCurveTs[predCurveCount] = pt;
    predCurveKH[predCurveCount] = useDiurnal
        ? evalPredModel(a, b, c, d, t0, pt)
        : evalLinearModel(linSlope, linIntercept, t0, pt);
    predCurveCount++;
  }

  // Generate predicted measurement points at next 4 scheduled times
  uint32_t schedTs[4];
  uint8_t schedCount = scheduler.getNextScheduledTimestamps(schedTs, 4);
  for (uint8_t i = 0; i < schedCount && predPointCount < PRED_POINTS_MAX; i++) {
    predPointTs[predPointCount] = schedTs[i];
    predPointKH[predPointCount] = useDiurnal
        ? evalPredModel(a, b, c, d, t0, schedTs[i])
        : evalLinearModel(linSlope, linIntercept, t0, schedTs[i]);
    predPointCount++;
  }

  Serial.printf("predictionCurve: %d curve pts, %d sched pts, diurnal=%d\n",
                predCurveCount, predPointCount, useDiurnal);
}

// NAN-safe float formatter for JSON diagnostics output
static int diagFloat(char* buf, size_t len, float val, int dec) {
  if (!isfinite(val)) return snprintf(buf, len, "null");
  return snprintf(buf, len, "%.*f", dec, (double)val);
}

void setupWebServer() {
  const bool filesystemReady=LittleFS.begin(false);
  setFilesystemAvailable(filesystemReady);
  if (!filesystemReady) Serial.println("LittleFS mount failed; automatic formatting disabled to preserve history");

  // Serve static files from LittleFS
  server.serveStatic("/", LittleFS, "/www/").setDefaultFile("index.html").setCacheControl("no-cache");

  // Serve history files for backup before filesystem upload
  server.serveStatic("/history/", LittleFS, "/history/");
  initFaultStore(filesystemReady);
  server.serveStatic("/diagnostics/",LittleFS,"/diagnostics/");
  server.on("/api/recovery",HTTP_GET,[](AsyncWebServerRequest* request){
    JsonDocument doc;addRecoveryJson(doc.to<JsonObject>());
    auto t=copyTemperatureStatus();auto temp=doc["temperature"].to<JsonObject>();
    temp["available"]=t.valid;temp["value"]=t.value;temp["state"]=temperatureStateName(t.state);
    temp["source"]=t.valid?"sensor":"configured fallback";temp["last_good_age_ms"]=t.sequence?(int64_t)t.ageMs:-1;
    temp["failures"]=t.failures;temp["recoveries"]=t.recoveries;temp["sequence"]=t.sequence;
    AsyncResponseStream* response=request->beginResponseStream("application/json");serializeJson(doc,*response);request->send(response);
  });
  server.on("/api/recovery-files",HTTP_GET,[](AsyncWebServerRequest* request){
    if(!isFaultStoreReady()){request->send(503,"application/json","{\"error\":\"Filesystem unavailable\"}");return;}
    // Authoritative manifest distinguishes absent optional files from an HTTP error.
    JsonDocument doc;doc["schema"]=1;auto files=doc["files"].to<JsonArray>();
    uint8_t mask=faultFileMask();if(mask&1)files.add("faults-a.bin");if(mask&2)files.add("faults-b.bin");if(mask&4)files.add("attempt_sources.csv");
    AsyncResponseStream* response=request->beginResponseStream("application/json");serializeJson(doc,*response);request->send(response);
  });

  server.on("/api/backup/begin",HTTP_POST,[](AsyncWebServerRequest* request){
    if(!uploadAuthenticated(request)){request->requestAuthentication();return;}
    if(!isFilesystemAvailable() || !isFaultStoreReady()){request->send(503);return;}
    if(!tryBeginConfigMutation()){request->send(409);return;}
    if(!tryLockFaultFiles()){endConfigMutation();request->send(409);return;}
    uint32_t token=esp_random();if(!token)token=1;
    if(!backupLease.begin(token,[]{return millis();})){releaseBackupLocks();request->send(409);return;}
    JsonDocument doc;doc["schema"]=2;doc["token"]=token;doc["leaseSeconds"]=600;
    if(!fillBackupManifest(doc)){backupLease.end(token,releaseBackupLocks);request->send(503,"application/json","{\"error\":\"Retained files unavailable; backup cancelled\"}");return;}
    AsyncResponseStream* response=request->beginResponseStream("application/json");serializeJson(doc,*response);request->send(response);
  });
  server.on("/api/backup/renew",HTTP_POST,[](AsyncWebServerRequest* request){
    if(!uploadAuthenticated(request)){request->requestAuthentication();return;}
    serviceBackupLease();
    const uint32_t token=request->hasHeader("X-Backup-Token")?strtoul(request->header("X-Backup-Token").c_str(),nullptr,10):0;
    if(!backupLease.renew(token,[]{return millis();})){request->send(409);return;}
    request->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/backup/end",HTTP_POST,[](AsyncWebServerRequest* request){
    if(!uploadAuthenticated(request)){request->requestAuthentication();return;}
    const uint32_t token=request->hasHeader("X-Backup-Token")?strtoul(request->header("X-Backup-Token").c_str(),nullptr,10):0;
    if(!backupLease.end(token,releaseBackupLocks)){request->send(409);return;}
    request->send(200);
  });

  // WebSocket handler
  ws.handleHandshake([](AsyncWebServerRequest* request) {
    // Browsers always send Origin. Non-browser LAN clients may omit it.
    if(!request->hasHeader("Origin"))return true;
    const String origin=request->header("Origin");
    const String host=request->host();
    return origin==String("http://")+host || origin==String("https://")+host;
  });
  ws.onEvent(onWebSocketEvent);
  server.addHandler(&ws);

  // CSV export: merge kh, ph, gran history into one download
  server.on("/api/export.csv", HTTP_GET, [](AsyncWebServerRequest* request) {
    // Collect entries keyed by timestamp
    struct Row { float kh; float ph; float r2; float eqML; float epPH; int method; float confidence; float khGran; float khEndpoint; float probeNoiseMv; int phReversals; float khCI; bool hasGran; };
    // Keep export memory bounded and leave space for the network stack.
    // 512 rows covers hourly measurements over the ten-day retention window.
    static constexpr int MAX_EXPORT_ROWS = 512;
    struct ExportData {
      uint32_t timestamps[MAX_EXPORT_ROWS];
      Row rows[MAX_EXPORT_ROWS];
      int nRows;
      int nextRow;
      bool headerSent;
      char pending[1024];
      size_t pendingSize;
      size_t pendingOffset;
    };
    if (ESP.getFreeHeap() < sizeof(ExportData) + HEAP_CRITICAL_THRESHOLD) {
      request->send(503, "text/plain", "Not enough memory to export history; retry when idle.");
      return;
    }
    auto* rawExport = static_cast<ExportData*>(calloc(1, sizeof(ExportData)));
    if (!rawExport) { request->send(503, "text/plain", "Not enough memory to export history."); return; }
    std::shared_ptr<ExportData> data(rawExport, free);
    auto& timestamps = data->timestamps;
    auto& rows = data->rows;
    int& nRows = data->nRows;

    auto findOrAdd = [&](uint32_t ts) -> int {
      for (int i = 0; i < nRows; i++) { if (timestamps[i] == ts) return i; }
      if (nRows == MAX_EXPORT_ROWS) return -1;
      timestamps[nRows] = ts;
      rows[nRows] = {NAN, NAN, NAN, NAN, NAN, -1, NAN, NAN, NAN, NAN, -1, NAN, false};
      return nRows++;
    };

    char csvLine[256];

    // Read kh.csv
    if (LittleFS.exists("/history/kh.csv")) {
      File f = LittleFS.open("/history/kh.csv", "r");
      while (f && f.available()) {
        if (readCSVLine(f, csvLine, sizeof(csvLine)) == 0) continue;
        uint32_t ts; float val;
        if (sscanf(csvLine, "%u,%f", &ts, &val) != 2) continue;
        int idx = findOrAdd(ts);
        if (idx < 0) {
          f.close();
          request->send(503, "text/plain", "History exceeds export capacity; download the raw history files instead.");
          return;
        }
        if (idx >= 0) rows[idx].kh = val;
      }
      if (f) f.close();
    }

    // Read ph.csv
    if (LittleFS.exists("/history/ph.csv")) {
      File f = LittleFS.open("/history/ph.csv", "r");
      while (f && f.available()) {
        if (readCSVLine(f, csvLine, sizeof(csvLine)) == 0) continue;
        uint32_t ts; float val;
        if (sscanf(csvLine, "%u,%f", &ts, &val) != 2) continue;
        int idx = findOrAdd(ts);
        if (idx < 0) {
          f.close();
          request->send(503, "text/plain", "History exceeds export capacity; download the raw history files instead.");
          return;
        }
        if (idx >= 0) rows[idx].ph = val;
      }
      if (f) f.close();
    }

    // Read gran.csv
    if (LittleFS.exists("/history/gran.csv")) {
      File f = LittleFS.open("/history/gran.csv", "r");
      while (f && f.available()) {
        if (readCSVLine(f, csvLine, sizeof(csvLine)) == 0) continue;
        uint32_t ts;
        float r2, eqML, epPH, conf = 0, khG = 0, khE = 0, noiseMv = 0, ci = 0;
        float dropUL = 0, titRPM = 0;
        int mth = 0, reversals = 0;
        int parsed = sscanf(csvLine, "%u,%f,%f,%f,%d,%f,%f,%f,%f,%d,%f,%f,%f",
                            &ts, &r2, &eqML, &epPH, &mth, &conf, &khG, &khE,
                            &noiseMv, &reversals, &dropUL, &titRPM, &ci);
        if (parsed < 4) continue;
        int idx = findOrAdd(ts);
        if (idx < 0) {
          f.close();
          request->send(503, "text/plain", "History exceeds export capacity; download the raw history files instead.");
          return;
        }
        if (idx >= 0) {
          rows[idx].r2 = r2;
          rows[idx].eqML = eqML;
          rows[idx].epPH = epPH;
          if (parsed >= 5) rows[idx].method = mth;
          if (parsed >= 6) rows[idx].confidence = conf;
          if (parsed >= 7 && khG > 0) rows[idx].khGran = khG;
          if (parsed >= 8 && khE > 0) rows[idx].khEndpoint = khE;
          if (parsed >= 9) rows[idx].probeNoiseMv = noiseMv;
          if (parsed >= 10) rows[idx].phReversals = reversals;
          if (parsed >= 13 && ci > 0) rows[idx].khCI = ci;
          rows[idx].hasGran = true;
        }
      }
      if (f) f.close();
    }

    // Sort by timestamp
    for (int i = 1; i < nRows; i++) {
      for (int j = i; j > 0 && timestamps[j] < timestamps[j - 1]; j--) {
        uint32_t tt = timestamps[j]; timestamps[j] = timestamps[j - 1]; timestamps[j - 1] = tt;
        Row tr = rows[j]; rows[j] = rows[j - 1]; rows[j - 1] = tr;
      }
    }

    // Format one row at a time; do not allocate a second full CSV copy.
    AsyncWebServerResponse* resp = request->beginChunkedResponse("text/csv",
      [data](uint8_t* buffer, size_t maxLen, size_t) -> size_t {
        size_t written = 0;
        while (written < maxLen) {
          if (data->pendingOffset == data->pendingSize) {
            data->pendingOffset = 0;
            data->pendingSize = 0;
            if (!data->headerSent) {
              data->headerSent = true;
              // kh_fit_ci describes regression-fit uncertainty only.
              data->pendingSize = snprintf(data->pending, sizeof(data->pending),
                "timestamp,datetime,kh,ph,r2,eq_ml,endpoint_ph,method,confidence,kh_gran,kh_endpoint,probe_noise_mv,ph_reversals,kh_fit_ci\n");
            } else {
              if (data->nextRow >= data->nRows) break;
              int i = data->nextRow++;
              const Row& row = data->rows[i];
              time_t t = static_cast<time_t>(data->timestamps[i]);
              struct tm tm;
              localtime_r(&t, &tm);
              char dt[20];
              strftime(dt, sizeof(dt), "%Y-%m-%d %H:%M", &tm);
              size_t pos = snprintf(data->pending, sizeof(data->pending), "%u,%s", data->timestamps[i], dt);
              auto appendNumber = [&](float value, int decimals) {
                pos += isfinite(value)
                  ? snprintf(data->pending + pos, sizeof(data->pending) - pos, ",%.*f", decimals, value)
                  : snprintf(data->pending + pos, sizeof(data->pending) - pos, ",");
              };
              appendNumber(row.kh, 2); appendNumber(row.ph, 2);
              if (row.hasGran) {
                appendNumber(row.r2, 5); appendNumber(row.eqML, 3); appendNumber(row.epPH, 2);
                pos += snprintf(data->pending + pos, sizeof(data->pending) - pos, ",%d", row.method);
                appendNumber(row.confidence, 2); appendNumber(row.khGran, 2); appendNumber(row.khEndpoint, 2);
                appendNumber(row.probeNoiseMv, 2);
                if (row.phReversals >= 0) pos += snprintf(data->pending + pos, sizeof(data->pending) - pos, ",%d", row.phReversals);
                else pos += snprintf(data->pending + pos, sizeof(data->pending) - pos, ",");
                appendNumber(row.khCI, 3);
              } else pos += snprintf(data->pending + pos, sizeof(data->pending) - pos, ",,,,,,,,,,");
              pos += snprintf(data->pending + pos, sizeof(data->pending) - pos, "\n");
              data->pendingSize = pos;
            }
          }
          size_t available = data->pendingSize - data->pendingOffset;
          size_t take = available < maxLen - written ? available : maxLen - written;
          memcpy(buffer + written, data->pending + data->pendingOffset, take);
          data->pendingOffset += take;
          written += take;
        }
        return written;
      });
    char cdHeader[80];
    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);
    snprintf(cdHeader, sizeof(cdHeader),
      "attachment; filename=\"kh_history_%04d%02d%02d_%02d%02d.csv\"",
      tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min);
    resp->addHeader("Content-Disposition", cdHeader);
    request->send(resp);
  });

  // Raw history file download (used by backup script before uploadfs)
  // Captures filename at registration time to prevent path traversal via URL parsing
  const char* historyFiles[] = {"kh", "ph", "gran", "precision"};
  for (int i = 0; i < 4; i++) {
    const char* name = historyFiles[i];
    server.on(
      (String("/api/history/") + name).c_str(), HTTP_GET,
      [name](AsyncWebServerRequest* request) {
        char filePath[32];
        snprintf(filePath, sizeof(filePath), "/history/%s.csv", name);
        if (LittleFS.exists(filePath)) {
          request->send(LittleFS, filePath, "text/csv");
        } else {
          request->send(204);  // No content
        }
      }
    );
  }

  // Passive acquisition observations only: this endpoint never starts hardware.
  server.on("/api/adc", HTTP_GET, [](AsyncWebServerRequest* request) {
    const ADCDiagnostics adc = getADCDiagnostics();
    JsonDocument doc;
    doc["attempts"] = adc.attempts; doc["completed"] = adc.completed;
    doc["failures"] = adc.failures; doc["low_nibble_nonzero"] = adc.lowNibbleNonzero;
    doc["config_mismatches"] = adc.configMismatches;
    doc["last_duration_us"] = adc.lastDurationUs;
    doc["min_duration_us"] = adc.minDurationUs; doc["max_duration_us"] = adc.maxDurationUs;
    doc["mean_duration_us"] = adc.completed ? (double)adc.totalDurationUs / adc.completed : 0;
    doc["requested_config"] = adc.requestedConfig; doc["readback_config"] = adc.readbackConfig;
    doc["last_raw"] = adc.lastRaw; doc["raw_bit_or"] = adc.rawBitOr;
    JsonArray recent = doc["recent"].to<JsonArray>();
    for (uint8_t i = 0; i < adc.recentCount; ++i) {
      uint8_t index = (adc.nextIndex + 32 - adc.recentCount + i) % 32;
      JsonArray sample = recent.add<JsonArray>();
      sample.add(adc.recentRaw[index]); sample.add(adc.recentDurationUs[index]);
    }
    AsyncResponseStream* response = request->beginResponseStream("application/json");
    serializeJson(doc, *response); request->send(response);
  });

  // Diagnostics JSON download — chunked to avoid large heap allocation
  server.on("/api/diagnostics", HTTP_GET, [](AsyncWebServerRequest* request) {
    struct Cursor { int section = 0; uint16_t point = 0; KHResult result; bool available; String event; size_t eventOffset = 0; };
    auto cursor = std::make_shared<Cursor>();
    cursor->result = lastKHResult; cursor->available = hasLastKHResult;

    AsyncWebServerResponse* response = request->beginChunkedResponse(
      "application/json",
      [cursor](uint8_t* buffer, size_t maxLen, size_t /* index */) -> size_t {
        int& ds = cursor->section;
        uint16_t& dp = cursor->point;
        char* b = (char*)buffer;
        int n = 0;
        if (maxLen < 64) return 0;

        switch (ds) {
          case 0: { // Header + config
            char v4[16], v7[16], v10[16];
            diagFloat(v4,16,voltage_4PH,2); diagFloat(v7,16,voltage_7PH,2); diagFloat(v10,16,voltage_10PH,2);
            n = snprintf(b, maxLen,
              "{\"device\":\"%s\",\"firmware\":\"%s\",\"fw_build\":\"%s\","
              "\"timestamp\":%u,\"uptime\":%lu,\"freeHeap\":%u,\"heapMin\":%u,"
              "\"config\":{"
              "\"titration_vol\":%.2f,\"sample_vol\":%.1f,"  // sample_vol derived from cal
              "\"correction_factor\":%.3f,\"hcl_molarity\":%.4f,"
              "\"hcl_volume\":%.1f,\"cal_units\":%d,"
              "\"fast_ph\":%.1f,\"endpoint_method\":%d,"
              "\"min_start_ph\":%.1f,\"stab_timeout\":%d,\"mix_delay\":%d,"
              "\"drop_ul\":%.1f,\"gran_burst_rpm\":%.1f,\"gran_burst_accel\":%u,\"fast_phase_rpm\":%.1f,\"fill_brst_n\":%d,\"fill_pls_n\":%d,"
              "\"max_acid_ml\":%.1f,\"fast_step_ul\":%d,"
              "\"cal_v4\":%s,\"cal_v7\":%s,\"cal_v10\":%s,"
              "\"schedule_mode\":%d,\"interval_hours\":%d,\"anchor_time\":%d,"
              "\"gran_readings\":%d,\"kh_ema_alpha\":%.2f"
              "},",
              deviceName, FW_VERSION, FW_BUILD,
              (uint32_t)time(nullptr), millis() / 1000, ESP.getFreeHeap(), heapMin,
              configStore.getTitrationVolume(),
              configStore.getSampleCalRevsPerML() > 0 ? (float)configStore.getSampleCalRevolutions() / configStore.getSampleCalRevsPerML() : 0.0f,
              configStore.getCorrectionFactor(), configStore.getHClMolarity(),
              configStore.getHClVolume(), configStore.getCalUnits(),
              configStore.getFastTitrationPH(), (int)configStore.getEndpointMethod(),
              configStore.getMinStartPH(), configStore.getStabilizationTimeout(), configStore.getMixDelay(),
              configStore.getDropVolumeUL(), configStore.getGranBurstRPM(), configStore.getGranBurstAccel(), configStore.getFastPhaseRPM(), configStore.getFillBurstCount(), configStore.getFillPulseCount(),
              configStore.getMaxAcidML(), configStore.getFastStepUL(),
              v4, v7, v10,
              (int)configStore.getScheduleMode(),
              (int)configStore.getIntervalHours(),
              (int)configStore.getAnchorTime(),
              configStore.getGranReadings(), configStore.getKHEMAAlpha());
            ds = 1;
            break;
          }
          case 1: { // Constants
            char water[16], actualTemp[16];
            diagFloat(water, sizeof(water), getCachedWaterTemperatureC(), 1);
            diagFloat(actualTemp, sizeof(actualTemp), getCurrentMeasurementTemperatureC(), 1);
            n = snprintf(b, maxLen,
              "\"constants\":{"
              "\"gran_region_ph\":%.1f,\"gran_stop_ph\":%.1f,"
              "\"endpoint_ph\":%.1f,\"fixed_stop_ph\":%.1f,"
              "\"min_gran_points\":%d,\"gran_min_r2\":%.3f,"
              "\"steps_per_rev\":%d,\"motor_steps_per_unit\":%d,"
              "\"nernst_factor\":%.5f,"
              "\"meas_temp_c\":%s,\"cal_temp_c\":%.1f,\"ph_amp_gain\":%.1f,"
              "\"water_temp\":%s,\"temp_sensor\":%s,"
              "\"tmc_detected\":%s},",
              GRAN_REGION_PH, GRAN_STOP_PH,
              ENDPOINT_PH, FIXED_ENDPOINT_STOP_PH,
              MIN_GRAN_POINTS, configStore.getGranMinR2(),
              STEPS_PER_REVOLUTION, MOTOR_STEPS_PER_UNIT,
              NERNST_FACTOR,
              actualTemp, configStore.getCalTempC(), PH_AMP_GAIN,
              water,
              hasTemperatureSensor() ? "true" : "false",
              isTMCDetected() ? "true" : "false");
            ds = 2;
            break;
          }
          case 2: { // Measurement result
            if (!cursor->available) {
              n = snprintf(b, maxLen, "\"measurement\":{\"available\":false},");
            } else {
              const KHResult& r = cursor->result;
              char sv[16],sg[16],se[16],sp[16],sh[16],sr[16],ep[16],co[16],cv[16],sl[16];
              diagFloat(sv, 16, r.khValue, 2);
              diagFloat(sg, 16, r.khGran, 2);
              diagFloat(se, 16, r.khEndpoint, 2);
              diagFloat(sp, 16, r.startPH, 2);
              diagFloat(sh, 16, r.hclUsed, 3);
              diagFloat(sr, 16, r.granR2, 5);
              diagFloat(ep, 16, r.endpointPH, 2);
              diagFloat(co, 16, r.confidence, 2);
              diagFloat(cv, 16, r.crossValDiff, 2);
              diagFloat(sl, 16, r.granSlopeRatio, 3);
              char mt[16]; diagFloat(mt, sizeof(mt), r.measurementTemp, 1);
              n = snprintf(b, maxLen,
                "\"measurement\":{\"available\":true,\"run_id\":%u,\"raw_run\":%s,\"suspect\":%s,\"hardware_fault\":%s,\"measurement_temp_c\":%s,"
                "\"timestamp\":%u,"
                "\"kh_value\":%s,\"kh_gran\":%s,\"kh_endpoint\":%s,"
                "\"start_ph\":%s,\"hcl_used_ml\":%s,"
                "\"gran_r2\":%s,\"endpoint_ph\":%s,"
                "\"used_gran\":%s,\"confidence\":%s,"
                "\"data_points\":%d,\"stab_timeouts\":%d,"
                "\"elapsed_sec\":%lu,\"cross_val_diff\":%s,"
                "\"gran_slope_ratio\":%s,"
                "\"rssi_min\":%d,\"rssi_max\":%d},",
                r.runId, r.rawRun ? "true" : "false", r.suspect ? "true" : "false", r.hardwareFault ? "true" : "false", mt,
                lastMeasTimestamp,
                sv, sg, se, sp, sh, sr, ep,
                r.usedGran ? "true" : "false",
                co, r.dataPointCount, r.stabTimeouts,
                r.elapsedSec, cv, sl,
                (int)r.rssiMin, (int)r.rssiMax);
            }
            ds = 3;
            break;
          }
          case 3: { // Noise metrics
            if (cursor->available) {
              const KHResult& r = cursor->result;
              float reversalPct = (r.granStepCount > 1)
                ? (r.phReversals * 100.0f / (r.granStepCount - 1)) : 0;
              char pn[16], sn[16], mn[16];
              diagFloat(pn, 16, r.probeNoiseMv, 2);
              diagFloat(sn, 16, r.stepNoisePh, 4);
              diagFloat(mn, 16, r.maxNoiseMv, 2);
              n = snprintf(b, maxLen,
                "\"noise\":{\"probe_noise_mv\":%s,\"max_noise_mv\":%s,"
                "\"high_noise_count\":%d,"
                "\"step_noise_ph\":%s,"
                "\"ph_reversals\":%d,\"gran_steps\":%d,"
                "\"reversal_rate_pct\":%.1f,"
                "\"step_noise_note\":\"Mean absolute dose-step pH change includes intended acid response; not isolated pump noise\"},",
                pn, mn, r.highNoiseCount, sn, r.phReversals, r.granStepCount,
                reversalPct);
            } else {
              // Must emit ≥1 byte: returning 0 from a chunked-response callback
              // means "response complete" and truncates the JSON mid-document
              // (happens when diagnostics is queried between boot and the
              // first completed measurement).
              n = snprintf(b, maxLen, "\"noise\":{\"available\":false},");
            }
            ds = 4;
            break;
          }
          case 4: { // Probe health
            char reason[96];
            const char* health = getProbeHealthDetail(reason, sizeof(reason));
            char ae[16], al[16], ay[16], as[16], ls[16];
            diagFloat(ae, 16, getAcidEfficiency(), 1);
            diagFloat(al, 16, getAlkalineEfficiency(), 1);
            diagFloat(ay, 16, getProbeAsymmetry(), 1);
            diagFloat(as, 16, getAcidSlope(), 3);
            diagFloat(ls, 16, getAlkalineSlope(), 3);
            n = snprintf(b, maxLen,
              "\"probe\":{\"health\":\"%s\",\"reason\":\"%s\","
              "\"acid_eff\":%s,\"alk_eff\":%s,\"asymmetry\":%s,"
              "\"acid_slope\":%s,\"alk_slope\":%s,"
              "\"nernst_ideal\":%.3f,"
              "\"response_ms\":%lu,\"cal_ts\":%u},",
              health, reason,
              ae, al, ay, as, ls,
              NERNST_FACTOR * (273.15f + configStore.getCalTempC()),
              getLastStabilizationMs(),
              configStore.getCalTimestamp());
            ds = 5;
            break;
          }
          case 5: { // Gran scatter (header + all points)
            int p = snprintf(b, maxLen,
              "\"gran_scatter\":{\"r2\":%.4f,\"eq_ml\":%.3f,"
              "\"used\":%s,\"win_low\":%.2f,\"win_high\":%.2f,"
              "\"count\":%d,\"points\":[",
              granBufR2, granBufEqML,
              granBufUsed ? "true" : "false",
              lastKHResult.granWinLow, lastKHResult.granWinHigh,
              (int)granBufCount);
            for (uint8_t i = 0; i < granBufCount && p < (int)maxLen - 30; i++) {
              if (i > 0) p += snprintf(b + p, maxLen - p, ",");
              p += snprintf(b + p, maxLen - p, "[%.3f,%.6f]",
                           granBuffer[i].ml, granBuffer[i].f);
            }
            p += snprintf(b + p, maxLen - p, "]},");
            n = p;
            ds = 6;
            break;
          }
          case 6: { // Analysis data points header
            n = snprintf(b, maxLen,
              "\"analysis_points\":{\"count\":%d,"
              "\"fields\":[\"units\",\"pH\",\"mV\",\"stabMs\",\"phase\",\"flags\"],"
              "\"points\":[", analysisCount);
            dp = 0;
            ds = (analysisCount > 0) ? 7 : 8;
            break;
          }
          case 7: { // Analysis points (batched)
            int p = 0;
            while (dp < (uint16_t)analysisCount && p < (int)maxLen - 50) {
              if (dp > 0) p += snprintf(b + p, maxLen - p, ",");
              p += snprintf(b + p, maxLen - p, "[%.0f,%.3f,%d,%u,%u,%u]",
                           analysisBuf[dp].units, analysisBuf[dp].pH,
                           (int)analysisBuf[dp].mV, analysisBuf[dp].stabMs,
                           analysisBuf[dp].phase, analysisBuf[dp].flags);
              dp++;
            }
            n = p;
            if (dp >= (uint16_t)analysisCount) ds = 8;
            break;
          }
          case 8: { // Close analysis + titration curve header
            n = snprintf(b, maxLen,
              "]},\"titration_curve\":{\"count\":%d,\"points\":[", mesCount);
            dp = 0;
            ds = (mesCount > 0) ? 9 : 10;
            break;
          }
          case 9: { // Titration points (batched)
            int p = 0;
            while (dp < mesCount && p < (int)maxLen - 40) {
              if (dp > 0) p += snprintf(b + p, maxLen - p, ",");
              p += snprintf(b + p, maxLen - p, "[%.3f,%.2f,%.1f]",
                           mesBuffer[dp].ml, mesBuffer[dp].ph, mesBuffer[dp].mV);
              dp++;
            }
            n = p;
            if (dp >= mesCount) ds = 10;
            break;
          }
          case 10: { // Close titration + event log header
            n = snprintf(b, maxLen, "]},\"event_log\":[");
            dp = 0;
            ds = (logCount > 0) ? 11 : 12;
            break;
          }
          case 11: { // Stream complete event JSON, including across small chunks.
            size_t p = 0;
            uint8_t st = (logCount < LOG_BUF_MAX) ? 0 : logHead;
            while (dp < logCount && p < maxLen) {
              if (cursor->event.length() == 0) {
                uint8_t idx = (st + dp) % LOG_BUF_MAX;
                JsonDocument entry;
                entry["type"] = logBuffer[idx].type == 'e' ? "error" : "msg";
                entry["text"] = logBuffer[idx].text;
                entry["ts"] = logBuffer[idx].ts;
                entry["measurement"] = logBuffer[idx].measurement;
                serializeJson(entry, cursor->event);
                if (dp > 0) cursor->event = String(",") + cursor->event;
                cursor->eventOffset = 0;
              }
              size_t take = std::min(maxLen - p, cursor->event.length() - cursor->eventOffset);
              memcpy(b + p, cursor->event.c_str() + cursor->eventOffset, take);
              p += take;
              cursor->eventOffset += take;
              if (cursor->eventOffset == cursor->event.length()) {
                cursor->event = "";
                dp++;
              }
            }
            if (dp >= logCount) ds = 12;
            return p; // Raw bytes may fill maxLen; no terminator is required.
          }
          case 12: { // Append a coherent recovery snapshot, streamed across bounded chunks.
            if(cursor->event.length()==0){
              JsonDocument recovery;addRecoveryJson(recovery.to<JsonObject>());
              auto t=copyTemperatureStatus();auto temp=recovery["temperature"].to<JsonObject>();
              temp["available"]=t.valid;temp["value"]=t.value;temp["state"]=temperatureStateName(t.state);
              temp["age_ms"]=t.sequence?(int64_t)t.ageMs:-1;temp["failures"]=t.failures;temp["recoveries"]=t.recoveries;
              recovery["measurement_temperature_source"]=!cursor->available||!isfinite(cursor->result.measurementTemp)?"unavailable":cursor->result.temperatureFromSensor?"sensor":"configured fallback";
              // ArduinoJson replaces an Arduino String destination; add framing after serialization.
              serializeJson(recovery,cursor->event);
              cursor->event=String("],\"recovery\":")+cursor->event+"}";cursor->eventOffset=0;
            }
            size_t take=std::min(maxLen,cursor->event.length()-cursor->eventOffset);
            memcpy(b,cursor->event.c_str()+cursor->eventOffset,take);cursor->eventOffset+=take;
            if(cursor->eventOffset==cursor->event.length()){cursor->event="";ds=13;}
            return take;
          }
          default:
            return (size_t)0;
        }

        if (n >= (int)maxLen) n = (int)maxLen - 1;
        return (size_t)n;
      });

    char cdHeader[80];
    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);
    snprintf(cdHeader, sizeof(cdHeader),
      "attachment; filename=\"kh_diagnostics_%04d%02d%02d_%02d%02d.json\"",
      tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min);
    response->addHeader("Content-Disposition", cdHeader);
    request->send(response);
  });

  // Fallback API for state
  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest* request) {
    JsonDocument doc;
    doc["ph"] = pH;
    doc["hclVol"] = configStore.getHClVolume();
    doc["rssi"] = wifiManager.getRSSI();
    doc["uptime"] = millis() / 1000;
    char buf[256];
    serializeJson(doc, buf, sizeof(buf));
    request->send(200, "application/json", buf);
  });

  // Hardware diagnostics JSON download
  server.on("/api/hwdiag", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (!isHWDiagReportReady()) {
      request->send(404, "application/json", "{\"error\":\"No diagnostics report available. Run diagnostics first.\"}");
      return;
    }

    auto cursor = std::make_shared<int>(0);

    AsyncWebServerResponse* response = request->beginChunkedResponse(
      "application/json",
      [cursor](uint8_t* buffer, size_t maxLen, size_t /* index */) -> size_t {
        int& hwds = *cursor;
        if (maxLen < 64) return 0;
        if (hwds >= getHWDiagSectionCount()) return 0;  // done

        size_t written = 0;
        serveHWDiagChunk(hwds, (char*)buffer, maxLen, &written);
        hwds++;
        return written;
      });
    char cdHeader[120];
    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);
    snprintf(cdHeader, sizeof(cdHeader),
      "attachment; filename=\"%s_hw_diagnostics_%04d%02d%02d_%02d%02d.json\"",
      deviceName, tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min);
    response->addHeader("Content-Disposition", cdHeader);
    request->send(response);
  });

  registerOTAUploadHandler();

  server.begin();
  Serial.println("Web server started on port 80");
}

// Each upload owns the shared operation gate until completion/disconnect.
// Request storage is POD: ESPAsyncWebServer frees _tempObject in its destructor.
struct UploadState {
  bool lease;
  bool success;
  bool assets;
  size_t received;
  char path[40];
};
static bool uploadAuthenticated(AsyncWebServerRequest* request) {
#ifdef KH_OTA_PASSWORD
  return strlen(KH_OTA_PASSWORD) > 0 && request->authenticate("admin", KH_OTA_PASSWORD);
#else
  return false;
#endif
}
static void finishUpload(AsyncWebServerRequest* request, bool success) {
  auto* state = static_cast<UploadState*>(request->_tempObject);
  if (!state || !state->lease) return;
  if (request->_tempFile) request->_tempFile.close();
  if (!success) {
    if (state->assets) LittleFS.remove(String(state->path) + ".upload");
    else if (Update.isRunning()) Update.abort();
  }
  state->success = success;
  if (success && !state->assets) return; // Hold exclusion through firmware reboot.
  state->lease = false;
  endConfigMutation();
}
static void uploadResponse(AsyncWebServerRequest* request) {
  if (!uploadAuthenticated(request)) { request->requestAuthentication(); return; }
  auto* state = static_cast<UploadState*>(request->_tempObject);
  bool success = state && state->success;
  request->send(success ? 200 : 400, "application/json", success ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"Upload rejected or incomplete\"}");
  if (success && !state->assets) { delay(1000); ESP.restart(); }
}
static void receiveUpload(AsyncWebServerRequest* request, size_t index, uint8_t* data, size_t len, bool final, bool assets) {
  if (!uploadAuthenticated(request)) { finishUpload(request, false); return; } // Auth before allocation, gate or any write.
  auto* state = static_cast<UploadState*>(request->_tempObject);
  if (index == 0) {
    if (state) { finishUpload(request, false); return; } // Reject multipart duplicates.
    String name;
    if (assets) {
      name = request->hasParam("name") ? request->getParam("name")->value() : "";
      if (name != "app.js" && name != "activity-log.js" && name != "index.html" && name != "style.css") return;
    } else {
      String kind = request->hasParam("type") ? request->getParam("type")->value() : "firmware";
      if (kind != "firmware") return; // Filesystem image uploads would destroy retained data.
    }
    if (!tryBeginConfigMutation()) { request->send(409, "application/json", "{\"ok\":false,\"error\":\"Device busy\"}"); return; }
    state = static_cast<UploadState*>(calloc(1, sizeof(UploadState)));
    if (!state) { endConfigMutation(); return; }
    state->lease = true; state->assets = assets;
    request->_tempObject = state;
    request->onDisconnect([request]() { finishUpload(request, false); });
    if (assets) {
      snprintf(state->path, sizeof(state->path), "/www/%s", name.c_str());
      request->_tempFile = LittleFS.open(String(state->path) + ".upload", "w");
      if (!request->_tempFile) { finishUpload(request, false); return; }
    } else if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) { finishUpload(request, false); return; }
  }
  if (!state || !state->lease || index != state->received) { finishUpload(request, false); return; }
  const size_t limit = assets ? 512UL * 1024 : ESP.getFreeSketchSpace();
  if (len > limit || state->received > limit - len) { finishUpload(request, false); return; }
  size_t written = assets ? request->_tempFile.write(data, len) : Update.write(data, len);
  if (written != len) { finishUpload(request, false); return; }
  state->received += len;
  if (final) {
    bool success = state->received > 0;
    if (assets) {
      request->_tempFile.flush(); request->_tempFile.close();
      success = success && LittleFS.rename(String(state->path) + ".upload", state->path);
      String compressed = String(state->path) + ".gz";
      if (success && LittleFS.exists(compressed)) success = LittleFS.remove(compressed);
    } else success = success && Update.end(true);
    finishUpload(request, success);
  }
}
void registerOTAUploadHandler() {
  server.on("/api/update", HTTP_POST, uploadResponse,
    [](AsyncWebServerRequest* request, String, size_t index, uint8_t* data, size_t len, bool final) {
      receiveUpload(request, index, data, len, final, false);
    });
  server.on("/api/assets", HTTP_POST, uploadResponse,
    [](AsyncWebServerRequest* request, String, size_t index, uint8_t* data, size_t len, bool final) {
      receiveUpload(request, index, data, len, final, true);
    });
}

// Minimal web server for AP mode (captive portal + setup)
void setupAPWebServer() {
  // Serve the captive portal setup page
  server.on("/setup", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(200, "text/html", SETUP_PAGE);
  });

  // Return current config (for pre-filling the form)
  server.on("/api/setup", HTTP_GET, [](AsyncWebServerRequest* request) {
    char mqttSrv[65], mqttUser[33];
    configStore.getMqttServer(mqttSrv, sizeof(mqttSrv));
    configStore.getMqttUsername(mqttUser, sizeof(mqttUser));
    JsonDocument doc;
    doc["device_name"] = deviceName;
    doc["mqtt_server"] = mqttSrv;
    doc["mqtt_port"] = configStore.getMqttPort();
    doc["mqtt_user"] = mqttUser;
    auto* response = request->beginResponseStream("application/json");
    serializeJson(doc, *response);
    request->send(response);
  });

  // Save WiFi + MQTT credentials
  server.on("/api/setup", HTTP_POST, [](AsyncWebServerRequest* request) {},
    NULL,
    [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
      // ESPAsyncWebServer frees _tempObject on request destruction, including
      // disconnects; keep this accumulator POD and allocated with calloc.
      struct SetupBody { size_t received; size_t total; char data[512]; };
      auto* body = static_cast<SetupBody*>(request->_tempObject);
      if (total == 0 || total > 512 || index > total || len > total - index) {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid body size\"}");
        return;
      }
      if (index == 0) {
        if (body) { request->send(400); return; }
        body = static_cast<SetupBody*>(calloc(1, sizeof(SetupBody)));
        if (!body) { request->send(503); return; }
        body->total = total;
        request->_tempObject = body;
      }
      if (!body || body->total != total || body->received != index) {
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid body sequence\"}");
        return;
      }
      memcpy(body->data + index, data, len);
      body->received += len;
      if (body->received == total) {
        ConfigMutationGuard guard;
        if (!guard) { request->send(409); return; }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, static_cast<const char*>(body->data), body->received);
        if (err) {
          request->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid JSON\"}");
          return;
        }
        const char* ssid = doc["ssid"] | "";
        const char* password = doc["password"] | "";
        if (strlen(ssid) == 0) {
          request->send(400, "application/json", "{\"ok\":false,\"error\":\"SSID required\"}");
          return;
        }
        configStore.beginWriteCheck();
        configStore.setWifiCredentials(ssid, password);

        // MQTT config (optional)
        const char* mqttSrv = doc["mqtt_server"] | "homeassistant.local";
        int mqttPort = doc["mqtt_port"] | 1883;
        const char* mqttUser = doc["mqtt_user"] | "";
        const char* mqttPass = doc["mqtt_pass"] | "";
        configStore.setMqttConfig(mqttSrv, mqttPort, mqttUser, mqttPass);

        if(!configStore.writesSucceeded()){request->send(507,"application/json","{\"ok\":false,\"error\":\"Settings could not be saved\"}");return;}
        request->send(200, "application/json", "{\"ok\":true}");
        Serial.println("WiFi credentials saved. Restarting...");
        delay(1000);
        ESP.restart();
      }
    }
  );

  // WiFi network scan
  server.on("/api/scan", HTTP_GET, [](AsyncWebServerRequest* request) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_FAILED) {
      WiFi.scanNetworks(true);  // Start async scan
      request->send(200, "application/json", "[]");
      return;
    }
    if (n == WIFI_SCAN_RUNNING) {
      request->send(200, "application/json", "[]");
      return;
    }
    // Scan complete: serialize SSIDs without altering quotes or backslashes.
    JsonDocument doc;
    JsonArray networks = doc.to<JsonArray>();
    for (int i = 0; i < n; i++) {
      JsonObject network = networks.add<JsonObject>();
      network["ssid"] = WiFi.SSID(i);
      network["rssi"] = WiFi.RSSI(i);
      network["open"] = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    }
    WiFi.scanDelete();
    auto* response = request->beginResponseStream("application/json");
    serializeJson(doc, *response);
    request->send(response);
  });

  // OTA upload also available in AP mode
  registerOTAUploadHandler();

  // Captive portal redirects — redirect all unknown requests to /setup
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/setup");
  });
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/setup");
  });
  server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/setup");
  });
  server.on("/redirect", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/setup");
  });
  server.onNotFound([](AsyncWebServerRequest* request) {
    request->redirect("http://192.168.4.1/setup");
  });

  server.begin();
  Serial.println("AP web server started (captive portal)");
}
