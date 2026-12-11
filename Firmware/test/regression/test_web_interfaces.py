"""Execute extracted HTTP-handler logic with host JSON and request/file boundaries.

These fixtures reproduce fragmented setup requests, escaping and 240-row exports
without connecting to the controller or reading any deployment credentials.
"""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'src/web_server.cpp'
JSON_INCLUDE = ROOT / '.pio/libdeps/serial/ArduinoJson/src'


def compile_run(code):
    with tempfile.TemporaryDirectory() as temp:
        source = pathlib.Path(temp) / 'test.cpp'
        binary = pathlib.Path(temp) / 'test'
        source.write_text(code)
        subprocess.run(['c++', '-std=c++17', '-I', str(JSON_INCLUDE), str(source), '-o', str(binary)], check=True, capture_output=True, text=True)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        if result.returncode:
            raise AssertionError(result.stderr or result.stdout)


PREAMBLE = r'''
#include <ArduinoJson.h>
#include <cassert>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <ctime>
using std::isfinite;
#include <string>
#include <vector>
#include <memory>
#include <algorithm>
#include <sstream>
using String = std::string;
struct Response : std::ostringstream {};
struct Request {
  void* _tempObject=nullptr;
  int status=0;
  std::string payload;
  ~Request() { free(_tempObject); }
  void send(int code, const char* = "", const std::string& body = "") { status=code; payload=body; }
  Response* beginResponseStream(const char*) {return new Response;}
  void send(Response* response) {status=200;payload=response->str();delete response;}
};
struct ConfigMutationGuard { explicit operator bool() const {return true;} };
int saved=0;
struct Config {
  void beginWriteCheck() {} bool writesSucceeded(){return true;}
  void setWifiCredentials(const char* ssid,const char*) {assert(!strcmp(ssid,"Fixture"));saved++;}
  void setMqttConfig(const char*,int,const char*,const char*) {}
  void getMqttServer(char* out,size_t n) {snprintf(out,n,"broker\\host");}
  void getMqttUsername(char* out,size_t n) {snprintf(out,n,"a\"b");}
  int getMqttPort() {return 1883;}
} configStore;
char deviceName[]="Fixture";
struct SerialType {void println(const char*) {}} Serial;
constexpr unsigned HEAP_CRITICAL_THRESHOLD=12000;
struct EspType {void restart() {} unsigned getFreeHeap(){return 1000000;} } ESP;
void delay(int) {}
const int WIFI_AUTH_OPEN=0;
struct WifiType {
  std::string SSID(int) {return "Aquarium \\\"WiFi";}
  int RSSI(int) {return -40;}
  int encryptionType(int) {return WIFI_AUTH_OPEN;}
  void scanDelete() {}
} WiFi;
'''


class WebInterfaceTests(unittest.TestCase):
    def test_recovery_tail_preserves_separator_with_arduino_string_writer(self):
        src = SOURCE.read_text()
        body = src.split('case 12: { // Append a coherent recovery snapshot, streamed across bounded chunks.', 1)[1].split('          default:', 1)[0]
        code = r'''
#include <ArduinoJson.h>
#include <cassert>
#include <cstring>
#include <cmath>
#include <string>
#include <algorithm>
#include <memory>
using std::isfinite;
struct String : std::string {
 using std::string::string;using std::string::operator=;
 String(const std::string& value):std::string(value){}
};
// ArduinoJson's Arduino String writer replaces existing text (unlike std::string).
size_t serializeJson(const JsonDocument& d,String& out){std::string text;auto n=ArduinoJson::serializeJson(d,text);out=text;return n;}
void addRecoveryJson(JsonObject d){d["motor_fault"]=false;d["last_error"]="prior fault";}
struct Temperature {bool valid=false;float value=NAN;int state=0;uint32_t sequence=0,ageMs=0,failures=3,recoveries=0;};
Temperature copyTemperatureStatus(){return {};}
const char* temperatureStateName(int){return "backoff";}
struct Result{float measurementTemp=NAN;bool temperatureFromSensor=false;};
struct Cursor{String event;size_t eventOffset=0;bool available=false;Result result;};
auto cursor=std::make_shared<Cursor>();int ds=12;
size_t fill(char* b,size_t maxLen){switch(ds){case 12:{
''' + body + r'''
default:return 0;}}
int main(){for(size_t chunk : {1,7,128,4096}){
 cursor=std::make_shared<Cursor>();ds=12;std::string text="{\"event_log\":[{\"message\":\"prior\"}";char b[4096];
 for(int i=0;i<4096;i++){size_t n=fill(b,chunk);if(!n)break;assert(n<=chunk);text.append(b,n);}
 JsonDocument doc;assert(!deserializeJson(doc,text));assert(doc["event_log"].size()==1);
 assert(doc["recovery"]["last_error"]=="prior fault");assert(doc["recovery"]["temperature"]["state"]=="backoff");
 assert(doc["recovery"]["measurement_temperature_source"]=="unavailable");
}}
'''
        compile_run(code)

    def test_setup_accepts_every_two_chunk_split_and_rejects_oversize(self):
        src = SOURCE.read_text()
        body = src.split('[](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {', 1)[1].split('\n    }\n  );', 1)[0]
        code = PREAMBLE + '\nvoid receive(Request* request,uint8_t* data,size_t len,size_t index,size_t total) {' + body + r'''
}
int main() {
  std::string json=R"({"ssid":"Fixture","password":"example"})";
  for(size_t split=1;split<json.size();split++) {
    saved=0; Request request;
    receive(&request,(uint8_t*)json.data(),split,0,json.size());
    assert(saved==0);
    receive(&request,(uint8_t*)json.data()+split,json.size()-split,split,json.size());
    assert(request.status==200 && saved==1);
  }
  Request large; std::string huge(513,'x'); saved=0;
  receive(&large,(uint8_t*)huge.data(),huge.size(),0,huge.size());
  assert(large.status==400 && saved==0);
}
'''
        compile_run(code)

    def test_setup_prefill_escapes_mqtt_strings(self):
        src = SOURCE.read_text()
        body = src.split('server.on("/api/setup", HTTP_GET, [](AsyncWebServerRequest* request) {', 1)[1].split('\n  });', 1)[0]
        compile_run(PREAMBLE + '\nvoid get(Request* request) {' + body + r'''
}
int main() {
  Request request; get(&request);JsonDocument json;
  assert(!deserializeJson(json,request.payload));
  assert(json["mqtt_user"]=="a\"b");
  assert(json["mqtt_server"]=="broker\\host");
}
''')

    def test_scan_preserves_quotes_and_backslashes(self):
        src = SOURCE.read_text()
        body = src.split('// Scan complete', 1)[1].split('\n  });', 1)[0]
        body = body[body.index('\n'):]
        compile_run(PREAMBLE + '\nvoid scan(Request* request) {int n=1;' + body + r'''
}
int main() {
  Request request;scan(&request);JsonDocument json;
  assert(!deserializeJson(json,request.payload));
  assert(json[0]["ssid"].as<std::string>()==WiFi.SSID(0));
}
''')

    def test_export_keeps_more_than_200_timestamps(self):
        src = SOURCE.read_text()
        body = src.split('// Collect entries keyed by timestamp', 1)[1].split('    char csvLine[256];', 1)[0]
        compile_run(PREAMBLE + '\nvoid run(Request* request) {' + body + r'''
  for(uint32_t i=1;i<=240;i++) assert(findOrAdd(i)>=0);
  assert(nRows==240);
  assert(findOrAdd(240)==239);
  assert(nRows==240);
  // Resource limits must be explicit rather than unbounded allocation.
  int rejected=0;
  for(uint32_t i=241;i<=10000;i++) if(findOrAdd(i)<0) {rejected++;break;}
  assert(rejected==1);
}
int main() {Request request;run(&request);}
''')

    def test_csv_stream_handles_small_chunks_and_terminates(self):
        src=SOURCE.read_text()
        registry=src.split('// Collect entries keyed by timestamp',1)[1].split('    char csvLine[256];',1)[0]
        callback=src.split('request->beginChunkedResponse("text/csv",',1)[1].split('    char cdHeader[80];',1)[0].strip()
        callback=callback[:-2] + ';'  # Remove only the enclosing beginChunkedResponse call.
        compile_run(PREAMBLE + '\nvoid run(Request* request) {' + registry + r'''
  setenv("TZ","UTC",1);tzset();
  findOrAdd(1700000000);findOrAdd(1700000060);
  rows[0].kh=7.25;rows[0].ph=8.1;
  auto fill =
''' + callback + r'''
  std::string output;uint8_t buffer[17];bool finished=false;
  for(int i=0;i<1000;i++) {
    size_t count=fill(buffer,sizeof(buffer),output.size());
    assert(count<=sizeof(buffer));
    if(!count) {finished=true;break;}
    output.append((char*)buffer,count);
  }
  assert(finished);
  assert(std::count(output.begin(),output.end(),'\n')==3);
  assert(output.find("1700000000,2023-11-14 22:13,7.25,8.10,,,,,,,,,,\n")!=std::string::npos);
  assert(output.find("1700000060,2023-11-14 22:14,,,,,,,,,,,,\n")!=std::string::npos);
  assert(fill(buffer,sizeof(buffer),output.size())==0);
}
int main() {Request request;run(&request);}
''')

    def test_two_clients_receive_initialization_before_loop_drains(self):
        src=SOURCE.read_text()
        declarations=src.split('// On connect,',1)[1].split('// Config changes',1)[0]
        declarations=declarations[declarations.index('\n'):]
        connect=src.split('case WS_EVT_CONNECT:',1)[1].split('      break;',1)[0]
        drain=src.split('void handlePendingWSClient() {',1)[1].split('  if (stateDirty.exchange',1)[0]
        compile_run(PREAMBLE + r'''
#include <atomic>
const int WS_CONNECTED=1;
struct Client {uint32_t number; uint32_t id(){return number;} int status(){return WS_CONNECTED;} void close(){}};
using AsyncWebSocketClient=Client;
Client clients[]={{0},{1},{2}};
struct WS {Client* client(uint32_t id){return &clients[id];}} ws;
std::vector<uint32_t> logs;
void serviceBackupLease() {}
void serviceWebMessages() {}
void broadcastState() {}
void sendMesData(Client*) {}
void sendGranData(Client*) {}
void sendLogData(Client* client) {logs.push_back(client->id());}
''' + declarations + '\nvoid connect(Client* client) {' + connect + '}\nvoid drain() {' + drain + r'''}
int main() {
  connect(&clients[1]);connect(&clients[2]);drain();drain();
  assert(logs.size()==2 && logs[0]==1 && logs[1]==2);
}
''')

    def test_precision_history_respects_requested_cutoff(self):
        src=SOURCE.read_text()
        body=src.split('if (strcmp(sensor, "precision") == 0) {',1)[1].split('  } else if (strcmp(sensor, "gran")',1)[0]
        compile_run(PREAMBLE + r'''
struct File {
  int i=0; bool available(){return i<2;}
} f;
int readCSVLine(File& f,char* line,size_t len) {
  snprintf(line,len,"%u,10,7,0.1,6.9,7.1,20",f.i++==0 ? 100U:1000U);return strlen(line);
}
int main() {
  JsonDocument json;JsonArray dataArr=json.to<JsonArray>();char line[256];uint32_t cutoff=500;
''' + body + r'''
  assert(dataArr.size()==1 && dataArr[0][0]==1000);
}
''')


if __name__ == '__main__':
    unittest.main()
