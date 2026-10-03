"""Execute production log storage/replay and live serialization with ArduinoJson.
Only transport, clock and ESP task identity are replaced at the hardware boundary.
"""
from pathlib import Path
import subprocess, tempfile
root=Path(__file__).resolve().parents[2]
s=(root/'src/web_server.cpp').read_text()
struct=s[s.index('static const uint8_t LOG_BUF_MAX'):s.index('// In-memory cache for last Gran')]
functions=s[s.index('static void addLogEntry(char type'):s.index('static void sendMesData(AsyncWebSocketClient* client) {')]
functions=functions[:functions.index('static void sendMesData')] if 'static void sendMesData' in functions else functions
chunk=s[s.index('          case 11: {'):s.index('          case 12:',s.index('          case 11: {'))]
chunk=chunk[chunk.index('{')+1:chunk.rfind('}')]
chunk=chunk.replace('cursor->','cursor.')
live=s[s.index('void broadcastMessage(const char* msg) {'):s.index('void broadcastMotorDiag(')]
code='''#include <ArduinoJson.h>
#include <string>
#include <ctime>
#include <cassert>
#include "activity_context.h"
using String=std::string;
int core=1; int xPortGetCoreID(){return core;}
struct AsyncWebSocketClient { std::string payload; void text(const String& s){payload=s;} };
struct WS { int count(){return 1;} } ws;
std::string livePayload; void safeTextAll(const char* s){livePayload=s;}
'''+struct+functions+live+'''
struct Cursor {String event;size_t eventOffset=0;};
size_t exportEvents(Cursor& cursor, char* b, size_t maxLen, uint16_t& dp, int& ds) {
'''+chunk+'''
}
int main(){
 AsyncWebSocketClient client;
 sendLogData(&client); JsonDocument empty; assert(!deserializeJson(empty,client.payload));
 assert(empty["entries"].size()==0);
 std::string text="Endpoint: 9.03 mL @ pH 4.46 (Gran, R²=0.993) ";
 text += std::string(240,'x'); text += " \\\"quoted\\\"\\nline";
 { ActivityScope activity(measurementActivity);
   for(int i=0;i<40;i++)broadcastMessage(text.c_str());
   JsonDocument live; assert(!deserializeJson(live,livePayload));
   assert(live["measurement"].as<unsigned>()!=0);
   assert(live["ts"].as<unsigned>()>0);
   assert(live["text"].as<std::string>()==text);
   sendLogData(&client); JsonDocument replay; assert(!deserializeJson(replay,client.payload));
   assert(client.payload.size()>4096); assert(replay["entries"].size()==40);
   for(JsonObject e:replay["entries"].as<JsonArray>()) {
     assert(e["text"].as<std::string>()==text);
     assert(e["measurement"].as<unsigned>()==live["measurement"].as<unsigned>());
   }
   Cursor cursor;uint16_t point=0;int section=11;std::string exported="[";
   while(section==11) {char buffer[64];auto n=exportEvents(cursor,buffer,sizeof(buffer),point,section);assert(n>0);exported.append(buffer,n);}
   exported+="]";JsonDocument exportedJson;assert(!deserializeJson(exportedJson,exported));
   assert(exportedJson.size()==40);assert(exportedJson[39]["text"].as<std::string>()==text);
   core=0;broadcastMessage("Device busy: command rejected");
   JsonDocument other; assert(!deserializeJson(other,livePayload));assert(other["measurement"]==0);
 }
 core=1;broadcastMessage("Restarting...");JsonDocument other;
 assert(!deserializeJson(other,livePayload));assert(other["measurement"]==0);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'wire.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-Wall','-Wextra','-Werror','-I',str(root/'src'),'-I',str(root/'.pio/libdeps/serial/ArduinoJson/src'),str(p/'wire.cpp'),'-o',str(p/'wire')],check=True)
 subprocess.run([str(p/'wire')],check=True)
print('PASS: full live/replayed text, >4KB snapshot, run metadata, general events, empty reconnect')
