from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2];s=(root/'src/web_server.cpp').read_text()
if 'static bool fillBackupManifest(' in s:
 a=s.index('static bool fillBackupManifest(');b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 body=s[a:i]
else:
 a=s.index('    const char* paths[]={',s.index('server.on("/api/backup/begin"'));b=s.index('    AsyncResponseStream*',a)
 body='static bool fillBackupManifest(JsonDocument& doc){auto files=doc["files"].to<JsonArray>();'+s[a:b]+'return true;}'
code=r'''
#include <ArduinoJson.h>
#include <cassert>
#include <set>
#include <string>
bool mounted=true;bool isFilesystemAvailable(){return mounted;}
struct File{bool readable;operator bool(){return readable;}size_t size(){return 5;}void close(){}};
struct FS{std::set<std::string> present,unreadable;size_t totalBytes(){return mounted?960*1024:0;}bool exists(const char* p){return mounted&&present.count(p);}File open(const char* p,const char*){return {exists(p)&&!unreadable.count(p)};}}LittleFS;
'''+body+r'''
int main(){JsonDocument doc;
 assert(fillBackupManifest(doc));assert(doc["files"].size()==0);
 LittleFS.present.insert("/history/attempts.csv");assert(fillBackupManifest(doc));assert(doc["files"].size()==1);
 LittleFS.unreadable.insert("/history/attempts.csv");assert(!fillBackupManifest(doc));
 LittleFS.present.clear();LittleFS.unreadable.clear();mounted=false;assert(!fillBackupManifest(doc));
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'t.cpp';p.write_text(code)
 subprocess.run(['c++','-std=c++17','-I',str(root/'.pio/libdeps/serial/ArduinoJson/src'),str(p),'-o',d+'/t'],check=True)
 subprocess.run([d+'/t'],check=True)
print('PASS absent, present, unreadable and unavailable filesystem manifests')
