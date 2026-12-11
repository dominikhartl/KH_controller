"""Exercise production delay arithmetic across the millis rollover."""
import pathlib
import subprocess
import tempfile
import unittest
ROOT=pathlib.Path(__file__).resolve().parents[2]
class MotorDelayTests(unittest.TestCase):
    def test_rollover_does_not_skip_hold(self):
        src=(ROOT/'src/motors.cpp').read_text()
        body=src[src.index('static void yieldingDelay('):src.index('// Wash progress tracking')]
        code='''#include <cassert>
#include <climits>
unsigned long nowMs=ULONG_MAX-5, elapsed=0;
unsigned long millis(){return nowMs;}
void (*yieldCb)()=nullptr;
void delay(unsigned long ms){nowMs+=ms; elapsed+=ms;}
'''+body+'\nint main(){yieldingDelay(20); assert(elapsed==20);}\n'
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d); (p/'test.cpp').write_text(code)
            subprocess.run(['c++',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
            subprocess.run([str(p/'test')],check=True)
    def test_discovery_pacing_survives_rollover(self):
        src=(ROOT/'src/ha_discovery.cpp').read_text()
        body=src[src.index('static void mqttPacedDelay('):src.index('static void publishDiscoveryPayload')]
        code='''#include <cassert>
#include <climits>
unsigned long nowMs=ULONG_MAX-5, elapsed=0;
unsigned long millis(){return nowMs;}
void delay(unsigned long ms){nowMs+=ms; elapsed+=ms;}
struct Client {void loop(){}};
struct MQTT {Client client; Client& getClient(){return client;}} mqttManager;
'''+body+'\nint main(){mqttPacedDelay(20); assert(elapsed==20);}\n'
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d); (p/'test.cpp').write_text(code)
            subprocess.run(['c++',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
            subprocess.run([str(p/'test')],check=True)
if __name__=='__main__': unittest.main()
