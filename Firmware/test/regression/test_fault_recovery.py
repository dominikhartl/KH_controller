"""Compile production recovery state: first-fault lifetime and bounded persistence."""
from pathlib import Path
import subprocess, tempfile, unittest
ROOT=Path(__file__).resolve().parents[2]
class RecoveryTests(unittest.TestCase):
 def test_fault_lifetime_and_journal(self):
  code=r'''
#include "fault_state.h"
#include <cassert>
#include <cstring>
int main() {
 FaultState s;
 MotorFaultRecord f{}; f.code=MotorFaultCode::UartUnavailable; f.motor=MotorId::Titration; f.runId=17;
 assert(s.capture(f)); assert(s.active);
 auto secondary=f; secondary.code=MotorFaultCode::Timeout; secondary.motor=MotorId::Sample;
 assert(!s.capture(secondary)); assert(s.first.motor==MotorId::Titration);
 assert(s.first.code==MotorFaultCode::UartUnavailable);
 s.recovered(); assert(!s.active); assert(s.first.runId==17);
 s.beginAttempt(18); assert(s.first.code==MotorFaultCode::None);
 f.code=MotorFaultCode::Aborted; assert(!s.capture(f)); assert(!s.active);
 FaultJournal j{}; FaultEvent e{};
 for(int i=1;i<=12;++i){e.sequence=i; snprintf(e.message,sizeof(e.message),"event %d",i); j.append(e);}
 assert(j.count==8); assert(j.events[0].sequence==5); assert(j.events[7].sequence==12);
 auto crc=faultChecksum(j); j.events[0].message[0]='X'; assert(crc!=faultChecksum(j));
 assert(sizeof(FaultJournal)<8192);
}
'''
  with tempfile.TemporaryDirectory() as d:
   p=Path(d); (p/'t.cpp').write_text(code)
   subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(ROOT/'src'),str(p/'t.cpp'),'-o',str(p/'t')],check=True)
   subprocess.run([str(p/'t')],check=True)
if __name__=='__main__': unittest.main()
