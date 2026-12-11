#include "evidence_policy.h"
#include <cassert>
int main(){
 assert(evidenceCanAppend(100,50,100000));
 assert(!evidenceCanAppend(100,50,32768));
 assert(!evidenceCanAppend(128*1024,50,100000));
 assert(!evidenceCanAppend(0,0,100000));
 assert(!evidenceWriteComplete(100,50,49,149));
 assert(!evidenceWriteComplete(100,50,50,149));
 assert(evidenceWriteComplete(100,50,50,150));
}
