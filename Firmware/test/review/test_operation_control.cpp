#include "operation_control.h"
#include <cassert>
#include <thread>
#include <vector>
int main() {
 OperationControl c;
 assert(!c.busy());
 assert(c.queue('R'));
 assert(c.busy());
 assert(!c.queue('k'));
 assert(!c.tryBegin());
 assert(c.take()=='R');
 assert(c.take()==0);
 assert(c.busy()); // taking a command must not unlock its entire measurement
 c.finish();
 assert(c.tryBegin()); // config mutation excludes scheduled/queued operations
 assert(!c.queue('k'));
 c.finish();
 std::atomic<int> accepted{0};
 std::vector<std::thread> threads;
 for(int i=0;i<16;i++) threads.emplace_back([&]{if(c.queue('R')) ++accepted;});
 for(auto &t:threads)t.join();
 assert(accepted==1);
 assert(c.take()=='R');
 c.finish();
 assert(!c.busy());
}
