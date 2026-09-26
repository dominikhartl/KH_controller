#include "operation_control.h"
#include <cassert>
#include <cstdio>
int main() {
  OperationControl gate;
  bool abort = true;
  bool initialized = false;
  assert(gate.queue('k', [&]() {
    assert(gate.busy());
    // The consumer must not observe a command until its initialization is done.
    assert(gate.take() == 0);
    abort = false; initialized = true;
  }));
  assert(initialized && !abort && gate.take() == 'k');
  abort = true;
  assert(!gate.queue('R', [&]() { abort = false; }));
  assert(abort); // A rejected command must not erase an abort of active work.
  gate.finish();
  assert(!gate.queue(0, [&]() { assert(false); }));
  assert(!gate.busy());
  puts("queue initialization PASS");
}
