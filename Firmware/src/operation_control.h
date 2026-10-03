#ifndef OPERATION_CONTROL_H
#define OPERATION_CONTROL_H
#include <atomic>
// One shared lease covers a whole measurement, calibration, upload or config write.
// A queued command owns the lease before loopTask starts it, closing the check/start race.
class OperationControl {
 std::atomic<bool> active{false};
 std::atomic<char> pending{0};
 std::atomic<char> running{0};
public:
 bool tryBegin() { bool expected=false; return active.compare_exchange_strong(expected,true,std::memory_order_acq_rel); }
 bool busy() const { return active.load(std::memory_order_acquire); }
 char current() const { return running.load(std::memory_order_acquire); }
 void finish() { running.store(0,std::memory_order_release); active.store(false,std::memory_order_release); }
 bool queue(char cmd) { return queue(cmd, []() {}); }
 template<class Initialize> bool queue(char cmd, Initialize initialize) {
   if (!cmd || !tryBegin()) return false;
   // Initialize only the accepted operation, before publishing it to loopTask.
   initialize();
   running.store(cmd, std::memory_order_release);
   pending.store(cmd, std::memory_order_release);
   return true;
 }
 char take() { return pending.exchange(0,std::memory_order_acq_rel); }
};
#endif
