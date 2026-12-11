#pragma once
#include <atomic>
#include <cstddef>
// One AsyncTCP producer and one loopTask consumer. No pointers to caller storage.
template<class T, size_t Capacity> class OwnerQueue {
 static_assert(Capacity > 1, "queue requires spare slot");
 T entries[Capacity]{};
 std::atomic<size_t> head{0}, tail{0};
public:
 bool push(const T& entry) {
  auto h=head.load(std::memory_order_relaxed), next=(h+1)%Capacity;
  if(next==tail.load(std::memory_order_acquire))return false;
  entries[h]=entry;head.store(next,std::memory_order_release);return true;
 }
 bool pop(T& entry) {
  auto t=tail.load(std::memory_order_relaxed);
  if(t==head.load(std::memory_order_acquire))return false;
  entry=entries[t];tail.store((t+1)%Capacity,std::memory_order_release);return true;
 }
};
