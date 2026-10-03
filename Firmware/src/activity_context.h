#ifndef KH_ACTIVITY_CONTEXT_H
#define KH_ACTIVITY_CONTEXT_H
#include <atomic>
#include <cstdint>
// A lightweight event-log identity, independent of measurement/control values.
class ActivityContext {
 public:
  uint32_t current() const { return active.load(); }
  uint32_t begin() { if (++next == 0) ++next; active.store(next); return next; }
  void end() { active.store(0); }
 private:
  uint32_t next = 0; // begin/end are owned by loopTask
  std::atomic<uint32_t> active{0};
};
class ActivityScope {
 public:
  explicit ActivityScope(ActivityContext& context) : context(context) { context.begin(); }
  ~ActivityScope() { context.end(); }
  ActivityScope(const ActivityScope&) = delete;
  ActivityScope& operator=(const ActivityScope&) = delete;
 private:
  ActivityContext& context;
};
#endif
