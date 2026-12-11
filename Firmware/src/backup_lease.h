#pragma once
#include <cstdint>
// Token, deadline and lock release form one transition. Clock is sampled under
// the mutex so a preempted expiry cannot compare an old 'now' with a new start.
template<class Mutex> class BackupLease {
 Mutex mutex;
 struct Lock {Mutex& m;explicit Lock(Mutex& value):m(value){m.lock();}~Lock(){m.unlock();}};
 uint32_t token=0,started=0;
 bool pinned=false,releaseRequested=false;
 static constexpr uint32_t duration=600000UL;
public:
 template<class Clock> bool begin(uint32_t value,Clock clock){Lock lock(mutex);if(token||!value)return false;token=value;started=clock();releaseRequested=false;return true;}
 bool active(){Lock lock(mutex);return token!=0;}
 template<class Clock> bool renew(uint32_t value,Clock clock){Lock lock(mutex);const auto now=clock();if(!value||token!=value||releaseRequested||(uint32_t)(now-started)>=duration)return false;started=now;return true;}
 template<class Clock,class Release> bool expire(Clock clock,Release release){Lock lock(mutex);if(!token||(uint32_t)(clock()-started)<duration)return false;if(pinned){releaseRequested=true;return false;}token=0;release();return true;}
 template<class Release> bool end(uint32_t value,Release release){Lock lock(mutex);if(!value||token!=value)return false;if(pinned){releaseRequested=true;return true;}token=0;release();return true;}
 // OTA can synchronously block the owner task. A timeout/end request must not
 // unlock measurement or file writers while that transfer is still running.
 template<class Clock> bool pin(Clock clock){Lock lock(mutex);if(!token||pinned||releaseRequested||(uint32_t)(clock()-started)>=duration)return false;pinned=true;return true;}
 template<class Clock,class Release> void unpin(Clock clock,Release release){Lock lock(mutex);if(!pinned)return;pinned=false;if(token&&(releaseRequested||(uint32_t)(clock()-started)>=duration)){token=0;release();}}
};
