#include "backup_lease.h"
#include <cassert>
#include <mutex>
#include <thread>
#include <atomic>
int main(){
 BackupLease<std::mutex> lease;
 uint32_t now=0;int released=0;auto clock=[&]{return now;};auto release=[&]{++released;};
 assert(lease.begin(42,clock));now=599999;assert(lease.renew(42,clock));now=600001;assert(!lease.expire(clock,release));assert(lease.active());
 now=1200000;assert(lease.expire(clock,release));assert(released==1);assert(!lease.renew(42,clock));assert(!lease.end(42,release));
 now=UINT32_MAX-100;assert(lease.begin(43,clock));now=100;assert(!lease.expire(clock,release));assert(lease.end(43,release));assert(released==2);
 now=0;assert(lease.begin(44,clock));now=600001;
 std::atomic<bool> entered{false},renewStarted{false};bool renewed=true;
 std::thread expiry([&]{lease.expire([&]{entered=true;while(!renewStarted.load())std::this_thread::yield();return now;},release);});
 while(!entered.load())std::this_thread::yield();
 std::thread renewal([&]{renewStarted=true;renewed=lease.renew(44,clock);});
 expiry.join();renewal.join();assert(!renewed);assert(released==3);assert(!lease.active());
 now=0;assert(lease.begin(45,clock));assert(lease.pin(clock));
 now=600001;assert(!lease.expire(clock,release));assert(lease.active());assert(released==3);
 assert(lease.end(45,release));assert(released==3);assert(!lease.renew(45,clock));
 lease.unpin(clock,release);assert(released==4);assert(!lease.active());
 lease.unpin(clock,release);assert(released==4);
}
