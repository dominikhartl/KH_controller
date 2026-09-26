#include "../../src/storage_policy.h"
#include <cassert>
#include <map>
#include <vector>
#include <cstring>
struct MemoryStore {
  std::map<std::string, std::vector<unsigned char>> data;
  bool fail = false;
  size_t getBytes(const char* k, void* p, size_t n) { auto &v=data[k]; if(v.size()!=n)return 0; memcpy(p,v.data(),n); return n; }
  size_t putBytes(const char* k,const void* p,size_t n) { if(fail)return 0; data[k]=std::vector<unsigned char>((const unsigned char*)p,(const unsigned char*)p+n);return n; }
};
int main() {
  uint32_t cutoff=123;
  assert(!historyCutoff(3600,10,cutoff)); assert(cutoff==123);
  assert(historyCutoff(1800000000,10,cutoff)); assert(cutoff==1799136000);
  assert(!validCalibrationVoltage(NAN,1,21));
  assert(!validCalibrationVoltage(1200,10,21));
  assert(!validCalibrationVoltage(1200,1,NAN));
  assert(validCalibrationVoltage(1200,1,21));
  MemoryStore s; TitrationCalibration pair;
  assert(!readTitrationCalibration(s,pair));
  assert(writeTitrationCalibration(s,6000,9.8f));
  assert(readTitrationCalibration(s,pair)&&pair.units==6000);
  s.fail=true; assert(!writeTitrationCalibration(s,7000,12));
  assert(readTitrationCalibration(s,pair)&&pair.units==6000&&pair.volume==9.8f);
  assert(!writeTitrationCalibration(s,0,12)); assert(!writeTitrationCalibration(s,7000,NAN));
}
