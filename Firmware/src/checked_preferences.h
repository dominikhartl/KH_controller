#pragma once
#include <Preferences.h>
#include <cstring>
// Sticky status for one owner-task configuration transaction.
class CheckedPreferences : public Preferences {
 bool writeOK = true;
 size_t checked(size_t actual, size_t expected) { writeOK = writeOK && actual == expected; return actual; }
public:
 void resetWriteStatus() { writeOK = true; }
 bool writesSucceeded() const { return writeOK; }
#define CHECK_PUT(name, type) size_t name(const char* key, type value) { return checked(Preferences::name(key,value),sizeof(type)); }
 CHECK_PUT(putFloat,float)
 CHECK_PUT(putInt,int32_t)
 CHECK_PUT(putUInt,uint32_t)
 CHECK_PUT(putUChar,uint8_t)
 CHECK_PUT(putUShort,uint16_t)
 CHECK_PUT(putULong,uint32_t)
 CHECK_PUT(putBool,bool)
#undef CHECK_PUT
 size_t putBytes(const char* key,const void* data,size_t n) { return checked(Preferences::putBytes(key,data,n),n); }
 size_t putString(const char* key,const char* value) {
   size_t n=Preferences::putString(key,value);
   checked(n,strlen(value));
   if (!*value && Preferences::getString(key,"invalid") != value) writeOK=false;
   return n;
 }
};
