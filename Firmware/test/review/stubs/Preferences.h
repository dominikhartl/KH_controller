#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
using String=std::string;
class Preferences { public:
 static bool fail;
#define PUT(name,type) size_t name(const char*,type){return fail?0:sizeof(type);}
 PUT(putFloat,float) PUT(putInt,int32_t) PUT(putUInt,uint32_t) PUT(putUChar,uint8_t) PUT(putUShort,uint16_t) PUT(putULong,uint32_t) PUT(putBool,bool)
#undef PUT
 size_t putBytes(const char*,const void*,size_t n){return fail?0:n;}
 size_t putString(const char*,const char* s){return fail?0:std::char_traits<char>::length(s);}
 String getString(const char*,const char*){return "unchanged";}
};
inline bool Preferences::fail=false;
