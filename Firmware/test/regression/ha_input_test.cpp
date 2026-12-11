#include "ha_input.h"
#include <cassert>
int main() {
 float v=42; uint8_t n=9; uint16_t t=42;
 for (auto s : {"", "junk", "12junk", "nan", "inf", "-1", "20001"}) {assert(!HAInput::volume(s,v));assert(v==42);}
 assert(HAInput::volume("12.34",v) && v>12.33 && v<12.35);
 assert(HAInput::volume("0",v)&&v==0);
 for(auto s:{"257","1.5","0","25","abc","12x"}) assert(!HAInput::interval(s,n));
 assert(HAInput::interval("24",n)&&n==24);
 assert(!HAInput::mode("junk",n)&&n==24);
 assert(HAInput::mode("never",n)&&n==2);
 for(auto s:{"24:00","12:60","-1:00","12:30x","garbage","1:00"}) assert(!HAInput::anchor(s,t)&&t==42);
 assert(HAInput::anchor("23:59",t)&&t==1439);
}
