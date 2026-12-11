#include <cassert>
#include <cmath>
#include "ui_validation.h"
int main(){
 assert(!validUIConfigNumber("fast_ph",4.9)); assert(validUIConfigNumber("fast_ph",5));
 assert(validUIConfigNumber("hcl_volume",0));assert(!validUIConfigNumber("hcl_volume",-1));assert(!validUIConfigNumber("hcl_volume",20001));
 assert(validUIConfigNumber("mix_delay",500));assert(validUIConfigNumber("mix_delay",10000));assert(!validUIConfigNumber("mix_delay",499));assert(!validUIConfigNumber("mix_delay",500.5));
 assert(!validUIConfigNumber("titration_vol",NAN));assert(!validUIConfigNumber("titration_vol",INFINITY));assert(validUIConfigNumber("titration_vol",9.7));
 assert(!validUIConfigNumber("sample_cal_vol",.1));assert(!validUIConfigNumber("sample_cal_revs",2201));assert(!validUIConfigNumber("endpoint_method",9));
 assert(validUIConfigNumber("ph_sensor",3)); assert(!validUIConfigNumber("ph_sensor",-1)); assert(!validUIConfigNumber("max_acid_ml",10));assert(!validUIConfigNumber("unknown",1));
}
