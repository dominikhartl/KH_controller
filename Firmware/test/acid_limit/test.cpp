#include <cassert>
#include <cmath>
#include <initializer_list>
#include "acid_limit.h"
int main() {
 assert(khWithinMeasurementRange(12));
 assert(!khWithinMeasurementRange(12.001));
 assert(!khWithinMeasurementRange(NAN));
 assert(!khWithinMeasurementRange(-1));
 assert(fabs(acidLimitML(69,.024,1,100,false)-(12*69/67.2+.1))<.0001);
 for (int requested : {20, 100, 1000}) {
   int used=0;
   while (used < 1051) {
     int step=boundedAcidStep(requested,used,1051);
     assert(step>0 && used+step<=1051);
     used+=step;
   }
   assert(used==1051);
 }
 auto v=acidLimitML(69,.024,1,100,true);
 assert(fabs(v-(14.2*69/67.2+.1))<.0001);
 assert(acidLimitML(69,.012,1,100,true)>v);
 assert(std::isnan(acidLimitML(0,.024,1,100,true)));
 assert(std::isnan(acidLimitML(69,NAN,1,100,true)));
 assert(std::isnan(acidLimitML(69,.024,0,100,true)));
 assert(boundedAcidStep(100,950,1000)==50);
 assert(boundedAcidStep(100,1000,1000)==0);
 assert(boundedAcidStep(100,1001,1000)==0);
}
