#include <cassert>
#include <cmath>
#include "retry_selection.h"
int main(){
 assert(closestKH(8,9,true,8.2,true)==1);
 assert(closestKH(8,8.2,true,9,true)==0);
 assert(closestKH(8,9,true,9,true)==0);
 assert(closestKH(8,9,true,NAN,false)==0);
 assert(closestKH(8,NAN,false,9,true)==1);
 assert(closestKH(8,NAN,false,NAN,false)==-1);
 assert(closestKH(NAN,8,true,9,true)==0);
}
