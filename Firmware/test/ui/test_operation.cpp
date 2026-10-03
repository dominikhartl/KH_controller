#include <cassert>
#include "operation_control.h"
int main(){OperationControl op;assert(op.current()==0);assert(op.queue('B'));assert(op.current()=='B');assert(!op.queue('C'));assert(op.take()=='B');assert(op.current()=='B');op.finish();assert(op.current()==0);assert(op.tryBegin());assert(op.current()==0);op.finish();}
