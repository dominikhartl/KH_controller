#include <cassert>
#include "activity_context.h"
int main() {
  ActivityContext context;
  assert(context.current() == 0);
  unsigned first;
  { ActivityScope scope(context); first=context.current(); assert(first!=0); }
  assert(context.current()==0);
  { ActivityScope scope(context); assert(context.current()!=first); }
  auto earlyReturn = [&]() { ActivityScope scope(context); return context.current(); };
  assert(earlyReturn()!=0);
  assert(context.current()==0);
}
