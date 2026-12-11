#include "owner_queue.h"
#include <cassert>
#include <thread>
int main(){
 OwnerQueue<int,4> queue;int n=0;
 assert(!queue.pop(n));assert(queue.push(1));assert(queue.push(2));assert(queue.push(3));assert(!queue.push(4));
 assert(queue.pop(n)&&n==1);assert(queue.push(4));assert(queue.pop(n)&&n==2);assert(queue.pop(n)&&n==3);assert(queue.pop(n)&&n==4);
 std::thread producer([&]{for(int i=1;i<=100000;++i)while(!queue.push(i)){};});
 for(int i=1;i<=100000;++i){while(!queue.pop(n)){}assert(n==i);}producer.join();
}
