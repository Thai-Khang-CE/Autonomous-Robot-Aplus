#include <cstdint>
#include "delivery_trace.hpp"
uint64_t now_ns() {
  timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
  return uint64_t(t.tv_sec)*1000000000+t.tv_nsec;
}
int main(){
  printf("%lu\n",now_ns());
  delivery::mark(0);
  for(int block=0;block<8;block++){
    auto a=now_ns();
    for(int i=0;i<1000;i++) asm volatile("" ::: "memory");
    auto b=now_ns();
    for(int i=0;i<1000;i++) for(unsigned e=3;e<=8;e++) delivery::mark(e);
    auto c=now_ns();
    printf("%lu %lu\n",b-a,c-b);
  }
}
