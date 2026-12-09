#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <sys/timex.h>
#include <unistd.h>
static uint64_t ns(clockid_t clock){struct timespec ts;if(clock_gettime(clock,&ts))return 0;return (uint64_t)ts.tv_sec*1000000000ULL+ts.tv_nsec;}
int main(void){char line[64];unsigned sequence=0;puts("{\"ready\":true}");fflush(stdout);
 while(fgets(line,sizeof(line),stdin)){
  if(!strncmp(line,"quit",4))return 0;
  if(strncmp(line,"sample",6))return 2;
  struct timex tx={0};int state=adjtimex(&tx);
  uint64_t mono=ns(CLOCK_MONOTONIC),raw=ns(CLOCK_MONOTONIC_RAW),real=ns(CLOCK_REALTIME),boot=ns(CLOCK_BOOTTIME),end=ns(CLOCK_MONOTONIC);
  printf("{\"sequence\":%u,\"pid\":%ld,\"monotonic_ns\":%llu,\"raw_ns\":%llu,\"realtime_ns\":%llu,\"boottime_ns\":%llu,\"monotonic_end_ns\":%llu,\"timex_state\":%d,\"tick_us\":%ld,\"freq_scaled_ppm\":%ld,\"offset\":%ld,\"status\":%d,\"hz\":%ld}\n",++sequence,(long)getpid(),(unsigned long long)mono,(unsigned long long)raw,(unsigned long long)real,(unsigned long long)boot,(unsigned long long)end,state,tx.tick,tx.freq,tx.offset,tx.status,sysconf(_SC_CLK_TCK));fflush(stdout);
 }
 return 0;
}
