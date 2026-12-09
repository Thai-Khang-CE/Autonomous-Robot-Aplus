#define _GNU_SOURCE
#include <time.h>
void hold_gil_ms(unsigned ms){struct timespec ts;clock_gettime(CLOCK_MONOTONIC,&ts);long long until=(long long)ts.tv_sec*1000000000+ts.tv_nsec+(long long)ms*1000000;do{clock_gettime(CLOCK_MONOTONIC,&ts);}while((long long)ts.tv_sec*1000000000+ts.tv_nsec<until);}
void native_sleep_ms(unsigned ms){struct timespec ts={.tv_sec=ms/1000,.tv_nsec=(ms%1000)*1000000};nanosleep(&ts,0);}

#include <pthread.h>
#include <errno.h>
int cond_deadline_test(int clock){pthread_mutex_t m=PTHREAD_MUTEX_INITIALIZER;pthread_cond_t c;pthread_condattr_t attr;pthread_condattr_init(&attr);pthread_condattr_setclock(&attr,clock);pthread_cond_init(&c,&attr);struct timespec due;clock_gettime(clock,&due);due.tv_nsec+=30000000;if(due.tv_nsec>=1000000000){due.tv_sec++;due.tv_nsec-=1000000000;}pthread_mutex_lock(&m);int rc=pthread_cond_timedwait(&c,&m,&due);pthread_mutex_unlock(&m);pthread_cond_destroy(&c);pthread_condattr_destroy(&attr);pthread_mutex_destroy(&m);return rc;}
