#define _GNU_SOURCE
#define Py_BUILD_CORE
#include <Python.h>
#include "internal/pycore_interp.h"
#include <dlfcn.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <time.h>
#include <stddef.h>
#define MAX_WAITS 128
#define SLOW_NS 2000000ULL
struct sample {uint64_t started_ns,elapsed_ns;void *mutex,*caller;const char *module,*symbol;uint64_t module_offset;int result;
 int operation,clock_id,gil_mutex,locked_start,locked_end;uint64_t deadline_ns,clock_started_ns,clock_finished_ns,realtime_start_ns,realtime_end_ns,owner_start_tid,owner_end_tid;};
struct tls_scope {unsigned active,stored,dropped;struct sample records[MAX_WAITS];};
static _Thread_local struct tls_scope scope __attribute__((tls_model("initial-exec")));
static struct _gil_runtime_state *known_gil;
extern int real_mutex_lock(pthread_mutex_t *);
__asm__(".symver real_mutex_lock,__pthread_mutex_lock@GLIBC_2.2.5");
static int (*cond_timed)(pthread_cond_t*,pthread_mutex_t*,const struct timespec*);
static int (*cond_plain)(pthread_cond_t*,pthread_mutex_t*);
static int (*cond_clock)(pthread_cond_t*,pthread_mutex_t*,clockid_t,const struct timespec*);
static int (*sem_plain)(sem_t*);static int (*sem_clock)(sem_t*,clockid_t,const struct timespec*);
__attribute__((constructor)) static void initialize(void){cond_timed=dlsym(RTLD_NEXT,"pthread_cond_timedwait");cond_plain=dlsym(RTLD_NEXT,"pthread_cond_wait");cond_clock=dlsym(RTLD_NEXT,"pthread_cond_clockwait");sem_plain=dlsym(RTLD_NEXT,"sem_wait");sem_clock=dlsym(RTLD_NEXT,"sem_clockwait");}
static uint64_t now(clockid_t clock){struct timespec ts;if(clock_gettime(clock,&ts))return 0;return (uint64_t)ts.tv_sec*1000000000ULL+ts.tv_nsec;}
static void owner(struct sample *s,int end){
 if(!known_gil||s->mutex!=&known_gil->mutex)return;
 s->gil_mutex=1;int locked=_Py_atomic_load_relaxed(&known_gil->locked);uint64_t tid=0;
 /* The CPython caller holds gil->mutex before and after pthread_cond_wait.
    Only inspect last_holder when locked==1; never dereference an unlocked stale holder. */
 if(locked==1){PyThreadState *holder=(PyThreadState*)_Py_atomic_load_relaxed(&known_gil->last_holder);if(holder)tid=holder->native_thread_id;}
 if(end){s->locked_end=locked;s->owner_end_tid=tid;}else{s->locked_start=locked;s->owner_start_tid=tid;}
}
static struct sample begin(void *mutex,void *caller,int op,int clock,const struct timespec *deadline){
 struct sample s={.mutex=mutex,.caller=caller,.operation=op,.clock_id=clock};
 s.started_ns=now(CLOCK_MONOTONIC);s.realtime_start_ns=now(CLOCK_REALTIME);
 if(clock>=0)s.clock_started_ns=now(clock);
 if(deadline)s.deadline_ns=(uint64_t)deadline->tv_sec*1000000000ULL+deadline->tv_nsec;
 if(op==2||op==3||op==4)owner(&s,0);
 return s;
}
static void finish(struct sample *s,int rc){s->elapsed_ns=now(CLOCK_MONOTONIC)-s->started_ns;s->result=rc;
 if(s->elapsed_ns<SLOW_NS)return;
 s->realtime_end_ns=now(CLOCK_REALTIME);if(s->clock_id>=0)s->clock_finished_ns=now(s->clock_id);
 if(s->operation==2||s->operation==3||s->operation==4)owner(s,1);
 if(scope.stored<MAX_WAITS)scope.records[scope.stored++]=*s;else scope.dropped++;
}
int pthread_mutex_lock(pthread_mutex_t *mutex){if(!scope.active)return real_mutex_lock(mutex);struct sample s=begin(mutex,__builtin_return_address(0),1,-1,NULL);int rc=real_mutex_lock(mutex);finish(&s,rc);return rc;}
int pthread_cond_timedwait(pthread_cond_t *cond,pthread_mutex_t *mutex,const struct timespec *deadline){if(!scope.active)return cond_timed(cond,mutex,deadline);
 /* glibc 2.39 x86-64: bit 1 of __wrefs selects CLOCK_MONOTONIC. */
 int clock=(cond->__data.__wrefs&2)?CLOCK_MONOTONIC:CLOCK_REALTIME;
 struct sample s=begin(mutex,__builtin_return_address(0),2,clock,deadline);int rc=cond_timed(cond,mutex,deadline);finish(&s,rc);return rc;}
int pthread_cond_wait(pthread_cond_t *cond,pthread_mutex_t *mutex){if(!scope.active)return cond_plain(cond,mutex);struct sample s=begin(mutex,__builtin_return_address(0),3,-1,NULL);int rc=cond_plain(cond,mutex);finish(&s,rc);return rc;}
int pthread_cond_clockwait(pthread_cond_t *cond,pthread_mutex_t *mutex,clockid_t clock,const struct timespec *deadline){if(!scope.active)return cond_clock(cond,mutex,clock,deadline);struct sample s=begin(mutex,__builtin_return_address(0),4,clock,deadline);int rc=cond_clock(cond,mutex,clock,deadline);finish(&s,rc);return rc;}
int sem_wait(sem_t *sem){if(!scope.active)return sem_plain(sem);struct sample s=begin(sem,__builtin_return_address(0),5,-1,NULL);int rc=sem_plain(sem);finish(&s,rc);return rc;}
int sem_clockwait(sem_t *sem,clockid_t clock,const struct timespec *deadline){if(!scope.active)return sem_clock(sem,clock,deadline);struct sample s=begin(sem,__builtin_return_address(0),6,clock,deadline);int rc=sem_clock(sem,clock,deadline);finish(&s,rc);return rc;}
void aplus_wait_configure_gil(void){known_gil=PyInterpreterState_Main()->ceval.gil;}
void aplus_wait_begin(void){scope.stored=0;scope.dropped=0;scope.active=1;}
void aplus_wait_end(void){scope.active=0;}
unsigned aplus_wait_count(void){return scope.stored;}unsigned aplus_wait_dropped(void){return scope.dropped;}
int aplus_wait_read(unsigned index,struct sample *s){if(scope.active||index>=scope.stored)return -1;*s=scope.records[index];Dl_info info;if(dladdr(s->caller,&info)){s->module=info.dli_fname;s->symbol=info.dli_sname;s->module_offset=(uintptr_t)s->caller-(uintptr_t)info.dli_fbase;}return 0;}
