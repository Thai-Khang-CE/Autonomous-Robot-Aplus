/* Diagnostic for the glibc x86-64 runtime. Enable only on the isolated
 * supervisor. Record slow waits in TLS, then resolve addresses after publish.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <time.h>

#define MAX_WAITS 64
#define SLOW_NS 2000000ULL

struct wait_sample {
    uint64_t started_ns;
    uint64_t elapsed_ns;
    void *mutex;
    void *caller;
    const char *module;
    const char *symbol;
    uint64_t module_offset;
    int result;
};

struct wait_scope {
    unsigned active;
    unsigned lock_calls;
    unsigned stored;
    unsigned dropped;
    struct wait_sample waits[MAX_WAITS];
};

static _Thread_local struct wait_scope scope __attribute__((tls_model("initial-exec")));

/* Ubuntu glibc exports this compatibility symbol for the actual lock routine.
 * Calling it avoids dlsym or initialization locks from inside the wrapper.
 */
extern int real_mutex_lock(pthread_mutex_t *);
__asm__(".symver real_mutex_lock,__pthread_mutex_lock@GLIBC_2.2.5");

static uint64_t monotonic_ns(void)
{
    struct timespec time;
    if (clock_gettime(CLOCK_MONOTONIC, &time) != 0)
        return 0;
    return (uint64_t)time.tv_sec * 1000000000ULL + (uint64_t)time.tv_nsec;
}

int pthread_mutex_lock(pthread_mutex_t *mutex)
{
    if (!scope.active)
        return real_mutex_lock(mutex);

    scope.lock_calls++;
    uint64_t started_ns = monotonic_ns();
    int result = real_mutex_lock(mutex);
    uint64_t finished_ns = monotonic_ns();
    if (started_ns && finished_ns >= started_ns + SLOW_NS) {
        if (scope.stored < MAX_WAITS) {
            scope.waits[scope.stored++] = (struct wait_sample) {
                .started_ns = started_ns,
                .elapsed_ns = finished_ns - started_ns,
                .mutex = mutex,
                .caller = __builtin_extract_return_addr(__builtin_return_address(0)),
                .result = result,
            };
        } else {
            scope.dropped++;
        }
    }
    return result;
}


static int (*next_sem_wait)(sem_t *);
static int (*next_sem_clockwait)(sem_t *,clockid_t,const struct timespec *);
static int (*next_cond_timedwait)(pthread_cond_t *,pthread_mutex_t *,const struct timespec *);
static int (*next_cond_wait)(pthread_cond_t *,pthread_mutex_t *);
static int (*next_cond_clockwait)(pthread_cond_t *,pthread_mutex_t *,clockid_t,const struct timespec *);
__attribute__((constructor)) static void initialize_cond_wrappers(void) {
    next_sem_wait=dlsym(RTLD_NEXT,"sem_wait");
    next_sem_clockwait=dlsym(RTLD_NEXT,"sem_clockwait");
    next_cond_timedwait=dlsym(RTLD_NEXT,"pthread_cond_timedwait");
    next_cond_wait=dlsym(RTLD_NEXT,"pthread_cond_wait");
    next_cond_clockwait=dlsym(RTLD_NEXT,"pthread_cond_clockwait");
}
static void record_cond(uint64_t start,void *mutex,void *caller,int result) {
    if (!scope.active) return;
    uint64_t end=monotonic_ns();
    if (end>=start+SLOW_NS) {
        if (scope.stored<MAX_WAITS) scope.waits[scope.stored++]=(struct wait_sample){.started_ns=start,.elapsed_ns=end-start,.mutex=mutex,.caller=caller,.result=result};
        else scope.dropped++;
    }
}
int pthread_cond_timedwait(pthread_cond_t *cond,pthread_mutex_t *mutex,const struct timespec *deadline) {
    uint64_t start=scope.active?monotonic_ns():0;
    int rc=next_cond_timedwait(cond,mutex,deadline);
    if(start)record_cond(start,mutex,__builtin_return_address(0),rc);
    return rc;
}
int pthread_cond_wait(pthread_cond_t *cond,pthread_mutex_t *mutex) {
    uint64_t start=scope.active?monotonic_ns():0;
    int rc=next_cond_wait(cond,mutex);
    if(start)record_cond(start,mutex,__builtin_return_address(0),rc);
    return rc;
}
int pthread_cond_clockwait(pthread_cond_t *cond,pthread_mutex_t *mutex,clockid_t clock,const struct timespec *deadline) {
    uint64_t start=scope.active?monotonic_ns():0;
    int rc=next_cond_clockwait(cond,mutex,clock,deadline);
    if(start)record_cond(start,mutex,__builtin_return_address(0),rc);
    return rc;
}
int sem_wait(sem_t *sem) {
 uint64_t start=scope.active?monotonic_ns():0;int rc=next_sem_wait(sem);
 if(start)record_cond(start,sem,__builtin_return_address(0),rc);
 return rc;
}
int sem_clockwait(sem_t *sem,clockid_t clock,const struct timespec *deadline) {
 uint64_t start=scope.active?monotonic_ns():0;int rc=next_sem_clockwait(sem,clock,deadline);
 if(start)record_cond(start,sem,__builtin_return_address(0),rc);
 return rc;
}
void aplus_native_wait_begin(void)
{
    scope.lock_calls = 0;
    scope.stored = 0;
    scope.dropped = 0;
    scope.active = 1;
}

void aplus_native_wait_end(void)
{
    scope.active = 0;
}

unsigned aplus_native_wait_lock_calls(void) { return scope.lock_calls; }
unsigned aplus_native_wait_count(void) { return scope.stored; }
unsigned aplus_native_wait_dropped(void) { return scope.dropped; }

int aplus_native_wait_read(unsigned index, struct wait_sample *sample)
{
    if (scope.active || index >= scope.stored)
        return -1;
    *sample = scope.waits[index];
    Dl_info info;
    if (dladdr(sample->caller, &info)) {
        sample->module = info.dli_fname;
        sample->symbol = info.dli_sname;
        sample->module_offset = (uintptr_t)sample->caller - (uintptr_t)info.dli_fbase;
    }
    return 0;
}
