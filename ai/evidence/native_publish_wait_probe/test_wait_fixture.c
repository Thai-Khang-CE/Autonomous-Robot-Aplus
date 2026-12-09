/* A known held mutex to verify ownership attribution and timing. */
#include <pthread.h>
#include <unistd.h>

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;

int take_fixture_lock(void) { return pthread_mutex_lock(&mutex); }
int release_fixture_lock(void) { return pthread_mutex_unlock(&mutex); }
void hold_fixture_lock(void) { usleep(80000); }
