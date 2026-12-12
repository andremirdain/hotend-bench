// macOS stand-in for Linux <sys/prctl.h>: Klipper only uses it to name threads.
#ifndef BENCH_SHIM_PRCTL_H
#define BENCH_SHIM_PRCTL_H
#include <pthread.h>
#define PR_SET_NAME 15
static inline int prctl(int option, const char *name)
{
    (void)option;
    return pthread_setname_np(name);
}
#endif
