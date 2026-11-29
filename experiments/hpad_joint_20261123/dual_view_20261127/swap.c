#define _GNU_SOURCE
#include <time.h>
#include <dlfcn.h>
#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>

static void pace(void) {
    static __thread long long last;
    static __thread long step;
    if (!last) {
        const char* v=getenv("DUAL_SWAP_MAX_HZ");
        int hz=v?atoi(v):0;
        step=(hz>=15 && hz<=120)?1000000000L/hz:0;
        if (!step) last=-1;
    }
    if (!step) return;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    long long now=ts.tv_sec*1000000000LL+ts.tv_nsec;
    long long delay=last+step-now;
    if (delay>0) {
        struct timespec next={ (last+step)/1000000000LL, (last+step)%1000000000LL };
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&next,NULL);
        clock_gettime(CLOCK_MONOTONIC,&ts);
        now=ts.tv_sec*1000000000LL+ts.tv_nsec;
    }
    last=now;
}
static void note(const char *api) {
    static __thread long long prior;
    static __thread unsigned n;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    long long now=ts.tv_sec*1000000000LL+ts.tv_nsec;
    if (!prior) prior=now;
    n++;
    if(now-prior>=1000000000LL) {
        const char* p=getenv("DUAL_SWAP_LOG");
        if(p) {
            FILE* f=fopen(p,"a");
            if(f) {fprintf(f,"%s,%d,%.6f,%u,%.3f\n",api,getpid(),now/1.e9,n,n*1.e9/(now-prior)); fclose(f);}
        }
        prior=now; n=0;
    }
}
void glXSwapBuffers(void *d, unsigned long drawable) {
    static void (*real)(void*,unsigned long);
    if (!real) real=dlsym(RTLD_NEXT,"glXSwapBuffers");
    if (real) {pace();real(d,drawable);note("glx");}
}
unsigned eglSwapBuffers(void *d, void *s) {
    static unsigned (*real)(void*,void*);
    if (!real) real=dlsym(RTLD_NEXT,"eglSwapBuffers");
    if (!real) return 0;
    pace();
    unsigned result=real(d,s);
    if (result) note("egl");
    return result;
}
