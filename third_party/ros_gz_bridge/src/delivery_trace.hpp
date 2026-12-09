#pragma once
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
namespace delivery {
struct Row { uint64_t seq, ns, tid, code, cpu_ns; };
struct Recorder {
  Row *rows=nullptr;
  std::atomic<unsigned> next{0};
  Recorder() {
    const char *dir=getenv("BRIDGE_TRACE_DIR");
    if (!dir) return;
    char path[4096];
    snprintf(path,sizeof(path),"%s/bridge-%d.bin",dir,getpid());
    int fd=open(path,O_CREAT|O_EXCL|O_RDWR,0600);
    if(fd<0) return;
    if(ftruncate(fd,65536*sizeof(Row))==0) {
      auto *p=mmap(nullptr,65536*sizeof(Row),PROT_READ|PROT_WRITE,MAP_SHARED|MAP_POPULATE,fd,0);
      if(p!=MAP_FAILED) rows=static_cast<Row*>(p);
    }
    close(fd);
    char boot[64]="unknown";
    if(auto *f=fopen("/proc/sys/kernel/random/boot_id","r")) { if(!fgets(boot,sizeof(boot),f)) boot[0]=0; fclose(f); }
    fprintf(stderr,"bridge_trace pid=%d topic=/cmd_vel geometry_msgs/msg/Twist -> /model/robot_aplus/cmd_vel gz.msgs.Twist clock=CLOCK_MONOTONIC boot=%s",getpid(),boot);
  }
  void mark(unsigned code) {
    if(!rows) return;
    unsigned i=next.fetch_add(1,std::memory_order_relaxed);
    if(i>=65536) return;
    timespec ts; clock_gettime(CLOCK_MONOTONIC,&ts);
    rows[i].ns=uint64_t(ts.tv_sec)*1000000000+ts.tv_nsec;
    timespec cpu; clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu);
    rows[i].cpu_ns=uint64_t(cpu.tv_sec)*1000000000+cpu.tv_nsec;
    rows[i].tid=syscall(SYS_gettid); rows[i].code=code;
    __atomic_store_n(&rows[i].seq,i+1,__ATOMIC_RELEASE);
  }
};
inline void mark(unsigned code) { static Recorder rec; rec.mark(code); }
}
