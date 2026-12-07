#include "realtime.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sched.h>
#include <string>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/utsname.h>

void setup_realtime(int prio, int cpu) {
  if (prio <= 0) return;
  utsname un;
  uname(&un);
  bool rt_kernel = false;
  {
    std::ifstream f("/sys/kernel/realtime");
    std::string s;
    if (f && std::getline(f, s)) rt_kernel = s == "1";
    else rt_kernel = strstr(un.version, "PREEMPT_RT") != nullptr;
  }
  if (cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    if (sched_setaffinity(0, sizeof set, &set) != 0)
      printf("CPU pin to %d failed: %s\n", cpu, strerror(errno));
  }
  std::string rt;
  sched_param sp{};
  sp.sched_priority = prio;
  if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
    rt = "SCHED_FIFO " + std::to_string(prio);
    rlimit rl;
    if (getrlimit(RLIMIT_MEMLOCK, &rl) == 0 && rl.rlim_cur == RLIM_INFINITY &&
        mlockall(MCL_CURRENT | MCL_FUTURE) == 0)
      rt += ", memory locked";                         // no page faults in the loop
  }
  printf("real-time: %s%s | kernel %s%s\n", rt.empty() ? "NOT allowed -> normal priority" : rt.c_str(),
         cpu >= 0 ? (", CPU " + std::to_string(cpu)).c_str() : "", un.release,
         rt_kernel ? " (PREEMPT_RT)" : " (not RT)");
  if (rt.empty()) printf("  fix: sudo bash setup_ubuntu.sh, then log out and in (check: ulimit -r -> 95)\n");
}
