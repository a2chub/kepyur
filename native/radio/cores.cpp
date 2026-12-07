#include "cores.h"

#if !defined(__EMSCRIPTEN__) && !defined(__APPLE__)
#include <sched.h>
#endif

#include <cstdio>

namespace kp {

#if defined(__EMSCRIPTEN__) || defined(__APPLE__)
// a browser has no affinity calls and no cpufreq, and neither has macOS: every core alike, nothing pinned
int fastest_core(bool *alone) {
  if (alone) *alone = false;
  return -1;
}
bool keep_on_core(int) { return false; }
void any_core() {}
#else
int fastest_core(bool *alone) {
  int best = -1, as_fast = 0;
  long best_khz = -1;
  for (int c = 0; c < CPU_SETSIZE; c++) {
    char path[96];
    std::snprintf(path, sizeof path, "/sys/devices/system/cpu/cpu%d/cpufreq/cpuinfo_max_freq", c);
    FILE *f = std::fopen(path, "r");
    if (!f) continue;
    long khz = 0;
    if (std::fscanf(f, "%ld", &khz) == 1) {
      if (khz > best_khz) best_khz = khz, best = c, as_fast = 0;
      as_fast += khz == best_khz;
    }
    std::fclose(f);
  }
  if (alone) *alone = as_fast == 1;
  return best;
}

bool keep_on_core(int cpu) {
  if (cpu < 0) return false;
  cpu_set_t now;
  if (sched_getaffinity(0, sizeof now, &now) == 0 && CPU_COUNT(&now) == 1 && CPU_ISSET(cpu, &now)) return false;
  cpu_set_t want;
  CPU_ZERO(&want);
  CPU_SET(cpu, &want);
  return sched_setaffinity(0, sizeof want, &want) == 0;
}

void any_core() {
  cpu_set_t all;
  CPU_ZERO(&all);
  for (int c = 0; c < CPU_SETSIZE; c++) CPU_SET(c, &all);
  sched_setaffinity(0, sizeof all, &all);
}
#endif

}  // namespace kp
