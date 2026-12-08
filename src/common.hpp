#pragma once
// Common utilities, constants and global instrumentation counters.
#include <bits/stdc++.h>
#include <filesystem>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>        // link with -lpsapi / psapi.lib
#endif
#if defined(__linux__) || defined(__APPLE__)
#include <sys/resource.h>
#include <unistd.h>
#define CHRONOS_POSIX 1
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_SQRT2
#define M_SQRT2 1.41421356237309504880
#endif
using namespace std;
typedef long long ll;
typedef unsigned long long ull;

constexpr int NRES = 7;
inline const char* RES_NAME[NRES] = {"Food","Water","Energy","Fuel","Medicine","RareMinerals","ConstrMaterials"};
constexpr double RES_IMP[NRES]  = {1.0, 1.0, 0.8, 0.6, 1.3, 0.3, 0.4};
constexpr bool   RES_CRIT[NRES] = {true, true, false, false, true, false, false};
enum { R_FOOD, R_WATER, R_ENERGY, R_FUEL, R_MED, R_MIN, R_MAT };

struct Rng {
  mt19937_64 g;
  explicit Rng(ull s = 1) : g(s) {}
  double u() { return (g() >> 11) * (1.0 / 9007199254740992.0); }
  double u(double a, double b) { return a + (b - a) * u(); }
  int i(int a, int b) { return a + (int)(g() % (ull)(b - a + 1)); }
  bool coin(double p) { return u() < p; }
  double tri(double lo, double mode, double hi) {   // triangular distribution
    double U = u(), F = (mode - lo) / (hi - lo);
    if (U < F) return lo + sqrt(U * (hi - lo) * (mode - lo));
    return hi - sqrt((1 - U) * (hi - lo) * (hi - mode));
  }
};

// Global instrumentation (reset between experiments).
struct Counters {
  ll nodesExplored = 0;      // graph nodes expanded by any shortest-path search
  ll candidatesEvaluated = 0;// candidate solutions evaluated (schedule evals, knapsack nodes, flow paths ...)
  ll statesExplored = 0;     // abstract search states (labels, B&B nodes, DP cells, GA genomes ...)
  double naiveStates = 0;    // size of the un-pruned search space for the same work (for reduction %)
  ll pruned = 0;
  void reset() { *this = Counters(); }
};
inline Counters CT;

inline double nowMs() {
  using namespace std::chrono;
  return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}
// current resident set size in MB (Linux: /proc/self/statm; 0 where unavailable)
inline double currentRssMB() {
#if defined(__linux__)
  FILE* f = fopen("/proc/self/statm", "r"); if (!f) return 0; long a = 0, b = 0; int n = fscanf(f, "%ld %ld", &a, &b); fclose(f);
  return n == 2 ? b * (double)sysconf(_SC_PAGESIZE) / 1048576.0 : 0;
#else
  return 0;
#endif
}
inline double peakMemMB() {
#if defined(CHRONOS_POSIX)
  rusage u; getrusage(RUSAGE_SELF, &u);
#if defined(__APPLE__)
  return u.ru_maxrss / 1048576.0;     // bytes on macOS
#else
  return u.ru_maxrss / 1024.0;        // kilobytes on Linux
#endif
#else
  return 0;                           // not measured on this platform
#endif
}
// hard cap of the address space (POSIX only); returns false if unsupported
inline bool setHardMemoryLimitMB(double mb) {
#if defined(CHRONOS_POSIX) && !defined(__APPLE__)
  rlimit r; r.rlim_cur = r.rlim_max = (rlim_t)(mb * 1048576.0); return setrlimit(RLIMIT_AS, &r) == 0;
#else
  (void)mb; return false;
#endif
}
// Run-wide time/RAM guard. Hot loops call check(++iter): the clock is read only when (iter & 1023) == 0,
// RSS only on every 16th of those reads. Once tripped it stays tripped.
// tick() uses an internal counter shared by ALL loops that use this guard, so short searches (< 1024 expansions each)
// still reach the clock after enough calls in total. Use tick() instead of check(local counter) in anything that can be called many times.
struct BudgetGuard {
  using clock = std::chrono::steady_clock;
  clock::time_point t0 = clock::now();
  double max_seconds = 0;          // <= 0 : unlimited
  double max_memory_mb = 0;        // <= 0 : unlimited
  mutable bool tripped = false;
  mutable unsigned memTick = 0;
  mutable ull ticks = 0;           // BUDGET: global tick counter (see tick())

  BudgetGuard() = default;
  BudgetGuard(double sec, double memMB) : max_seconds(sec), max_memory_mb(memMB) {}

  double elapsed_sec() const { return std::chrono::duration<double>(clock::now() - t0).count(); }
  static double rss_mb() {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc;
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) return pmc.WorkingSetSize / 1048576.0;
    return 0;
#else
    return currentRssMB();         // /proc/self/statm on Linux, 0 elsewhere
#endif
  }
  // hot-loop entry point
  bool check(ull iter) const {
    if (tripped) return true;
    if ((iter & 1023) != 0) return false;
    if (max_seconds > 0 && elapsed_sec() >= max_seconds) return tripped = true;
    if (max_memory_mb > 0 && (memTick++ & 15) == 0 && rss_mb() > max_memory_mb) return tripped = true;
    return false;
  }
  bool tick() const { return check(++ticks); }   // BUDGET: global counter -> clock read every 1024 ticks across ALL loops
  bool expired() const {
    if (tripped) return true;
    if ((max_seconds > 0 && elapsed_sec() >= max_seconds) ||
        (max_memory_mb > 0 && rss_mb() > max_memory_mb)) tripped = true;
    return tripped;
  }
  double remaining_ratio() const { // 1 = untouched, 0 = exhausted
    if (max_seconds <= 0) return 1.0;
    return std::max(0.0, std::min(1.0, 1.0 - elapsed_sec() / max_seconds));
  }
  // same start time and memory cap, but only `frac` of the time budget (e.g. 0.15 for ALT preprocessing)
  BudgetGuard slice(double frac) const { BudgetGuard b = *this; if (max_seconds > 0) b.max_seconds = max_seconds * frac; return b; }
};
inline bool makeDir(const string& path) { std::error_code ec; std::filesystem::create_directories(path, ec); return !ec; }
inline double normCdf(double z) { return 0.5 * erfc(-z / M_SQRT2); }