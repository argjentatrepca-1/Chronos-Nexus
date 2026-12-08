// Chronos Nexus - command line driver: run | bench | test-less entry (tests live in tests/tests.cpp)
#include "planner.hpp"
#include "loader.hpp"
#include "output.hpp"
#ifdef CHRONOS_DEBUG_SIG
#include <execinfo.h>
#include <signal.h>
static void dumpStack(int) { void* b[64]; int n = backtrace(b, 64); backtrace_symbols_fd(b, n, 2); }
#endif

struct RunOut { SimStats S; ll nodes = 0, cands = 0, states = 0; double schedRed = 0, flowRed = 0, routeRed = 0, infraRed = 0, genMs = 0; string metaS, metaF, metaI;
  double objG = 0, objGA = 0, objLS = 0, objFinal = 0; int N = 0, E = 0, M = 0, ships = 0; int predicted = 0, flowMissions = 0; };

static BudgetGuard cliBudget(const Config& c) {
  const double reserveMs = min(450.0, c.budgetMs * 0.20);
  return BudgetGuard((c.budgetMs - reserveMs) / 1000.0, c.memMB);
}

static RunOut runWorld(World& W, const GenCfg& g, Config c, double genMs, bool dump = false,
                       const string& out = "", const BudgetGuard* guard = nullptr, double started = 0) {
  RunOut R; R.genMs = genMs; R.N = (int)W.pl.size(); R.E = W.g.routes(); R.M = g.M; R.ships = (int)W.ships.size();
  Planner P(W, c); P.run(guard, started);
  R.S = P.S; R.nodes = CT.nodesExplored; R.cands = CT.candidatesEvaluated; R.states = CT.statesExplored;
  R.schedRed = P.schedReduction; R.flowRed = P.flowReduction; R.routeRed = P.routeReduction; R.infraRed = P.infraReduction;
  R.metaS = P.metaSched; R.metaF = P.metaFlow; R.metaI = P.metaInfra; R.objG = P.objGreedy; R.objGA = P.objGA; R.objLS = P.objLS; R.objFinal = P.objFinal;
  R.predicted = P.S.predictedShortages; R.flowMissions = P.S.flowMissions;
  if (dump) dumpPlan(out, W, P);
  if (guard) {
    const double computeLimit = max(1.0, P.B() / 1000.0);
    const double priorCompute = min(1.0, R.S.computeSec / computeLimit);
    R.S.totalMs = nowMs() - started;
    R.S.computeSec = R.S.totalMs / 1000.0;
    R.S.peakMB = max(R.S.peakMB, peakMemMB());
    R.S.score -= c.sw.scale * c.sw.comp *
        (min(1.0, R.S.computeSec / computeLimit) - priorCompute);
    R.S.compT = min(1.0, R.S.totalMs / P.B());
    R.S.compM = min(1.0, R.S.peakMB / (c.memMB > 0 ? c.memMB : 1024.0));
    R.S.compScore = c.sw.scale * (c.sw.alpha * R.S.compQ - c.sw.beta * R.S.compT -
                                 c.sw.gamma * R.S.compM - c.sw.delta * R.S.compR);
  }
  return R;
}
static RunOut runOne(const GenCfg& g, Config c, bool dump = false, const string& out = "",
                     bool zeroInfrastructureBudget = false) {
  const double started = nowMs();
  const BudgetGuard guard = cliBudget(c);
  World W;
  // Generation is synchronous. The planner receives the original deadline and RSS limit.
  W.generate(g, c.seed, &guard);
  if (zeroInfrastructureBudget) {
    W.budgetAbs = 0;
    W.budgetFrac = 0;
  }
  return runWorld(W, g, c, nowMs() - started, dump, out, &guard, started);
}

static void printReport(const GenCfg& g, const Config& c, const RunOut& R) {
  const SimStats& S = R.S;
  printf("\n================ CHRONOS NEXUS REPORT (%s, seed %llu) ================\n", g.name.c_str(), c.seed);
  printf("Galaxy: %d planets, %d routes, %d given missions, %d spacecraft, dataset generated in %.0f ms\n", R.N, R.E, R.M, R.ships, R.genMs);
  printf("Meta-optimizer choices: routing=%s | allocation=%s | scheduling=%s | infrastructure=%s | re-planning=%s\n", c.alt ? "A*+ALT" : "Dijkstra", R.metaF.c_str(), R.metaS.c_str(), R.metaI.c_str(), c.incremental ? "incremental" : "full");
  printf("\n-- Civilization score --\n");
  printf("Total civilization score        : %.1f / 1000\n", S.score);
  printf("Competition score               : %.2f (Q %.4f | T %.4f | M %.4f | R %.4f)\n",
         S.compScore, S.compQ, S.compT, S.compM, S.compR);
  printf("  survival %.4f | resource security %.4f | economic %.3f | science %.3f | territory %.3f | mission success %.4f\n", S.survival, S.resSecurity, S.econ, S.sci, S.terr, S.missionScore);
  printf("Population survival rate        : %.2f %%\n", 100 * S.survival);
  printf("\n-- Operations --\n");
  printf("Resources delivered             : %.0f units\n", S.delivered);
  printf("Resource shortages              : %.0f units (%.3f %% of consumption)\n", S.shortageUnits, 100 * S.shortageUnits / max(1.0, S.consumedUnits));
  printf("Resource waste                  : %.0f units (%.3f %% of production)\n", S.wasteUnits, 100 * S.wasteUnits / max(1.0, S.producedUnits));
  printf("Missions (non-cancelled)        : %d | on time %d | late %d | lost/failed %d | unserved(delayed) %d | unfinished %d | cancelled by re-plan %d\n", S.totalMissions, S.completedOnTime, S.completedLate, S.failedLost, S.unserved, S.unfinished, S.cancelled);
  printf("Completed missions              : %d | Failed missions (lost+late+unserved): %d\n", S.completedOnTime + S.completedLate, S.failedLost + S.completedLate + S.unserved);
  printf("Total distance / fuel / cost    : %.0f / %.0f / %.0f | total risk (sum of route risk) %.1f\n", S.distance, S.fuel, S.transportCost, S.risk);
  printf("Predicted shortages (t=0)       : %d (%.0f units) -> %d proactive flow missions; %d facilities built (value %.0f, cost %.0f)\n", S.predictedShortages, S.predictedShortageUnits, S.flowMissions, S.facBuilt, S.facValue, S.facCost);
  printf("\n-- Search effort --\n");
  printf("Graph nodes explored            : %lld\n", R.nodes);
  printf("Candidate solutions evaluated   : %lld\n", R.cands);
  printf("States explored                 : %lld\n", R.states);
  printf("Search-space reduction          : routing(A* vs Dijkstra) %.1f %% | scheduling(K-candidates, log-space) %.1f %% | allocation(terminal arcs) %.2f %% | infrastructure %.2f %%\n", R.routeRed, R.schedRed, R.flowRed, R.infraRed);
  printf("Scheduler objective             : greedy %.0f -> GA %.0f -> local search %.0f (surrogate) -> exact after repair %.0f\n", R.objG, R.objGA, R.objLS, R.objFinal);
  printf("\n-- Dynamic re-planning --\n");
  printf("Dynamic events handled          : %d | average re-planning time %.3f ms | total re-planning %.1f ms\n", S.events, S.events ? S.replanMs / S.events : 0.0, S.replanMs);
  printf("Decisions invalidated/recomputed: %d | decisions kept unchanged (cumulative): %d | deviation-triggered moves: %d\n", S.invalidated, S.unchanged, S.devReplans);
  printf("\n-- Resources --\n");
  printf("Initial planning time           : %.0f ms (routing %.0f | allocation %.0f | scheduling %.0f | infrastructure %.0f)\n", S.planMs, S.routeMs, S.flowMs, S.schedMs, S.infraMs);
  printf("Total execution time            : %.0f ms | peak memory %.1f MB (RSS)\n", S.totalMs, S.peakMB);
  if (c.budgetMs > 0 || c.memMB > 0)
    printf("Budget                          : time %s (used %.0f ms) | memory %s | degradations: greedy-allocation fallbacks %d, ships left unverified %d, lazy commits %d, memory guards %d%s\n",
      c.budgetMs > 0 ? (to_string((int)c.budgetMs) + " ms").c_str() : "unlimited", S.totalMs, c.memMB > 0 ? (to_string((int)c.memMB) + " MB").c_str() : "unlimited", S.greedyFlowFallbacks, S.unverifiedShips, S.lazyCommits, S.memGuards,
      S.timeStopped ? (" | SIMULATION STOPPED at t=" + to_string((int)S.stoppedAt) + " h (budget exhausted)").c_str() : "");
}

static Config parse(int argc, char** argv, int from, GenCfg* g,
                    string& out, bool& zeroInfrastructureBudget) {
  Config c;
  for (int i = from; i < argc; ++i) {
    const string flag = argv[i];
    const auto value = [&]() -> string {
      if (i + 1 >= argc || string_view(argv[i + 1]).substr(0, 2) == "--")
        throw invalid_argument("missing value for " + flag);
      return argv[++i];
    };
    const auto number = [&]() {
      const string arg = value();
      size_t end = 0;
      const double n = stod(arg, &end);
      if (end != arg.size() || !isfinite(n)) throw invalid_argument("invalid value for " + flag);
      return n;
    };
    const auto nonnegative = [&]() {
      const double n = number();
      if (n < 0) throw invalid_argument("negative value for " + flag);
      return n;
    };
    const auto integer = [&](ull lo, ull hi) {
      const string arg = value();
      size_t end = 0;
      if (arg.empty() || arg.front() < '0' || arg.front() > '9')
        throw invalid_argument("invalid value for " + flag);
      const ull n = stoull(arg, &end);
      if (end != arg.size() || n < lo || n > hi) throw invalid_argument("invalid value for " + flag);
      return n;
    };
    const auto choice = [&](initializer_list<string_view> options) {
      const string selected = value();
      if (find(options.begin(), options.end(), string_view(selected)) == options.end())
        throw invalid_argument("invalid value for " + flag + ": " + selected);
      return selected;
    };

    if (flag == "--seed") c.seed = integer(0, ULLONG_MAX);
    else if (flag == "--budget") {
      c.budgetMs = nonnegative();
      zeroInfrastructureBudget = c.budgetMs == 0;
    } else if (flag == "--mem-mb") c.memMB = nonnegative();
    else if (flag == "--horizon") c.horizon = nonnegative();
    else if (flag == "--K") c.K = (int)integer(1, SCHAR_MAX + 1);
    else if (flag == "--events" && g) g->events = (int)integer(0, INT_MAX);
    else if (flag == "--sched") c.sched = choice({"greedy", "ls", "ga", "hybrid", "random"});
    else if (flag == "--flow") c.flowAlg = choice({"auto", "ssp", "greedy"});
    else if (flag == "--infra") c.infraAlg = choice({"auto", "dp", "core", "bb", "greedy"});
    else if (flag == "--out") out = value();
    else if (flag == "--alpha" || flag == "--beta" || flag == "--gamma" || flag == "--delta")
      c.sw.set(flag.substr(2), number());
    else if (flag == "--no-alt") c.alt = false;
    else if (flag == "--full-replan") c.incremental = false;
    else if (flag == "--no-meta") c.meta = false;
    else if (flag == "--no-sim") c.simulate = false;
    else if (flag == "--verbose") c.verbose = true;
    else throw invalid_argument("unknown flag: " + flag);
  }
  return c;
}

static void printUsage(FILE* stream) {
  fputs(
      "Usage: chronos run [tiny|small|medium|large|extreme] [flags]\n"
      "       chronos load <dir> [flags]\n"
      "       chronos export [preset] [dir] [flags]\n"
      "       chronos gen [preset]\n"
      "       chronos bench [routing|pareto|flow|knap|sched|replan|scale|extreme|all]\n"
      "       chronos --help\n"
      "Flags: --seed n --budget ms --mem-mb MB --horizon hours --events n --K n\n"
      "       --sched greedy|ls|ga|hybrid|random --flow auto|ssp|greedy\n"
      "       --infra auto|dp|core|bb|greedy --out dir\n"
      "       --alpha n --beta n --gamma n --delta n\n"
      "       --no-alt --full-replan --no-meta --no-sim --verbose\n"
      "       --budget 0 selects zero facilities and leaves wall time unlimited.\n", stream);
}

// ---------------------------------------------------------------- experiments
static void benchRouting(const vector<string>& sizes) {
  printf("\n### E1. Route planning: Dijkstra vs A*+ALT (200 random queries, balanced profile)\n\n");
  printf("| dataset | nodes | arcs | ALT build (ms) | Dijkstra nodes/query | A*+ALT nodes/query | node reduction | Dijkstra ms/query | A*+ALT ms/query | speed-up | cost mismatches |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
  for (auto& nm : sizes) {
    GenCfg g = presetCfg(nm); World W; W.generate(g, 1); Router rt(W.g); Rng R(5); int Q = 200; vector<pair<int, int>> qs;
    for (int i = 0; i < Q; i++) { int o = R.i(0, g.N - 1); qs.push_back({o, W.nearestOther(o, W.spacing * R.u(10, 60), R)}); }
    double t0 = nowMs(); rt.buildALT(P_BALANCED); double build = nowMs() - t0;
    ll nd = 0, na = 0; double td = 0, ta = 0; int mism = 0;
    for (auto& q : qs) { RouteReq r; r.s = q.first; r.t = q.second; r.prof = P_BALANCED;
      ll c0 = CT.nodesExplored; double s0 = nowMs(); PathInfo a = rt.dijkstra(r); td += nowMs() - s0; nd += CT.nodesExplored - c0;
      c0 = CT.nodesExplored; s0 = nowMs(); PathInfo b = rt.route(r); ta += nowMs() - s0; na += CT.nodesExplored - c0;
      if (a.ok != b.ok || (a.ok && fabs(a.cost - b.cost) > 1e-3 * max(1.0, a.cost))) mism++; }
    printf("| %s | %d | %zu | %.0f | %.0f | %.0f | %.1f %% | %.3f | %.3f | %.1fx | %d |\n", nm.c_str(), g.N, W.g.A.size(), build, (double)nd / Q, (double)na / Q, 100.0 * (1 - (double)na / nd), td / Q, ta / Q, td / ta, mism);
    fflush(stdout);
  }
}
static void benchPareto() {
  printf("\n### E2. Multi-objective routing: Pareto front vs scalarised profiles (small dataset)\n\n");
  GenCfg g = presetCfg("small"); World W; W.generate(g, 3); Router rt(W.g); Rng R(8);
  printf("| query | profile | time (h) | fuel | risk sum | path reliability | hops |\n|---|---|---|---|---|---|---|\n");
  int shown = 0;
  for (int tries = 0; tries < 50 && shown < 3; tries++) {
    int o = R.i(0, g.N - 1), d = W.nearestOther(o, W.spacing * R.u(8, 14), R); CT.reset(); auto fr = rt.pareto(o, d, 6);
    if (fr.size() < 3) continue; shown++; ll lab = CT.statesExplored, pr = CT.pruned;
    for (int p : {P_CARGO, P_URGENT, P_SAFE}) { RouteReq r; r.s = o; r.t = d; r.prof = p; PathInfo a = rt.route(r); static const char* nm[] = {"cargo", "urgent", "balanced", "safe"};
      printf("| %d->%d | %s | %.1f | %.1f | %.3f | %.3f | %zu |\n", o, d, nm[p], a.tmean, a.fuel, a.risk, a.rel, a.arcs.size()); }
    for (size_t i = 0; i < fr.size(); i++) printf("| %d->%d | pareto #%zu (labels %lld, pruned %lld) | %.1f | %.1f | %.3f | %.3f | %zu |\n", o, d, i + 1, lab, pr, fr[i].tmean, fr[i].fuel, fr[i].risk, fr[i].rel, fr[i].arcs.size());
  }
}
static void benchFlow(const vector<string>& sizes) {
  printf("\n### E3. Resource allocation: exact full-graph min-cost flow vs terminal-reduced SSP vs greedy (all 7 resources summed)\n\n");
  printf("| dataset | terminals (sup/dem) | arcs full graph | arcs reduced | full-graph cost | full ms | reduced SSP cost | reduced ms | greedy cost | greedy ms | SSP gap vs full | greedy gap vs full |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  for (auto& nm : sizes) {
    GenCfg g = presetCfg(nm); World W; W.generate(g, 1); Config c; Planner P(W, c);
    double full = 0, fullMs = 0, red = 0, redMs = 0, gr = 0, grMs = 0; ll fa = 0, ra = 0, ns = 0, nd = 0; bool didFull = g.N <= 2000;
    for (int p = 0; p < g.N; p++) W.settle(p, 0);
    for (int r = 0; r < NRES; r++) {
      vector<array<double, 4>> sups, dems;
      for (int p = 0; p < g.N; p++) { auto f = P.forecast(p, r, 0); if (f.need > 0) dems.push_back({(double)p, (double)f.need, f.pen, f.deadline}); else if (f.surplus > 0) sups.push_back({(double)p, (double)f.surplus, 0, 0}); }
      ns += sups.size(); nd += dems.size(); FlowParams fp;
      if (didFull) { auto R = fullGraphTransship(W.g, sups, dems, fp); full += R.cost; fullMs += R.ms; fa += R.arcs; }
      for (int mode = 0; mode < 2; mode++) {
        Router rt(W.g); double t0 = nowMs(); ResourceFlow F(r, W.g, rt, fp); F.build(sups, dems); if (mode == 0) F.solve(); else F.solveGreedy(); double ms = nowMs() - t0;
        if (mode == 0) { red += F.totalCost(); redMs += ms; ra += (ll)F.arcs.size(); } else { gr += F.totalCost(); grMs += ms; }
      }
    }
    printf("| %s | %lld/%lld | %s | %lld | %s | %s | %.0f | %.0f | %.0f | %.0f | %s | %.2f %% |\n", nm.c_str(), ns, nd, didFull ? to_string(fa).c_str() : "-", ra,
      didFull ? to_string((ll)full).c_str() : "-", didFull ? to_string((ll)fullMs).c_str() : "-", red, redMs, gr, grMs, didFull ? (to_string(100 * (red - full) / full).substr(0, 5) + " %").c_str() : "-", 100 * (gr - red) / max(1.0, red));
    fflush(stdout);
  }
}
static void benchKnap() {
  printf("\n### E4. Infrastructure selection: knapsack algorithms (budget = 4 %% of total cost)\n\n");
  printf("| n items | algorithm | value | gap vs best | time (ms) | states | search-space reduction |\n|---|---|---|---|---|---|---|\n");
  Rng R(11);
  for (int n : {25, 40, 200, 2000, 20000, 200000}) {
    vector<KItem> it(n); ll tot = 0; for (int i = 0; i < n; i++) { ll c = R.i(50, 1000); double v = c * R.u(0.7, 1.3) + R.u(0, 60); it[i] = {i, c, v}; tot += c; }
    ll B = (ll)(0.04 * tot) + 1; ll gran = max<ll>(1, (B + 19999) / 20000); vector<KRes> rs;
    rs.push_back(ksGreedy(it, B));
    if (n <= 40) rs.push_back(ksBB(it, B, 20000000));
    if ((double)n * (B / gran + 1) <= 6e8) rs.push_back(ksDP(it, B, gran));
    if (n >= 200) rs.push_back(ksCore(it, B, 2000, gran));
    if (n >= 200 && n <= 20000) rs.push_back(ksBB(it, B, 3000000));
    double best = 0; for (auto& r : rs) best = max(best, r.val);
    for (auto& r : rs) printf("| %d | %s | %.0f | %.3f %% | %.1f | %.3g | %.2f %% |\n", n, r.alg.c_str(), r.val, 100 * (best - r.val) / best, r.ms, r.states, r.naive > 0 ? 100 * (1 - r.states / r.naive) : 0.0);
    fflush(stdout);
  }
}
static void benchSched(const string& nm) {
  printf("\n### E5. Mission scheduling pipeline ablation (%s dataset, full simulation)\n\n", nm.c_str());
  printf("| pipeline | exact plan objective | surrogate greedy -> GA -> LS | on-time | late | lost | unserved | mission success | score | sched ms | total ms | candidates evaluated |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  GenCfg g = presetCfg(nm);
  for (string alg : {"random", "greedy", "ls", "ga", "hybrid"}) {
    Config c; c.sched = alg; c.meta = false; c.budgetMs = 120000; RunOut R = runOne(g, c);
    printf("| %s | %.0f | %.0f -> %.0f -> %.0f | %d | %d | %d | %d | %.4f | %.1f | %.0f | %.0f | %lld |\n", alg.c_str(), R.objFinal, R.objG, R.objGA, R.objLS, R.S.completedOnTime, R.S.completedLate, R.S.failedLost, R.S.unserved, R.S.missionScore, R.S.score, R.S.schedMs, R.S.totalMs, R.cands);
    fflush(stdout);
  }
}
static void benchReplan(const string& nm) {
  printf("\n### E6. Dynamic re-planning: incremental vs full re-plan (%s dataset, %d events)\n\n", nm.c_str(), presetCfg(nm).events);
  printf("| strategy | events | avg re-plan ms | max-event ms | total re-plan ms | invalidated | unchanged (cum.) | on-time | mission success | survival | score |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
  GenCfg g = presetCfg(nm);
  for (int inc = 1; inc >= 0; inc--) {
    Config c; c.incremental = inc; c.budgetMs = 120000; RunOut R = runOne(g, c);
    printf("| %s | %d | %.3f | - | %.1f | %d | %d | %d | %.4f | %.4f | %.1f |\n", inc ? "incremental (dependency index + MCMF repair)" : "full re-plan after each event", R.S.events, R.S.events ? R.S.replanMs / R.S.events : 0.0, R.S.replanMs, R.S.invalidated, R.S.unchanged, R.S.completedOnTime, R.S.missionScore, R.S.survival, R.S.score);
    fflush(stdout);
  }
}
static void benchScale(const vector<string>& sizes, bool alt) {
  printf("\n### E7. End-to-end scalability (%s)\n\n", alt ? "A*+ALT, incremental, meta-optimizer" : "baseline: plain Dijkstra");
  printf("| dataset | planets | routes | missions (given/total) | ships | plan ms | total ms | peak MB | nodes explored | states | score | survival | mission success | events | avg re-plan ms |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  for (auto& nm : sizes) {
    GenCfg g = presetCfg(nm); Config c; c.alt = alt; c.budgetMs = g.N >= 100000 ? 900000 : 300000; RunOut R = runOne(g, c);
    printf("| %s | %d | %d | %d/%d | %d | %.0f | %.0f | %.0f | %lld | %lld | %.1f | %.4f | %.4f | %d | %.3f |\n", nm.c_str(), R.N, R.E, R.M, R.S.totalMissions, R.ships, R.S.planMs, R.S.totalMs, R.S.peakMB, R.nodes, R.states, R.S.score, R.S.survival, R.S.missionScore, R.S.events, R.S.events ? R.S.replanMs / R.S.events : 0.0);
    fflush(stdout);
  }
}

int main(int argc, char** argv) {
#ifdef CHRONOS_DEBUG_SIG
  signal(SIGUSR1, dumpStack);
#endif
  if (argc < 2) {
    printUsage(stderr);
    return 1;
  }
  const string cmd = argv[1];
  if ((cmd == "--help" && argc == 2) ||
      (argc == 3 && string_view(argv[2]) == "--help" &&
       (cmd == "run" || cmd == "load" || cmd == "export" || cmd == "gen" || cmd == "bench"))) {
    printUsage(stdout);
    return 0;
  }

  try {
    string out;
    bool zeroInfrastructureBudget = false;
    if (cmd == "run" || cmd == "export" || cmd == "gen") {
      int next = 2;
      const auto positional = [&]() { return next < argc && argv[next][0] != '-'; };
      GenCfg g = presetCfg(positional() ? argv[next++] : "small");
      if (cmd == "gen") {
        if (next != argc) throw invalid_argument("unexpected argument: " + string(argv[next]));
        const double started = nowMs();
        World W;
        W.generate(g, 1);
        printf("%s: %d planets, %d routes (target %d), %zu wormholes, %d ships, %d missions, %d events, %.0f ms, %.0f MB\n", g.name.c_str(), g.N, W.g.routes(), g.E, W.wormRoutes.size(), g.ships, g.M, g.events, nowMs() - started, peakMemMB());
        return 0;
      }
      const string dir = cmd == "export" && positional() ? argv[next++] : "galaxy";
      Config c = parse(argc, argv, next, &g, out, zeroInfrastructureBudget);
      if (cmd == "run") {
        const RunOut result = runOne(g, c, !out.empty(), out, zeroInfrastructureBudget);
        printReport(g, c, result);
        return 0;
      }
      World W;
      W.generate(g, c.seed);
      if (zeroInfrastructureBudget) W.budgetFrac = 0;
      exportWorld(W, dir);
      printf("exported %s to %s\n", g.name.c_str(), dir.c_str());
      return 0;
    }

    if (cmd == "load") {
      if (argc < 3 || argv[2][0] == '-') throw invalid_argument("load requires a directory");
      GenCfg options{};
      Config c = parse(argc, argv, 3, &options, out, zeroInfrastructureBudget);
      const double started = nowMs();
      const BudgetGuard guard = cliBudget(c);
      World W;
      try {
        loadWorld(W, argv[2]);
      } catch (const exception& e) {
        fprintf(stderr, "INPUT ERROR: %s\n", e.what());
        return 2;
      }
      if (zeroInfrastructureBudget) {
        W.budgetAbs = 0;
        W.budgetFrac = 0;
      }
      printf("loaded %s: %zu planets, %d routes, %zu ships, %zu missions, %zu events (horizon %.0f h)\n", argv[2], W.pl.size(), W.g.routes(), W.ships.size(), W.ms.size(), W.ev.size(), W.horizon);
      const RunOut result = runWorld(W, W.cfg, c, nowMs() - started, !out.empty(), out, &guard, started);
      printReport(W.cfg, c, result);
      return 0;
    }

    if (cmd == "bench") {
      if (argc > 3) throw invalid_argument("unexpected argument: " + string(argv[3]));
      const string w = argc == 3 ? argv[2] : "all";
      if (w != "routing" && w != "pareto" && w != "flow" && w != "knap" &&
          w != "sched" && w != "replan" && w != "scale" && w != "extreme" && w != "all")
        throw invalid_argument("unknown benchmark: " + w);
      if (w == "routing" || w == "all") benchRouting({"small", "medium", "large", "extreme"});
      if (w == "pareto" || w == "all") benchPareto();
      if (w == "flow" || w == "all") benchFlow({"small", "medium", "large"});
      if (w == "knap" || w == "all") benchKnap();
      if (w == "sched" || w == "all") { benchSched("small"); benchSched("medium"); }
      if (w == "replan" || w == "all") { benchReplan("small"); benchReplan("medium"); }
      if (w == "scale" || w == "all") { benchScale({"small", "medium", "large"}, true); benchScale({"small", "medium", "large"}, false); }
      if (w == "extreme") benchScale({"extreme"}, true);
      return 0;
    }
    throw invalid_argument("unknown command: " + cmd);
  } catch (const exception& e) {
    fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
}
