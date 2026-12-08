// Unit / property tests for Chronos Nexus. Build: make test
#include "../src/planner.hpp"
#include "../src/loader.hpp"
#include "../src/output.hpp"
#include <chrono>
static int fails = 0, checks = 0;
#define CHECK(c, msg) do { checks++; if (!(c)) { fails++; printf("  FAIL: %s  [%s:%d]\n", msg, __FILE__, __LINE__); } } while (0)

static void testAstarEqualsDijkstra() {
  printf("[test] A*+ALT == Dijkstra, including after dynamic changes\n");
  World W; W.generate(presetCfg("medium"), 7); Router rt(W.g); Rng R(3);
  auto sweep = [&](const char* tag) {
    int bad = 0;
    for (int i = 0; i < 150; i++) {
      RouteReq q; q.s = R.i(0, W.g.n() - 1); q.t = W.nearestOther(q.s, W.spacing * R.u(5, 60), R); q.prof = R.i(0, NPROF - 1);
      PathInfo a = rt.dijkstra(q), b = rt.route(q);
      if (a.ok != b.ok || (a.ok && fabs(a.cost - b.cost) > 1e-6 * max(1.0, a.cost))) bad++;
    }
    printf("  %s: mismatches %d/150\n", tag, bad); CHECK(bad == 0, tag);
  };
  sweep("static graph");
  for (int i = 0; i < 300; i++) W.g.setAvail(R.i(0, W.g.routes() - 1), false);            // removals (costs only up)
  sweep("after 300 route removals");
  for (int i = 0; i < 300; i++) W.g.scaleRoute(R.i(0, W.g.routes() - 1), 1.0, 1.0, 3.0, 0.9);
  sweep("after 300 danger increases");
  for (int i = 0; i < 200; i++) W.g.scaleRoute(R.i(0, W.g.routes() - 1), 0.3, 0.3, 0.2, 1.0);  // cost DEcreases -> ALT must not be used stale
  sweep("after 200 cost decreases (lazy ALT invalidation)");
  for (int i = 0; i < 100; i++) W.g.setAvail(R.i(0, W.g.routes() - 1), true);
  sweep("after route restorations");
}
static void testMCMF() {
  printf("[test] min-cost flow optimality\n");
  Rng R(5); int bad = 0, badBrute = 0;
  for (int it = 0; it < 200; it++) {
    int ns = R.i(2, 3), nd = R.i(2, 3); vector<int> sa(ns), da(nd); vector<vector<int>> cost(ns, vector<int>(nd)); vector<double> pen(nd);
    for (auto& x : sa) x = R.i(0, 3); for (auto& x : da) x = R.i(1, 3); for (auto& r : cost) for (auto& c : r) c = R.i(1, 20); for (auto& p : pen) p = R.i(8, 30);
    MCMF mf; int S = mf.addNode(), T = mf.addNode(); vector<int> sn, dn;
    for (int i = 0; i < ns; i++) { int v = mf.addNode(); sn.push_back(v); mf.addArc(S, v, sa[i], 0); }
    for (int j = 0; j < nd; j++) { int v = mf.addNode(); dn.push_back(v); mf.addArc(v, T, da[j], 0); mf.addArc(S, v, da[j], pen[j]); }
    for (int i = 0; i < ns; i++) for (int j = 0; j < nd; j++) mf.addArc(sn[i], dn[j], 3, cost[i][j]);
    auto r = mf.ssp(S, T);
    // brute force over all integer shipments x[i][j] in 0..3
    double best = 1e18; int cells = ns * nd; vector<int> x(cells, 0);
    function<void(int)> rec = [&](int k) {
      if (k == cells) { vector<int> out(ns, 0), in(nd, 0); double c = 0; for (int i = 0; i < ns; i++) for (int j = 0; j < nd; j++) { out[i] += x[i * nd + j]; in[j] += x[i * nd + j]; c += x[i * nd + j] * cost[i][j]; }
        for (int i = 0; i < ns; i++) if (out[i] > sa[i]) return; for (int j = 0; j < nd; j++) { if (in[j] > da[j]) return; c += (da[j] - in[j]) * pen[j]; } best = min(best, c); return; }
      for (int v = 0; v <= 3; v++) { x[k] = v; rec(k + 1); } };
    rec(0);
    if (fabs(best - r.second) > 1e-6) badBrute++;
    if (mf.cancelCycles() != 0) bad++;
  }
  CHECK(badBrute == 0, "SSP == brute force on 200 tiny transportation problems"); CHECK(bad == 0, "no negative cycle after SSP");
  printf("  brute-force mismatches %d/200, residual negative cycles %d/200\n", badBrute, bad);
}
static void testIncrementalFlowRepair() {
  printf("[test] incremental flow repair == re-solve from scratch on the same network\n");
  World W; W.generate(presetCfg("medium"), 11); Config c; Planner P(W, c); Router& rt = P.rt; int mism = 0, trials = 0, infeasible = 0;
  for (int p = 0; p < W.g.n(); p++) W.settle(p, 0);
  Rng R(9);
  for (int r : {R_FOOD, R_WATER, R_MED, R_ENERGY}) {
    vector<array<double, 4>> sups, dems;
    for (int p = 0; p < W.g.n(); p++) { auto f = P.forecast(p, r, 0); if (f.need > 0) dems.push_back({(double)p, (double)f.need, f.pen, f.deadline}); else if (f.surplus > 0) sups.push_back({(double)p, (double)f.surplus, 0, 0}); }
    FlowParams fp; ResourceFlow F(r, W.g, rt, fp); F.build(sups, dems); F.solve();
    vector<int> used; for (auto& a : F.arcs) if (F.mf.flow(a.id) > 0 && !a.path.empty()) used.push_back(a.path[R.i(0, (int)a.path.size() - 1)]);
    for (int k = 0; k < 6 && !used.empty(); k++) {
      int route = used[R.i(0, (int)used.size() - 1)]; W.g.setAvail(route, false); rt.useALT = true; F.invalidateRoute(route); trials++;
      // fresh optimum on the identical arc set / capacities / costs
      MCMF f2; int S = f2.addNode(), T = f2.addNode(); vector<int> sn(F.sup.size()), dn(F.dem.size()), shortA;
      for (size_t i = 0; i < F.sup.size(); i++) { sn[i] = f2.addNode(); f2.addArc(S, sn[i], F.sup[i].amt + F.mf.flow(F.sup[i].srcArc) * 0, 0); }
      (void)sn;
      // supplier remaining capacity = srcArc residual + flow
      MCMF g2; S = g2.addNode(); T = g2.addNode(); sn.assign(F.sup.size(), 0); dn.assign(F.dem.size(), 0);
      for (size_t i = 0; i < F.sup.size(); i++) { sn[i] = g2.addNode(); g2.addArc(S, sn[i], F.mf.e[F.sup[i].srcArc].cap + F.mf.flow(F.sup[i].srcArc), 0); }
      for (size_t j = 0; j < F.dem.size(); j++) { dn[j] = g2.addNode(); g2.addArc(dn[j], T, F.dem[j].amt, 0); g2.addArc(S, dn[j], F.dem[j].amt, F.dem[j].pen); }
      for (auto& a : F.arcs) g2.addArc(sn[a.s], dn[a.d], F.mf.e[a.id].cap + F.mf.flow(a.id), a.ucost);
      auto res = g2.ssp(S, T);
      double inc = 0; for (auto& a : F.arcs) inc += a.ucost * F.mf.flow(a.id); for (auto& d : F.dem) inc += d.pen * F.mf.flow(d.shortArc);
      if (fabs(inc - res.second) > 1e-6 * max(1.0, res.second)) mism++;
      if (F.mf.cancelCycles() != 0) infeasible++;
    }
  }
  printf("  trials %d, cost mismatches %d, residual negative cycles %d\n", trials, mism, infeasible);
  CHECK(mism == 0, "incremental repair is optimal"); CHECK(infeasible == 0, "no negative cycles after repair");
}
static void testKnapsack() {
  printf("[test] knapsack algorithms\n"); Rng R(21); int bad1 = 0, bad2 = 0, bad3 = 0;
  for (int it = 0; it < 100; it++) {
    int n = R.i(8, 18); vector<KItem> v(n); ll tot = 0; for (int i = 0; i < n; i++) { ll c = R.i(5, 60); v[i] = {i, c, c * R.u(0.5, 1.5)}; tot += c; }
    ll B = tot / 3; double best = 0; for (int m = 0; m < (1 << n); m++) { ll c = 0; double val = 0; for (int i = 0; i < n; i++) if (m >> i & 1) { c += v[i].cost; val += v[i].val; } if (c <= B) best = max(best, val); }
    KRes dp = ksDP(v, B), bb = ksBB(v, B), gr = ksGreedy(v, B), co = ksCore(v, B, 6);
    if (fabs(dp.val - best) > 1e-9) bad1++; if (fabs(bb.val - best) > 1e-9) bad2++; if (gr.val < 0.5 * best - 1e-9 || co.val > best + 1e-9) bad3++;
  }
  CHECK(bad1 == 0, "DP optimal"); CHECK(bad2 == 0, "B&B optimal"); CHECK(bad3 == 0, "greedy >= OPT/2, core feasible");
  printf("  DP wrong %d, B&B wrong %d, greedy/core violations %d (of 100)\n", bad1, bad2, bad3);
}
static void testPareto() {
  printf("[test] Pareto front is mutually non-dominated\n");
  World W; W.generate(presetCfg("small"), 3); Router rt(W.g); Rng R(8); int bad = 0, fronts = 0;
  for (int i = 0; i < 40; i++) { int o = R.i(0, 99), d = W.nearestOther(o, W.spacing * 10, R); auto fr = rt.pareto(o, d, 6); if (fr.empty()) continue; fronts++;
    auto obj = [&](const PathInfo& p) { double r = 0; for (int a : p.arcs) r += W.g.A[a].risk * RISK_SCALE + (1 - W.g.A[a].rel) * UNREL_SCALE; return array<double, 3>{p.tmean, p.fuel, r}; };
    for (size_t a = 0; a < fr.size(); a++) for (size_t b = 0; b < fr.size(); b++) if (a != b) { auto x = obj(fr[a]), y = obj(fr[b]); if (x[0] <= y[0] && x[1] <= y[1] && x[2] <= y[2]) bad++; } }
  printf("  fronts %d, dominated pairs %d\n", fronts, bad); CHECK(bad == 0 && fronts > 10, "pareto non-dominated");
}
static void testPlanInvariants() {
  printf("[test] plan invariants + determinism + dynamic invalidation\n");
  GenCfg g = presetCfg("small"); Config c; c.seed = 5;
  World W1; W1.generate(g, 5); Planner P1(W1, c); P1.run(); World W2; W2.generate(g, 5); Planner P2(W2, c); P2.run();
  CHECK(fabs(P1.S.survival - P2.S.survival) < 1e-12 && fabs(P1.S.delivered - P2.S.delivered) < 1e-6 && P1.S.completedOnTime == P2.S.completedOnTime && P1.S.completedLate == P2.S.completedLate && P1.S.failedLost == P2.S.failedLost, "deterministic outcome for equal seed (score itself includes wall-clock compute penalty)");
  int capViol = 0, capaViol = 0, stockViol = 0;
  for (auto& M : W1.ms) if ((M.status == M_DONE || M.status == M_LATE) && M.ship >= 0) { const Ship& s = W1.ships[M.ship]; if (s.cap < M.amount) capViol++; if ((s.capMask & M.capNeed) != M.capNeed) capaViol++; }
  for (auto& P : W1.pl) for (int r = 0; r < NRES; r++) if (P.stock[r] < -1e-6 || P.stock[r] > P.cap[r] + 1e-3) stockViol++;
  CHECK(capViol == 0, "cargo never exceeds spacecraft capacity"); CHECK(capaViol == 0, "required capabilities satisfied"); CHECK(stockViol == 0, "storage limits respected");
  printf("  capacity violations %d, capability violations %d, storage violations %d\n", capViol, capaViol, stockViol);
  // invalidation: plan only, then kill a used route and make sure no live plan still uses it
  World W3; W3.generate(presetCfg("medium"), 2); Config c3; c3.simulate = false; Planner P3(W3, c3); P3.run();
  Rng R(1); int stale = 0, tested = 0;
  for (int k = 0; k < 20; k++) {
    int m; do { m = R.i(0, (int)W3.ms.size() - 1); } while (W3.ms[m].status != M_PLANNED || W3.ms[m].loadArcs.empty());
    int route = W3.ms[m].loadArcs[W3.ms[m].loadArcs.size() / 2] >> 1; W3.g.setAvail(route, false); P3.onRoutesChanged({route}, 0); tested++;
    for (auto& M : W3.ms) if (M.status == M_PLANNED) { for (int a : M.loadArcs) if (!W3.g.A[a].avail) stale++; for (int a : M.posArcs) if (!W3.g.A[a].avail) stale++; }
  }
  printf("  %d route failures injected, stale plan legs afterwards: %d\n", tested, stale); CHECK(stale == 0, "all invalidated decisions were re-planned");
}
static void testLoaderAndBudget() {
  printf("[test] CSV loader round trip, input validation, budget\n");
  GenCfg g = presetCfg("small"); Config c; c.seed = 4; string dir = "/tmp/chronos_test_gal";
  World W1; W1.generate(g, 4); exportWorld(W1, dir); Planner P1(W1, c); P1.run();
  World W2; loadWorld(W2, dir); Planner P2(W2, c); P2.run();
  CHECK(W2.pl.size() == W1.pl.size() && W2.g.routes() == W1.g.routes() && W2.ships.size() == W1.ships.size() && W2.ev.size() == W1.ev.size(), "loaded galaxy has the same shape");
  CHECK(P1.S.completedOnTime == P2.S.completedOnTime && P1.S.completedLate == P2.S.completedLate && P1.S.failedLost == P2.S.failedLost && fabs(P1.S.delivered - P2.S.delivered) < 1e-6, "generated and loaded galaxy give identical results");
  printf("  round trip: on-time %d vs %d\n", P1.S.completedOnTime, P2.S.completedOnTime);
  auto expectError = [&](const char* file, const char* from, const char* to, const char* needle) {
    string d2 = dir + "_bad"; (void)!system(("rm -rf " + d2 + " && cp -r " + dir + " " + d2).c_str());
    if (file) { string cmd = string("sed -i '2s/") + from + "/" + to + "/' " + d2 + "/" + file; (void)!system(cmd.c_str()); }
    else (void)!system(("rm " + d2 + "/ships.csv").c_str());
    string msg; try { World W; loadWorld(W, d2); } catch (const exception& e) { msg = e.what(); }
    bool ok = msg.find(needle) != string::npos; if (!ok) printf("  got: '%s'\n", msg.c_str()); return ok; };
  CHECK(expectError(nullptr, "", "", "ships.csv"), "missing required file is reported");
  { string d2 = dir + "_bad"; (void)!system(("rm -rf " + d2 + " && cp -r " + dir + " " + d2 + " && sed -i '1s/priority/prio/' " + d2 + "/missions.csv").c_str());
    string msg; try { World W; loadWorld(W, d2); } catch (const exception& e) { msg = e.what(); } CHECK(msg.find("missing required column 'priority'") != string::npos, "missing column is reported"); }
  { string d2 = dir + "_bad"; (void)!system(("rm -rf " + d2 + " && cp -r " + dir + " " + d2 + " && sed -i '2s/,[^,]*,[^,]*$/,xyz,1/' " + d2 + "/routes.csv").c_str());
    string msg; try { World W; loadWorld(W, d2); } catch (const exception& e) { msg = e.what(); } CHECK(msg.find("routes.csv:2") != string::npos, "bad value is reported with file and line"); }
  // budget: a very small budget must not crash, must stop early or degrade, and finishes near the limit
  GenCfg gm = presetCfg("medium"); Config cb; cb.budgetMs = 150; World W3; W3.generate(gm, 1); Planner P3(W3, cb); P3.run();
  printf("  budget 150 ms on medium: total %.0f ms, stopped=%d, unverified ships=%d, lazy commits=%d, greedy-flow fallbacks=%d\n", P3.S.totalMs, (int)P3.S.timeStopped, P3.S.unverifiedShips, P3.S.lazyCommits, P3.S.greedyFlowFallbacks);
  CHECK(P3.S.timeStopped || P3.S.unverifiedShips + P3.S.lazyCommits + P3.S.greedyFlowFallbacks > 0, "tight budget triggers graceful degradation");
  CHECK(P3.S.totalMs < 3000, "tight budget run terminates quickly");
  CHECK(P3.S.survival > 0 && P3.S.survival <= 1, "degraded run still produces a valid result");
}
static void testTransitReroute() {
  printf("[test] in-transit re-routing and retry of unserved missions\n");
  World W; W.generate(presetCfg("medium"), 3); Config c; c.simulate = false; Planner P(W, c); P.run();
  P.Tend = 80; P.simulate();                                   // run to t=80 so that some ships are mid-leg
  int ship = -1, route = -1;
  for (Ship& sh : W.ships) { if (sh.cur < 0) continue; Mission& M = W.ms[sh.cur]; if (M.status != M_RUNNING || M.actArcs.size() < 4) continue;
    double el = P.now_ - M.actStart; size_t k = 0; while (k < M.actArcs.size() && M.actEnd[k] <= el) k++; if (k + 2 >= M.actArcs.size()) continue;
    ship = sh.id; route = M.actArcs[k + 2] >> 1; break; }
  CHECK(ship >= 0, "found a ship in transit with remaining legs");
  if (ship >= 0) {
    int mi = W.ships[ship].cur, tok = W.ms[mi].token; W.g.setAvail(route, false); P.onRoutesChanged({route}, P.now_); P.rerouteTransit({route}, P.now_, false);
    Mission& M = W.ms[mi]; bool still = false; double el = P.now_ - M.actStart; size_t k = 0; while (k < M.actArcs.size() && M.actEnd[k] <= el) k++;
    for (size_t j = k + 1; j < M.actArcs.size(); j++) if ((M.actArcs[j] >> 1) == route) still = true;
    printf("  diverted mission %d: token %d -> %d, reroutes %d, lost in transit %d\n", mi, tok, M.token, P.S.transitReroutes, P.S.transitLost);
    CHECK(P.S.transitReroutes + P.S.transitLost >= 1, "affected in-transit mission was re-routed (or lost when no route remained)");
    CHECK(!still && (M.token != tok), "the diverted path no longer uses the failed route");
    P.Tend = 600; P.simulate();
    CHECK(W.ms[mi].status != M_RUNNING && W.ms[mi].status != M_LOADING, "diverted mission finished instead of hanging");   // index, not the old reference: the mission vector grows
  }
  CHECK(P.S.retriesTried > 0 && P.S.retriesOk > 0, "unserved missions were retried and some placed");
  printf("  retries: tried %d, placed %d\n", P.S.retriesTried, P.S.retriesOk);
}
static void testLayoutsAndWeights() {
  printf("[test] galaxy layouts, score weights, memory-limit parsing\n");
  for (string lay : {"uniform", "clustered", "hub"}) {
    GenCfg g = presetCfg("medium"); g.layout = lay; World W; W.generate(g, 5);
    vector<char> seen(W.g.n(), 0); vector<int> st = {0}; seen[0] = 1; int cnt = 1; while (!st.empty()) { int u = st.back(); st.pop_back(); for (int id : W.g.adj[u]) { int v = W.g.A[id].to; if (!seen[v]) { seen[v] = 1; cnt++; st.push_back(v); } } }
    size_t maxdeg = 0; for (auto& a : W.g.adj) maxdeg = max(maxdeg, a.size());
    printf("  %s: routes %d, connected %d/%d, max degree %zu\n", lay.c_str(), W.g.routes(), cnt, W.g.n(), maxdeg);
    CHECK(W.g.routes() == g.E && cnt == W.g.n(), (lay + " layout is connected and has the requested route count").c_str());
    if (lay == "hub") CHECK(maxdeg > 60, "hub layout produces high-degree hubs");
    Config c; c.simulate = true; Planner P(W, c); P.run(); CHECK(P.S.survival > 0.5 && P.S.completedOnTime > 0, (lay + " layout runs end to end").c_str());
  }
  ScoreW w; w.parse("surv=0.5,miss=0.1;comp=0"); CHECK(fabs(w.surv - 0.5) < 1e-12 && fabs(w.miss - 0.1) < 1e-12 && w.comp == 0, "weights parse");
  bool threw = false; try { ScoreW x; x.parse("nonsense=1"); } catch (const exception&) { threw = true; } CHECK(threw, "unknown weight key is rejected");
  GenCfg g = presetCfg("small"); Config a, b; b.sw.surv = 0.9; World W1, W2; W1.generate(g, 2); W2.generate(g, 2); Planner P1(W1, a), P2(W2, b); P1.run(); P2.run();
  CHECK(fabs(P1.S.score - P2.S.score) > 1.0 && fabs(P1.S.survival - P2.S.survival) < 1e-12, "weights change the score but not the simulated outcome");
}
static int countLines(const string& path) { ifstream in(path); string l; int n = 0; while (getline(in, l)) n++; return n; }
static void testFuelOutputAndScore() {
  printf("[test] fuel constraint, output files, competition score\n");
  // 1) hard fuel invariant: no leg of any executed/planned route needs more fuel than the ship's tank
  GenCfg g = presetCfg("medium"); World W; W.generate(g, 6); Config c; Planner P(W, c); P.run(); int viol = 0, checked = 0;
  for (auto& M : W.ms) if (M.ship >= 0 && (M.status == M_DONE || M.status == M_LATE || M.status == M_PLANNED)) { const Ship& s = W.ships[M.ship];
    for (int a : M.loadArcs) { checked++; if (W.g.A[a].fuel > s.fuelCap + 1e-4) viol++; } for (int a : M.posArcs) { checked++; if (W.g.A[a].fuel > s.fuelCap + 1e-4) viol++; } }
  printf("  arcs checked %d, fuel-tank violations %d\n", checked, viol); CHECK(checked > 1000 && viol == 0, "no leg exceeds the ship's fuel tank");
  // 2) a ship with an empty tank (current_fuel = 0, not yet refuelled) can only take missions that start where it already is
  { World W2; W2.generate(presetCfg("small"), 3); for (auto& s : W2.ships) { s.fuel = 0; s.refueled = false; }
    Config c2; c2.simulate = false; Planner P2(W2, c2); P2.run(); int planned = 0, moving = 0;
    for (auto& s : W2.ships) if (!s.q.empty()) { planned++; if (!W2.ms[s.q.front()].posArcs.empty()) moving++; }
    printf("  empty-tank ships with a plan %d, of which positioning from a different node %d\n", planned, moving); CHECK(planned > 0 && moving == 0, "empty-tank ship never plans a first positioning leg"); }
  // 3) output files
  string dir = "/tmp/chronos_test_out"; (void)!system(("rm -rf " + dir).c_str());
  { World W3; W3.generate(presetCfg("small"), 2); Config c3; Planner P3(W3, c3); P3.run(); dumpPlan(dir, W3, P3);
    const char* files[] = {"missions.csv", "spacecraft_assignments.csv", "resource_allocation.csv", "infrastructure.csv", "predicted_shortages.csv", "replanning_log.csv"};
    for (auto f : files) CHECK(countLines(dir + "/" + f) >= 2, (string("output file written: ") + f).c_str());
    CHECK(countLines(dir + "/replanning_log.csv") == P3.S.events + 1, "one re-planning log row per dynamic event");
    int bad = 0, withRoute = 0; for (auto& M : W3.ms) if (!M.loadArcs.empty()) { withRoute++; string r = routeStr(W3.g, M.loadArcs); if (r.rfind(to_string(M.o) + ">", 0) != 0 || r.size() < to_string(M.d).size() || r.substr(r.size() - to_string(M.d).size() - 1) != ">" + to_string(M.d)) bad++; }
    printf("  missions with stored route %d, malformed routes %d\n", withRoute, bad); CHECK(withRoute > 50 && bad == 0, "route column runs from origin to destination");
    int dep = 0; for (auto& M : W3.ms) if (M.status == M_DONE && M.plannedStart > 0) dep++; CHECK(dep > 20, "departure times recorded"); }
  // 4) competition score: monotone in its coefficients, memory term active
  { World W4; W4.generate(presetCfg("small"), 2); Config c4; c4.sw.gamma = 0.5; Planner P4(W4, c4); P4.run(); World W5; W5.generate(presetCfg("small"), 2); Config c5; c5.sw.gamma = 0; Planner P5(W5, c5); P5.run();
    printf("  competition score gamma=0.5: %.1f, gamma=0: %.1f (M term %.4f)\n", P4.S.compScore, P5.S.compScore, P4.S.compM); CHECK(P4.S.compM > 0 && P5.S.compScore > P4.S.compScore, "memory term lowers the competition score"); }
}
static double wallSec() { using namespace std::chrono; return duration<double>(steady_clock::now().time_since_epoch()).count(); }
static void test_budget_enforcement() {
  printf("[test] BudgetGuard: tight 2.0 s budget on a large graph\n");
  // Config::budgetMs (--budget, ms) and Config::memMB (--mem-mb) are the BudgetGuard fields parsed by main.cpp.
  GenCfg g = presetCfg("extreme"); World W; W.generate(g, 1);
  Config c; c.budgetMs = 2000.0; c.memMB = 600.0;
  Planner P(W, c);
  double t0 = wallSec(); P.run(); double elapsed = wallSec() - t0;
  int scheduled = 0, capViol = 0, capaViol = 0;
  for (auto& M : W.ms) if (M.ship >= 0 && (M.status == M_PLANNED || M.status == M_RUNNING || M.status == M_DONE || M.status == M_LATE)) {
    scheduled++; const Ship& s = W.ships[M.ship]; if (s.cap < M.amount) capViol++; if ((s.capMask & M.capNeed) != M.capNeed) capaViol++; }
  printf("  elapsed %.3f s (limit 2.2 s), stopped=%d, unverified ships=%d, lazy commits=%d, greedy-flow fallbacks=%d, scheduled missions %d\n",
         elapsed, (int)P.S.timeStopped, P.S.unverifiedShips, P.S.lazyCommits, P.S.greedyFlowFallbacks, scheduled);
  CHECK(elapsed <= 2.2, "run on the extreme graph finishes within budget + 10% slack (elapsed <= 2.2 s)");
  CHECK(scheduled > 0, "budgeted run still produces a non-empty schedule");
  CHECK(capViol == 0 && capaViol == 0, "degraded schedule respects capacity and capability constraints");
  CHECK(P.S.survival > 0 && P.S.survival <= 1, "degraded run reports a valid result");
  CHECK(P.S.timeStopped || P.S.unverifiedShips + P.S.lazyCommits + P.S.greedyFlowFallbacks > 0, "the 2 s budget actually triggered degradation (landmarks interrupted / greedy warm-start)");
}
static void test_pareto_emergency_selection() {
  printf("[test] emergency Pareto selection: constraint-filtered, not just shortest-time\n");
  // Diamond 0 -> {1, 2} -> 3.  Via 1: ultra fast (2 x 5 = 10) but very risky.  Via 2: slower (2 x 7 = 14), low risk.
  World W; for (int i = 0; i < 4; i++) W.g.addNode((float)i, 0.0f);
  auto mk = [](float t, float f, float risk, float rel) { Arc a{}; a.dist = t; a.time = t; a.tlo = t; a.thi = t; a.fuel = f; a.risk = risk; a.cap = 1e9f; a.rel = rel; return a; };   // tlo = thi = time -> PERT mean == time
  W.g.addRoute(0, 1, mk(5.0f, 1.0f, 0.90f, 0.60f)); W.g.addRoute(1, 3, mk(5.0f, 1.0f, 0.90f, 0.60f));
  W.g.addRoute(0, 2, mk(7.0f, 1.0f, 0.05f, 0.99f)); W.g.addRoute(2, 3, mk(7.0f, 1.0f, 0.05f, 0.99f));
  Config c; c.simulate = false; Planner P(W, c); Router& rt = P.rt;
  auto viaNode = [&](const PathInfo& p, int v) { for (int a : p.arcs) if (W.g.A[a].to == v) return true; return false; };
  auto riskOf = [&](const PathInfo& p) { double r = 0; for (int a : p.arcs) r += W.g.A[a].risk * RISK_SCALE + (1 - W.g.A[a].rel) * UNREL_SCALE; return r; };
  auto pick = [&](double deadline, PathInfo& out) { auto f = rt.pareto(0, 3, 6); Planner::ParetoPick pk = P.pickParetoRoute(f, 0.0, deadline, 1e9, 5); if (pk.idx < 0 || pk.fallback) return false; out = pk.path; return true; };
  auto fr = rt.pareto(0, 3, 6);
  CHECK(fr.size() == 2, "front holds exactly the two non-dominated paths");
  const PathInfo* fastest = nullptr; for (auto& p : fr) if (!fastest || p.tmean < fastest->tmean) fastest = &p;
  PathInfo sel;
  // deadline 16: both paths meet it -> must choose the low-risk path, not the shortest-time one
  bool ok = pick(16.0, sel);
  CHECK(ok && !sel.arcs.empty(), "emergency handler returns a path when the deadline is attainable");
  if (ok && fastest) {
    printf("  deadline 16: picked tmean %.1f risk %.2f (fastest: tmean %.1f risk %.2f)\n", sel.tmean, riskOf(sel), fastest->tmean, riskOf(*fastest));
    CHECK(sel.tmean <= 16.0, "selected path beats the deadline");
    CHECK(viaNode(sel, 2) && !viaNode(sel, 1), "picks the low-risk path through node 2");
    CHECK(riskOf(sel) < riskOf(*fastest) && sel.tmean > fastest->tmean, "chosen path is safer and slower than the shortest-time path");
  }
  // deadline 12: only the risky path is fast enough -> constraint filter must leave only that one
  PathInfo tight; bool ok2 = pick(12.0, tight);
  CHECK(ok2 && viaNode(tight, 1) && tight.tmean <= 12.0, "when only the fast path meets the deadline it is the one chosen");
}
int main() { setvbuf(stdout, nullptr, _IOLBF, 0);
  testAstarEqualsDijkstra(); testMCMF(); testIncrementalFlowRepair(); testKnapsack(); testPareto(); testPlanInvariants(); testLoaderAndBudget(); testTransitReroute(); testLayoutsAndWeights(); testFuelOutputAndScore(); test_budget_enforcement(); test_pareto_emergency_selection();
  printf("\n%d checks, %d failures\n", checks, fails); return fails ? 1 : 0;
}
