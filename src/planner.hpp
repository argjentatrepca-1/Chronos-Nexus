#pragma once
// Planner / simulator: ties routing, flow, scheduling, infrastructure, prediction, uncertainty and dynamic re-planning together.
#include "world.hpp"
#include "flow.hpp"
#include "knap.hpp"

struct ScoreW {   // civilization score weights (see README section 2); all configurable
  double surv = 0.30, sec = 0.20, eco = 0.10, sci = 0.05, terr = 0.05, miss = 0.30;     // rewards
  double tc = 0.04, waste = 0.04, fail = 0.06, risk = 0.04, energy = 0.02, comp = 0.05; // penalties
  double scale = 1000;
  double alpha = 1.0, beta = 0.05, gamma = 0.03, delta = 0.04;   // competition score  alpha*Q - beta*T - gamma*M - delta*R  (see README 2)
  bool set(const string& k, double v) {
    if (k == "surv") surv = v; else if (k == "sec") sec = v; else if (k == "eco") eco = v; else if (k == "sci") sci = v; else if (k == "terr") terr = v; else if (k == "miss") miss = v;
    else if (k == "tc") tc = v; else if (k == "waste") waste = v; else if (k == "fail") fail = v; else if (k == "risk") risk = v; else if (k == "energy") energy = v; else if (k == "comp") comp = v; else if (k == "scale") scale = v; else if (k == "alpha") alpha = v; else if (k == "beta") beta = v; else if (k == "gamma") gamma = v; else if (k == "delta") delta = v;
    else return false; return true; }
  // "surv=0.4,miss=0.2,comp=0" (also newlines); throws on unknown keys / bad numbers
  void parse(const string& text) {
    string t = text; for (auto& ch : t) if (ch == '\n' || ch == ';') ch = ','; stringstream ss(t); string item;
    while (getline(ss, item, ',')) { size_t e = item.find('='); if (e == string::npos) { if (item.find_first_not_of(" \t\r") == string::npos) continue; throw runtime_error("weights: expected key=value, got '" + item + "'"); }
      string k = item.substr(0, e), v = item.substr(e + 1); k.erase(0, k.find_first_not_of(" \t\r")); k.erase(k.find_last_not_of(" \t\r") + 1);
      double d; try { size_t p; d = stod(v, &p); } catch (...) { throw runtime_error("weights: bad number in '" + item + "'"); }
      if (!set(k, d)) throw runtime_error("weights: unknown key '" + k + "' (surv sec eco sci terr miss tc waste fail risk energy comp scale alpha beta gamma delta)"); }
  }
};
struct Config {
  ScoreW sw;
  double budgetMs = 0;           // wall-clock budget for the WHOLE run in ms (0 = unlimited; metaheuristic phases then use a 60 s share)
  double memMB = 0;              // soft memory limit in MB (0 = none): caches are dropped and lazy commit is used when ~85 % is reached
  bool alt = true;               // A* with ALT (false => plain Dijkstra baseline)
  bool incremental = true;       // incremental re-planning (false => full re-plan after every event)
  bool meta = true;              // meta-optimizer picks algorithms by size/budget
  string sched = "hybrid";       // greedy | ls | ga | hybrid | random
  string flowAlg = "auto";       // auto | ssp | greedy
  string infraAlg = "auto";      // auto | dp | core | bb | greedy
  int K = 6;                     // candidate ships per mission (search-space reduction)
  int gaPop = 24, gaGens = 400;
  bool verbose = false; ull seed = 1; bool simulate = true; double horizon = 0; bool retryUnserved = true; bool altEta = false;   // ETA surrogate from ALT landmark time-bounds (false: Euclidean distance)
};

struct SimStats {
  int totalMissions = 0, completedOnTime = 0, completedLate = 0, failedLost = 0, unserved = 0, cancelled = 0, unfinished = 0;
  double delivered = 0, shortageUnits = 0, consumedUnits = 0, wasteUnits = 0, producedUnits = 0, predictedShortageUnits = 0;
  int predictedShortages = 0, flowMissions = 0;
  double distance = 0, fuel = 0, transportCost = 0, risk = 0;
  double survival = 1, resSecurity = 1, econ = 0, sci = 0, terr = 0, missionScore = 0, score = 0, computeSec = 0;
  double compScore = 0, compQ = 0, compT = 0, compM = 0, compR = 0;   // final competition score and its normalised terms
  int events = 0, invalidated = 0, recomputed = 0, unchanged = 0, devReplans = 0; double replanMs = 0;
  double totalMs = 0, peakMB = 0, planMs = 0, routeMs = 0, flowMs = 0, schedMs = 0, infraMs = 0;
  int facBuilt = 0; double facValue = 0, facCost = 0;
  int nPlanets = 0, nColonies = 0, nStations = 0, nFleets = 0, fleetShips = 0, fleetMissions = 0, fleetOnTime = 0, transitReroutes = 0, transitLost = 0, retriesOk = 0, retriesTried = 0;
  int unverifiedShips = 0, lazyCommits = 0, memGuards = 0, greedyFlowFallbacks = 0; bool timeStopped = false; double stoppedAt = 0;
  int pareto_driven_decisions = 0, paretoFallbacks = 0;   // emergency decisions made from the Pareto front / of those, min-time fallbacks
  vector<array<int, 2>> paretoPicks;                      // per decision: {chosen Pareto index, front size}
};

struct SEv { double t; ll seq; int type; int a, b; double x; };
struct SEvCmp { bool operator()(const SEv& p, const SEv& q) const { return p.t > q.t || (p.t == q.t && p.seq > q.seq); } };
enum { SE_DYN, SE_FREE, SE_LOAD, SE_ARRIVE, SE_FAC, SE_RESTORE, SE_FLUSH, SE_RETRY };

class Planner {
public:
  World& W; Config C; Router rt; Rng R; SimStats S; vector<string> logv;
  vector<ResourceFlow*> flows;
  map<tuple<int, int, float>, PathInfo> rc[NPROF * 20]; size_t rcSize = 0;
  PathInfo noRoute_;   // BUDGET: ok == false; returned (uncached) when a search was aborted by the budget
  unordered_map<int, vector<int>> arcMissions;   // route id -> missions whose planned legs use it (dependency index)
  double kappaT = 1.0, kappaF = 1.2; Grid shipGrid;
  double now_ = 0; priority_queue<SEv, vector<SEv>, SEvCmp> pq; ll seq = 0; set<int> dirtyShips;
  vector<pair<int, int>> facChosen; double Tend = 720;
  double startMs = 0; bool inInitial = false, lowMem = false;
  double B() const { return C.budgetMs > 0 ? C.budgetMs : 60000; }
  double elapsed() const { return nowMs() - startMs; }
  BudgetGuard bg;   // run-wide guard (unlimited until run() configures it)
  double remMs() const { return C.budgetMs > 0 ? bg.remaining_ratio() * C.budgetMs : 1e18; }
  bool pastShare(double f) const { return C.budgetMs > 0 && inInitial && elapsed() > f * C.budgetMs; }
  // memory guard: only call at points where no evaluation holds pointers into the route cache
  void memGuard() { if (C.memMB > 0 && BudgetGuard::rss_mb() > 0.85 * C.memMB) { clearCache(); arcMissions.clear(); if (!lowMem) S.memGuards++; lowMem = true; } }
  // reporting
  double schedReduction = 0, flowReduction = 0, routeReduction = 0, infraReduction = 0;
  ll gaGenomes = 0, lsMoves = 0, lsEvals = 0; double objGreedy = 0, objGA = 0, objLS = 0, objFinal = 0;
  string metaSched, metaFlow, metaInfra; double flowCostTotal = 0; ll flowArcsBuilt = 0, flowArcsNaive = 0;
  int newColonies = 0, newColonyEvents = 0; double ecoPts = 0, sciPts = 0, ecoPotential = 1, sciPotential = 1;
  struct EvLog { double t; int type, obj; int invalidated, recomputed, unchanged; double ms; };
  vector<EvLog> evLog;                  // one row per dynamic event: what was invalidated / recomputed / kept, and how long it took
  struct AllocRow { int res, from, to; ll units; double unitCost; size_t hops; bool unmet; };
  vector<AllocRow> allocPlan;           // initial resource-allocation plan (flow solution at t=0)
  vector<array<double, 5>> shortList;   // predicted shortages at t=0: planet, resource, days-to-empty, units needed, deadline

  Planner(World& w, Config c) : W(w), C(c), rt(w.g), R(c.seed * 7919 + 13) { rt.useALT = c.alt; flows.assign(NRES, nullptr); Tend = c.horizon > 0 ? c.horizon : w.horizon; }
  ~Planner() { for (auto f : flows) delete f; }

  void say(const string& s) { if (C.verbose) { fprintf(stderr, "%s\n", s.c_str()); } logv.push_back(s); }

  // ===================================================== route cache (memoisation)
  void clearCache() { for (auto& m : rc) m.clear(); rcSize = 0; }
  // selective invalidation: a cost INCREASE (block, danger) only stales cached paths that contain the route
  void invalidateRoutes(const vector<int>& routes) {
    unordered_set<int> rs(routes.begin(), routes.end()); ull scanned = 0;
    for (auto& m : rc) for (auto it = m.begin(); it != m.end();) {
      if ((++scanned & 4095) == 0 && bg.expired()) { clearCache(); return; }   // BUDGET: full scan is O(cache x path length); drop everything instead
      bool hit = false; for (int a : it->second.arcs) if (rs.count(a >> 1)) { hit = true; break; }
      if (hit) { it = m.erase(it); rcSize--; } else ++it;
    }
  }
  // a cost DECREASE (restore, new colony) cannot make a cached path infeasible; only "no path" entries must be dropped
  // (cached paths may then be slightly sub-optimal until evicted - accepted approximation)
  void dropNoPath() { for (auto& m : rc) for (auto it = m.begin(); it != m.end();) { if (!it->second.ok) { it = m.erase(it); rcSize--; } else ++it; } }
  const PathInfo& route(int from, int to, int prof, float amt, float fuelCap) {
    static const float fuelLim[5] = {20.f, 40.f, 100.f, 200.f, 1e30f};
    int cc = amt <= 100 ? 0 : amt <= 200 ? 1 : amt <= 400 ? 2 : 3;
    int fc = fuelCap >= 400 ? 4 : fuelCap >= 200 ? 3 : fuelCap >= 100 ? 2 : fuelCap >= 40 ? 1 : 0;
    auto& m = rc[prof * 20 + cc * 5 + fc];
    auto k = make_tuple(from, to, max(0.0f, amt));
    auto it = m.find(k);
    if (it != m.end()) return it->second;
    RouteReq q;
    q.s = from;
    q.t = to;
    q.prof = prof;
    q.minCap = max(0.0f, amt);
    q.maxFuelLeg = fuelLim[fc];
    ll aborts0 = rt.budgetAborts;
    double t0 = nowMs();
    PathInfo p = rt.route(q);
    S.routeMs += nowMs() - t0;
    if (rt.budgetAborts != aborts0) return noRoute_;
    ++rcSize;
    return m.emplace(k, std::move(p)).first->second;
  }
  int profOf(const Mission& m) const { return (m.prio >= 4 || m.res == R_MED) ? P_URGENT : (m.prio <= 2 && m.amount >= 150 ? P_CARGO : P_BALANCED); }

  // ===================================================== surrogate (calibrated Euclidean) ETA model
  void calibrate() {
    vector<double> a, b;
    auto spent = [&]() { return bg.expired() || pastShare(0.10); };   // BUDGET: calibration may use at most 10 % of the budget
    for (int i = 0; i < 60; i++) {
      if (spent()) break;
      int o = R.i(0, W.g.n() - 1), d = W.nearestOther(o, W.spacing * R.u(5, 20), R);
      RouteReq q; q.s = o; q.t = d; q.prof = P_BALANCED; PathInfo p = rt.route(q); double eu = W.g.euclid(o, d);
      if (p.ok && eu > 1) { a.push_back(p.tmean / eu); b.push_back(p.fuel / eu); }
    }
    if (!a.empty()) { nth_element(a.begin(), a.begin() + a.size() / 2, a.end()); kappaT = a[a.size() / 2]; nth_element(b.begin(), b.begin() + b.size() / 2, b.end()); kappaF = b[b.size() / 2]; }
    // search-space reduction of A*/ALT vs plain Dijkstra measured on sampled queries
    ll nd = 0, na = 0; Rng R2(99);
    for (int i = 0; i < 30; i++) {
      if (spent()) break;
      int o = R2.i(0, W.g.n() - 1), d = W.nearestOther(o, W.spacing * R2.u(10, 40), R2); RouteReq q; q.s = o; q.t = d; q.prof = P_BALANCED;
      ll c0 = CT.nodesExplored; rt.dijkstra(q); nd += CT.nodesExplored - c0; c0 = CT.nodesExplored; rt.route(q); na += CT.nodesExplored - c0;
    }
    routeReduction = nd > 0 ? 100.0 * (1.0 - (double)na / nd) : 0;
    if (C.altEta && C.alt && !spent()) {  // calibrate the landmark-based ETA surrogate against exact expected travel times
      etaAlt = rt.prepare(P_URGENT); vector<double> q; Rng R3(7);
      for (int i = 0; i < 80 && etaAlt; i++) {
        if (spent()) break;
        int o = R3.i(0, W.g.n() - 1), d = W.nearestOther(o, W.spacing * R3.u(4, 25), R3); RouteReq rq; rq.s = o; rq.t = d; rq.prof = P_URGENT; PathInfo p = rt.route(rq); double h = rt.hAlt(*etaAlt, o, d);
        if (p.ok && h > 1e-6) q.push_back(p.tmean / h); }
      if (q.size() >= 10) { nth_element(q.begin(), q.begin() + q.size() / 2, q.end()); kappaA = q[q.size() / 2]; } else etaAlt = nullptr;
    }
  }
  const Router::ALT* etaAlt = nullptr; double kappaA = 1.0;
  // ETA surrogate: landmark lower bound on travel time (captures wormholes and the real network) times a calibrated factor;
  // falls back to the Euclidean estimate if the tables are stale or unavailable
  inline double eta(int a, int b) const {
    if (etaAlt && etaAlt->built && etaAlt->dec == W.g.decVersion && etaAlt->n == W.g.n()) return rt.hAlt(*etaAlt, a, b) * kappaA;
    return W.g.euclid(a, b) * kappaT;
  }
  static double Vm(const Mission& m) { return 100.0 * m.prio * m.imp; }
  static double rewardM(const Mission& m, double arr, double sigma, double rel) { return Vm(m) * rel * normCdf((m.deadline - arr) / max(1.0, sigma)); }
  static double costM(const Ship& s, double hrs, double fuel) { return s.opCost * hrs * 0.05 + fuel * 0.05; }
  static bool eligible(const Ship& s, const Mission& m) { return s.alive && s.cap >= m.amount && (s.capMask & m.capNeed) == m.capNeed && (m.fleet < 0 || s.fleet == m.fleet); }
  struct Tail { double t; int loc; };
  inline double surStep(const Ship& s, const Mission& m, Tail& tl) const {
    double pos = eta(tl.loc, m.o) / s.speed, start = max(tl.t + pos, (double)m.release), arr = start + 1 + eta(m.o, m.d) / s.speed;
    double sigma = 0.15 * (arr - tl.t) + 1;
    double gain = rewardM(m, arr, sigma, s.rel) - costM(s, arr - tl.t, (W.g.euclid(tl.loc, m.o) + W.g.euclid(m.o, m.d)) * kappaF);
    tl.t = arr; tl.loc = m.d; return gain;
  }

  // Fuel model: ships refuel to full at every node they reach, so the physical constraint is per leg: no arc of a path may need more fuel than
  // the ship's tank (exact check; the cache only pre-filters by tank class). A ship that has not refuelled yet (current_fuel < tank) must also
  // be able to cover the first arc of its first path with the fuel it has.
  bool legOk(const PathInfo& p, const Ship& sh, bool first) const {
    if (!p.ok || p.maxLegFuel > sh.fuelCap + 1e-4) return false;
    return !first || sh.refueled || p.arcs.empty() || W.g.A[p.arcs[0]].fuel <= sh.fuel + 1e-4;
  }
  // ===================================================== exact (route-based, uncertainty-aware) schedule evaluation
  struct Step { int m; double start, arr, sigma, rel, gain; bool ok; const PathInfo *pos, *load; };
  Tail baseState(int s) const { const Ship& sh = W.ships[s]; if (sh.busy) return {sh.bTime, sh.bLoc}; return {max(now_, sh.offline), sh.loc}; }
  double evalExact(int s, const vector<int>& list, vector<Step>* out = nullptr) {
    Ship& sh = W.ships[s]; Tail b = baseState(s); double t = b.t; int loc = b.loc, var = 0; double v = 0, total = 0; (void)var;
    if (out) out->clear();
    bool firstLeg = !sh.busy;
    for (int mi : list) {
      Mission& M = W.ms[mi]; CT.candidatesEvaluated++;
      const PathInfo& pos = route(loc, M.o, M.prof, 0, sh.fuelCap); const PathInfo& ld = route(M.o, M.d, M.prof, M.amount, sh.fuelCap);
      Step st{mi, 0, 0, 0, 0, 0, false, &pos, &ld};
      bool feasible = legOk(pos, sh, firstLeg) && legOk(ld, sh, false); if (feasible) firstLeg = false;   // infeasible missions are dropped from the queue, so the next one is the real first leg
      if (feasible) {
        double start = max(t + pos.tmean / sh.speed, (double)M.release), arr = start + 1 + ld.tmean / sh.speed;
        v += (pos.tvar + ld.tvar) / ((double)sh.speed * sh.speed); double sigma = sqrt(v) + 1, rel = sh.rel * ld.rel;
        double gain = rewardM(M, arr, sigma, rel) - costM(sh, arr - t, pos.fuel + ld.fuel);
        st = {mi, start, arr, sigma, rel, gain, true, &pos, &ld}; total += gain; t = arr; loc = M.d;
      }
      if (out) out->push_back(st);
    }
    return total;
  }
  static double pOnTime(const Mission& M, const Step& s) { return normCdf((M.deadline - s.arr) / s.sigma); }
  static bool lessDL(const World& W, int a, int b) { const Mission &x = W.ms[a], &y = W.ms[b]; return x.deadline < y.deadline || (x.deadline == y.deadline && a < b); }

  void removeFromQueue(int s, int mi) { auto& q = W.ships[s].q; auto it = find(q.begin(), q.end(), mi); if (it != q.end()) q.erase(it); dirtyShips.insert(s); }
  void cancelMission(int mi, int status = M_CANCEL) {
    Mission& M = W.ms[mi]; if (M.status == M_PLANNED && M.ship >= 0) removeFromQueue(M.ship, mi);
    if (M.status == M_PENDING || M.status == M_PLANNED) { M.status = status; M.ship = -1; }
  }
  // best-insertion of a mission into the queue of one of the K nearest eligible ships (exact evaluation)
  bool insertExact(int mi, int exclude = -1) {
    Mission& M = W.ms[mi]; M.prof = profOf(M); vector<pair<double, int>> cs;
    if (bg.expired()) { M.status = M_UNSERVED; M.ship = -1; return false; }   // BUDGET: no time left to evaluate insertions
    for (const Ship& sh : W.ships) if (sh.id != exclude && eligible(sh, M)) { Tail b = baseState(sh.id); cs.push_back({W.g.euclid(b.loc, M.o), sh.id}); }
    int k = min((int)cs.size(), C.K + 2); partial_sort(cs.begin(), cs.begin() + k, cs.end());
    double bestD = 1e-6; int bs = -1; vector<int> bestList;
    for (int i = 0; i < k; i++) {
      int s = cs[i].second; vector<int> lst = W.ships[s].q, nl = lst;
      auto pos = lower_bound(nl.begin(), nl.end(), mi, [&](int a, int b) { return lessDL(W, a, b); }); nl.insert(pos, mi);
      double d = evalExact(s, nl) - evalExact(s, lst);
      if (d > bestD) { bestD = d; bs = s; bestList = nl; }
    }
    if (bs < 0) { M.status = M_UNSERVED; M.ship = -1; return false; }
    W.ships[bs].q = bestList; M.ship = bs; M.status = M_PLANNED; dirtyShips.insert(bs); return true;
  }
  // write exact plan (routes, ETAs) of a ship back to its missions and refresh the dependency index
  void commitShip(int s) {
    memGuard();
    if (lowMem || pastShare(0.7) || bg.expired()) {   // budget fallback: keep the surrogate plan, resolve routes lazily at dispatch (always uses the current graph)
      for (int mi : W.ships[s].q) { Mission& M = W.ms[mi]; M.status = M_PLANNED; M.ship = s; M.loadArcs.clear(); M.posArcs.clear(); }
      S.lazyCommits++; return;
    }
    vector<Step> steps; evalExact(s, W.ships[s].q, &steps); vector<int> keep;
    for (auto& st : steps) {
      Mission& M = W.ms[st.m];
      if (!st.ok) { M.status = M_UNSERVED; M.ship = -1; continue; }
      M.plannedArr = st.arr; M.plannedStart = st.start; M.ship = s; M.status = M_PLANNED; keep.push_back(st.m);
      M.loadArcs = st.load->arcs; M.posArcs = st.pos->arcs;
      for (int a : M.loadArcs) arcMissions[a >> 1].push_back(st.m);
      for (int a : M.posArcs) arcMissions[a >> 1].push_back(st.m);
    }
    W.ships[s].q = keep;
  }
  void flushDirty() {
    vector<int> d(dirtyShips.begin(), dirtyShips.end()); dirtyShips.clear();
    for (int s : d) { commitShip(s); Ship& sh = W.ships[s]; if (!sh.busy && !sh.q.empty()) pq.push({max(now_, sh.offline), seq++, SE_FREE, s, 0, 0}); }
  }
  // constraint repair: drop missions that the exact model says will (almost surely) miss their deadline / have no route,
  // and try to re-insert them elsewhere. Returns number of repaired (moved) missions.
  int repairShips(const vector<int>& ships, double thr = 0.35) {
    vector<int> orphans; vector<Step> steps; int moved = 0;
    for (int s : ships) {
      if (W.ships[s].q.empty()) continue;
      if (pastShare(0.55) || lowMem || bg.expired()) { S.unverifiedShips++; continue; }   // budget fallback: leave this queue unverified
      evalExact(s, W.ships[s].q, &steps); vector<int> bad;
      for (auto& st : steps) if (!st.ok || pOnTime(W.ms[st.m], st) < thr) bad.push_back(st.m);
      for (int m : bad) { auto& q = W.ships[s].q; q.erase(find(q.begin(), q.end(), m)); W.ms[m].status = M_PENDING; W.ms[m].ship = -1; orphans.push_back(m); }
      if (!bad.empty()) dirtyShips.insert(s);
    }
    sort(orphans.begin(), orphans.end(), [&](int a, int b) { return W.ms[a].prio > W.ms[b].prio; });
    for (int m : orphans) { W.ms[m].replans++; if (insertExact(m)) moved++; }
    return moved;
  }

  // ===================================================== SCHEDULING: greedy -> GA -> local search -> exact repair
  void buildShipGrid() {
    shipGrid.init((float)W.L, (float)max(5.0, 4 * W.spacing));
    for (const Ship& sh : W.ships) if (sh.alive) { Tail b = baseState(sh.id); shipGrid.insert(sh.id, W.g.x[b.loc], W.g.y[b.loc]); }
  }
  void scheduleAll(vector<int> tasks) {
    if (tasks.empty()) return;
    double t0 = nowMs(); int m = (int)tasks.size(), Sn = (int)W.ships.size();
    sort(tasks.begin(), tasks.end(), [&](int a, int b) { return lessDL(W, a, b); });
    for (int mi : tasks) { W.ms[mi].prof = profOf(W.ms[mi]); W.ms[mi].status = M_PENDING; }
    buildShipGrid();
    vector<vector<int>> cand(m);
    for (int i = 0; i < m; i++) {
      if (i >= 1024 && (i & 255) == 0 && (bg.expired() || pastShare(0.5))) break;   // BUDGET: the 1024 most urgent (EDD) missions are always planned; the rest stay UNSERVED and are retried
      const Mission& M = W.ms[tasks[i]];
      auto nb = shipGrid.nearest(W.g.x[M.o], W.g.y[M.o], C.K, [&](int sid) { return eligible(W.ships[sid], M); });
      for (auto& p : nb) cand[i].push_back(p.second);
    }
    say("  [sched] candidates built " + to_string((int)(nowMs() - t0)) + " ms");
    schedReduction = 100.0 * (1.0 - log((double)C.K + 1) / log((double)Sn + 1));   // log-size of search space: (K+1)^m vs (S+1)^m
    vector<Tail> base(Sn); for (int s = 0; s < Sn; s++) base[s] = baseState(s);
    string alg = C.sched;
    if (C.meta && alg == "hybrid") {                                  // meta-optimizer: size-/budget-aware algorithm choice
      if (m > 60000) alg = "ls"; else if (m > 8000) alg = "hybrid";
      metaSched = alg + " (m=" + to_string(m) + ")";
    } else metaSched = alg;
    double sBudget = min(0.4 * B(), 0.5 * remMs());   // never plan to spend more than half of what is left
    // ---- greedy construction (EDD order, best surrogate gain among K nearest eligible ships)
    vector<signed char> gene(m, -1); { vector<Tail> tl = base;
      for (int i = 0; i < m; i++) {
        if (i >= 1024 && (i & 255) == 0 && bg.expired()) break;   // BUDGET: same floor as above
        const Mission& M = W.ms[tasks[i]]; double bestGain = 1e-9; int bi = -1;   // (renamed from `bg`, which shadowed the member guard)
        for (int c = 0; c < (int)cand[i].size(); c++) { Tail t = tl[cand[i][c]]; double g = surStep(W.ships[cand[i][c]], M, t); CT.candidatesEvaluated++; if (g > bestGain) { bestGain = g; bi = c; } }
        if (bi >= 0) { surStep(W.ships[cand[i][bi]], M, tl[cand[i][bi]]); gene[i] = (signed char)bi; } } }
    auto decode = [&](const vector<signed char>& ge) {
      vector<Tail> tl = base; double tot = 0;
      for (int i = 0; i < m; i++) if (ge[i] >= 0) tot += surStep(W.ships[cand[i][ge[i]]], W.ms[tasks[i]], tl[cand[i][ge[i]]]);
      CT.statesExplored += m; gaGenomes++; return tot; };
    double tDec = nowMs(); objGreedy = decode(gene); gaGenomes--; tDec = nowMs() - tDec;
    say("  [sched] greedy done " + to_string((int)(nowMs() - t0)) + " ms" + (nowMs() - t0 > 200 ? " (WARNING: warm-start > 200 ms)" : ""));
    // ---- warm-start lock-in: the O(M log M) EDD greedy plan is written to the ship queues immediately;
    //      GA / LS below only ever replace it with something at least as good.
    vector<int> asg(m, -1); vector<vector<int>> Q(Sn); vector<size_t> qBase(Sn);
    for (int s = 0; s < Sn; s++) qBase[s] = W.ships[s].q.size();
    auto fromGene = [&]() { fill(asg.begin(), asg.end(), -1); for (auto& qq : Q) qq.clear();
      for (int i = 0; i < m; i++) if (gene[i] >= 0) { asg[i] = cand[i][gene[i]]; Q[asg[i]].push_back(i); } };
    auto commit = [&]() {   // (re)write the plan: queue of ship s = what it held before + Q[s]
      for (int s = 0; s < Sn; s++) { auto& q = W.ships[s].q; if (q.size() == qBase[s] && Q[s].empty()) continue;
        q.resize(qBase[s]); for (int ti : Q[s]) q.push_back(tasks[ti]); dirtyShips.insert(s); }
      for (int i = 0; i < m; i++) { Mission& M = W.ms[tasks[i]]; if (asg[i] >= 0) { M.ship = asg[i]; M.status = M_PLANNED; } else { M.ship = -1; M.status = M_UNSERVED; } } };
    fromGene(); commit();
    bool gaOk = m <= 3000 && (C.budgetMs <= 0 || (!bg.expired() && 0.5 * sBudget > 2.0 * C.gaPop * tDec));   // skip GA when even its initial population would not fit, or when m is large enough that GA stagnates at the greedy seed
    if (alg == "random") { for (int i = 0; i < m; i++) gene[i] = cand[i].empty() ? -1 : (signed char)R.i(0, (int)cand[i].size() - 1); }
    // ---- genetic algorithm over candidate-index chromosomes
    double tga = nowMs();
    if ((alg == "ga" || alg == "hybrid") && gaOk) {
      int P = C.gaPop; vector<vector<signed char>> pop(P, gene); vector<double> fit(P);
      for (int p = 1; p < P; p++) for (int i = 0; i < m; i++) if (R.coin(0.01)) pop[p][i] = cand[i].empty() ? -1 : (signed char)(R.coin(0.05) ? -1 : R.i(0, (int)cand[i].size() - 1));
      for (int p = 0; p < P; p++) fit[p] = decode(pop[p]);
      double pm = max(2.0 / max(1, m), 0.002), bestSeen = *max_element(fit.begin(), fit.end()); int stagn = 0;
      for (int gen = 0; gen < C.gaGens && stagn < 60 && nowMs() - tga < 0.5 * sBudget && !bg.expired(); gen++) {
        vector<vector<signed char>> np; vector<double> nf; vector<int> ord(P); iota(ord.begin(), ord.end(), 0);
        sort(ord.begin(), ord.end(), [&](int a, int b) { return fit[a] > fit[b]; });
        for (int e = 0; e < 2; e++) { np.push_back(pop[ord[e]]); nf.push_back(fit[ord[e]]); }
        auto tour = [&]() { int b = R.i(0, P - 1); for (int k = 0; k < 2; k++) { int c = R.i(0, P - 1); if (fit[c] > fit[b]) b = c; } return b; };
        bool cut = false;
        while ((int)np.size() < P) {
          if (nowMs() - tga >= 0.5 * sBudget || bg.expired()) { cut = true; break; }   // BUDGET: one child costs O(m); do not finish a whole generation past the deadline
          int a = tour(), b = tour(); vector<signed char> ch(m);
          for (int i = 0; i < m; i++) { ch[i] = R.coin(0.5) ? pop[a][i] : pop[b][i];
            if (R.coin(pm)) ch[i] = cand[i].empty() ? -1 : (signed char)(R.coin(0.1) ? -1 : R.i(0, (int)cand[i].size() - 1)); }
          nf.push_back(decode(ch)); np.push_back(std::move(ch));
        }
        if (cut) break;                  // incomplete generation is discarded: pop/fit stay consistent
        pop.swap(np); fit.swap(nf);
        double cb = *max_element(fit.begin(), fit.end()); if (cb > bestSeen + 1e-9) { bestSeen = cb; stagn = 0; } else stagn++;
      }
      int bi = int(max_element(fit.begin(), fit.end()) - fit.begin()); gene = pop[bi]; objGA = fit[bi];
    } else objGA = objGreedy;
    say("  [sched] GA done " + to_string((int)(nowMs() - t0)) + " ms");
    // ---- local search / simulated annealing with incremental (per-ship) delta evaluation
    fromGene();
    auto evalList = [&](int s, const vector<int>& L) { Tail t = base[s]; double o = 0; for (int ti : L) o += surStep(W.ships[s], W.ms[tasks[ti]], t); lsEvals++; CT.candidatesEvaluated++; return o; };
    vector<double> obj(Sn, 0); double total = 0; for (int s = 0; s < Sn; s++) if (!Q[s].empty()) { obj[s] = evalList(s, Q[s]); total += obj[s]; }
    vector<int> asg0 = asg; vector<vector<int>> Q0 = Q; vector<double> obj0 = obj; double total0 = total;   // pre-LS snapshot
    ull lsTick = 0; bool lsStop = false;
    if ((alg == "ls" || alg == "hybrid") && !bg.expired()) {
      bool capLs = m > 3000;
      double lsCap = capLs ? min(0.5 * sBudget, 2000.0) : 0.5 * sBudget;
      int lsPasses = capLs ? 6 : 12;
      double tls = nowMs(), T0 = 0.02 * (total / max(1, m)) + 1e-9, temp = T0; vector<int> ord(m); iota(ord.begin(), ord.end(), 0);
      vector<int> Lwo, L2;   // pre-allocated scratch buffers, reused across candidate moves instead of reallocating per move
      for (int pass = 0; pass < lsPasses && !lsStop && nowMs() - tls < lsCap; pass++) {
        shuffle(ord.begin(), ord.end(), R.g); int improved = 0; temp = T0 * (1.0 - pass / (double)lsPasses);
        for (int ti : ord) {
          if ((++lsTick & 15) == 0 && (bg.expired() || nowMs() - tls >= lsCap)) { lsStop = true; break; }   // BUDGET: one iteration costs O(K x queue length), so check every 16, not every 1024
          int cur = asg[ti]; double dRem = 0; Lwo.clear();
          if (cur >= 0) { Lwo = Q[cur]; Lwo.erase(find(Lwo.begin(), Lwo.end(), ti)); dRem = evalList(cur, Lwo) - obj[cur]; }
          double bestD = -1e18; int bestB = -2; vector<int> bestL;
          if (cur >= 0 && dRem > bestD) { bestD = dRem; bestB = -1; }        // option: leave unassigned (delay)
          for (int b : cand[ti]) { if (b == cur) continue;
            L2 = Q[b]; L2.insert(lower_bound(L2.begin(), L2.end(), ti), ti);
            double d = dRem + evalList(b, L2) - obj[b]; if (d > bestD) { bestD = d; bestB = b; bestL = L2; } }
          if (bestB == -2) continue;
          bool acc = bestD > 1e-9 || (bestD > -1e17 && temp > 0 && bestD < 0 && R.u() < exp(bestD / temp) && pass < 8);
          if (!acc || bestB == cur) continue;
          if (cur >= 0) { Q[cur] = Lwo; obj[cur] = evalList(cur, Lwo); }
          if (bestB >= 0) { Q[bestB] = bestL; obj[bestB] = evalList(bestB, bestL); }
          asg[ti] = bestB; lsMoves++; if (bestD > 1e-9) improved++;
        }
        if (!improved && pass > 6) break;
      }
      total = 0; for (int s = 0; s < Sn; s++) total += obj[s];
      if (total < total0 - 1e-9) { asg = asg0; Q = Q0; obj = obj0; total = total0; }   // SA accepted worse moves: keep the pre-LS plan
    }
    objLS = total; say("  [sched] LS done " + to_string((int)(nowMs() - t0)) + " ms");
    // ---- build queues, exact verification and constraint repair
    commit(); vector<int> usedShips;
    for (int s = 0; s < Sn; s++) if (!Q[s].empty()) usedShips.push_back(s);
    int moved = repairShips(usedShips); objFinal = 0; say("  [sched] repair done " + to_string((int)(nowMs() - t0)) + " ms");
    say("  schedule: " + to_string(m) + " tasks, alg=" + metaSched + " greedy=" + to_string((int)objGreedy) + " ga=" + to_string((int)objGA) + " ls=" + to_string((int)objLS) + " repaired=" + to_string(moved));
    flushDirty();
    objFinal = (lowMem || bg.expired() || pastShare(0.7)) ? objLS : planObjective();   // BUDGET: planObjective() re-routes every planned mission (evalExact), which undoes the lazy commit
    S.schedMs += nowMs() - t0;
  }

  // ===================================================== PREDICTION + RESOURCE ALLOCATION
  static constexpr double HDAYS = 30.0;
  // Forecast for one planet/resource: net daily change, days-to-empty, deficit to cover the horizon, and surplus.
  struct Forecast { double net, days; int need, surplus; double deadline, pen; };
  Forecast forecast(int p, int r, double now) {
    const Planet& P = W.pl[p]; Forecast f{}; double net = (double)P.prod[r] - P.cons[r]; f.net = net; f.need = 0; f.surplus = 0;
    f.days = net < 0 ? P.stock[r] / (-net) : 1e9;
    if (net < 0 && f.days < HDAYS) {                       // predicted shortage inside the horizon
      double need = min((-net) * HDAYS - P.stock[r], (double)P.cap[r] - P.stock[r]);
      f.need = need >= 10 ? (int)ceil(need) : 0;
      f.deadline = now + max(24.0, f.days * 24 - 12);
      f.pen = 60.0 * RES_IMP[r] * (0.6 + P.strat) * (f.days < 7 ? 1.5 : 1.0);
    } else if (net >= 0) {
      double reserve = 5.0 * P.cons[r], av = P.stock[r] - reserve; f.surplus = av >= 20 ? (int)av : 0;
    }
    return f;
  }
  void planFlows(double now) {
    double t0 = nowMs(); for (int p = 0; p < W.g.n(); p++) W.settle(p, now);
    unordered_map<ll, double> inflight;
    for (const Mission& M : W.ms) if (M.status == M_LOADING || M.status == M_RUNNING) inflight[(ll)M.d * NRES + M.res] += M.delivered > 0 ? M.delivered : M.amount;
    for (int r = 0; r < NRES; r++) {
      delete flows[r]; vector<array<double, 4>> sups, dems;
      vector<int> storageRoom;
      if (!bg.expired())                                  // BUDGET: out of time => an empty (valid) flow; other code dereferences flows[r], so it must still exist
      for (int p = 0; p < W.g.n(); p++) {
        if ((p & 4095) == 0 && bg.expired()) break;
        Forecast f = forecast(p, r, now);
        double reserved = 0;
        if (f.need > 0) {
          const auto it = inflight.find((ll)p * NRES + r);
          if (it != inflight.end()) {
            reserved = it->second;
            f.need -= (int)reserved;
            if (f.need < 10) f.need = 0;
          }
        }
        if (f.need > 0) { dems.push_back({(double)p, (double)f.need, f.pen, f.deadline});
          storageRoom.push_back((int)clamp((double)W.pl[p].cap[r] - W.pl[p].stock[r] - reserved, 0.0, (double)f.need));
          if (now == 0) shortList.push_back({(double)p, (double)r, f.days, (double)f.need, f.deadline}); }
        else if (f.surplus > 0) sups.push_back({(double)p, (double)f.surplus, 0, 0});
      }
      FlowParams fp; fp.avgCap = 150; fp.kNear = 8; flows[r] = new ResourceFlow(r, W.g, rt, fp);
      flows[r]->guard = rt.guard;
      double tb = nowMs(); flows[r]->build(sups, dems, storageRoom);
      ResourceFlow& F = *flows[r];
      say("  [flow] res " + to_string(r) + " sup=" + to_string(sups.size()) + " dem=" + to_string(dems.size()) + " arcs=" + to_string(F.arcs.size()) + " build " + to_string((int)(nowMs() - tb)) + " ms");
      S.predictedShortages += (int)dems.size(); for (auto& d : dems) S.predictedShortageUnits += d[1];
      flowArcsBuilt += (ll)F.arcs.size(); flowArcsNaive += F.naiveArcs;
      // meta-optimizer: exact SSP when estimated work is affordable, otherwise greedy transportation
      double work = (double)F.dem.size() * (double)F.arcs.size();
      bool late = pastShare(0.25); if (late) S.greedyFlowFallbacks++;
      bool exact = C.flowAlg == "ssp" || (C.flowAlg == "auto" && !late && (!C.meta || work < 4e9));
      metaFlow = exact ? "min-cost-flow(SSP)" : "greedy-transport+...";
      tb = nowMs(); if (exact) F.solve(); else F.solveGreedy();
      if (exact && F.mf.truncated) { F.solveGreedy(); S.greedyFlowFallbacks++; }   // SSP stopped at 25 % of the budget: complete the valid partial flow on the residual network
      say(string("  [flow] solve ") + (exact ? "ssp " : "greedy ") + to_string((int)(nowMs() - tb)) + " ms");
      flowCostTotal += F.totalCost();
    }
    flowReduction = flowArcsNaive > 0 ? 100.0 * (1.0 - (double)flowArcsBuilt / flowArcsNaive) : 0;
    S.flowMs += nowMs() - t0;
  }
  void snapshotAllocation() {
    allocPlan.clear();
    for (int r = 0; r < NRES; r++) { if (!flows[r]) continue; ResourceFlow& F = *flows[r];
      for (auto& a : F.arcs) { ll fl = F.mf.flow(a.id); if (fl > 0) allocPlan.push_back({r, F.sup[a.s].planet, F.dem[a.d].planet, fl, a.ucost * F.P.avgCap, a.path.size(), false}); }
      for (auto& d : F.dem) { ll u = F.mf.flow(d.shortArc); if (u > 0) allocPlan.push_back({r, -1, d.planet, u, d.pen, 0, true}); } }
  }
  // turn flow changes into transport missions (create for new flow, cancel un-started missions for removed flow)
  vector<int> syncFlow(int r, double now) {
    vector<int> created; ResourceFlow& F = *flows[r];
    for (int ai = 0; ai < (int)F.arcs.size(); ai++) {
      auto& a = F.arcs[ai]; int fl = F.mf.flow(a.id); if (fl == a.synced) continue;
      if (fl > a.synced) {
        int diff = fl - a.synced, n = (diff + 199) / 200;
        for (int k = 0; k < n; k++) {
          int amt = diff / n + (k < diff % n ? 1 : 0); if (amt <= 0) continue;
          Mission m; m.id = (int)W.ms.size(); m.o = F.sup[a.s].planet; m.d = F.dem[a.d].planet; m.res = r; m.amount = (float)amt; m.release = now;
          double e = W.g.euclid(m.o, m.d) * kappaT * 1.3 + 8; m.deadline = max(F.dem[a.d].deadline, now + e * 1.6);
          bool crit = RES_CRIT[r]; double slack = m.deadline - now;
          m.prio = min(5, 1 + (crit ? 2 : 0) + (slack < 96 ? 1 : 0) + (F.dem[a.d].pen > 80 ? 1 : 0)); m.imp = (float)(RES_IMP[r] * (0.5 + W.pl[m.d].strat));
          m.capNeed = r == R_MED ? 2 : 1; m.src = 1; m.flowRes = r; m.flowArc = ai; W.ms.push_back(m);
          a.missions.push_back(m.id); created.push_back(m.id); S.flowMissions++;
        }
      } else {
        int diff = a.synced - fl;
        for (int i = (int)a.missions.size() - 1; i >= 0 && diff > 0; i--) {
          Mission& M = W.ms[a.missions[i]];
          if (M.status == M_PLANNED || M.status == M_PENDING || M.status == M_UNSERVED) { diff -= (int)M.amount; cancelMission(M.id); }
        }
      }
      a.synced = fl;
    }
    return created;
  }
  // called when a flow mission delivers: the delivered amount leaves the "remaining plan"
  void consumeFlow(const Mission& M, double amt) {
    if (M.flowRes < 0 || !flows[M.flowRes]) return; ResourceFlow& F = *flows[M.flowRes];
    if (M.flowArc < 0 || M.flowArc >= (int)F.arcs.size()) return; auto& a = F.arcs[M.flowArc];
    int x = (int)min<double>({amt, (double)F.mf.flow(a.id), (double)a.synced}); if (x <= 0) return;
    auto& sT = F.sup[a.s]; auto& dT = F.dem[a.d];
    F.mf.e[sT.srcArc ^ 1].cap -= x; F.mf.e[a.id ^ 1].cap -= x; F.mf.e[dT.sinkArc ^ 1].cap -= x; F.mf.e[dT.shortArc].cap -= x;
    const int regular = dT.srcArc, overflow = F.overflowArc(dT);
    const int kept = min(x, F.mf.flow(regular));
    const int room = F.mf.e[regular].cap + F.mf.flow(regular) - kept;
    F.mf.e[regular ^ 1].cap -= kept;
    F.mf.e[overflow ^ 1].cap -= x - kept;
    sT.amt -= x; dT.amt -= x; a.synced -= x;
    F.resizeStorage(dT, min(room, dT.amt));
  }

  // ===================================================== INFRASTRUCTURE (knapsack family)
  struct InfraItem { int planet, type; };
  vector<InfraItem> infraItems; vector<KItem> infraK; ll infraBudget = 0;
  void buildInfraItems() {
    infraItems.clear(); infraK.clear(); ll totalCost = 0; ecoPotential = sciPotential = 0;
    for (int p = 0; p < W.g.n(); p++) {
      if ((p & 1023) == 0 && bg.expired()) break;   // BUDGET: 8 sin() calls per planet; a partial item set is still a valid knapsack instance
      const Planet& P = W.pl[p];
      for (int f = 0; f < 8; f++) {
        const FacType& F = FAC[f]; double h = fabs(sin((p + 1) * 12.9898 + (f + 1) * 78.233)) ; h -= floor(h);
        ll cost = (ll)max(1.0, F.cost * (0.8 + 0.6 * h) * (1.2 - 0.02 * P.tech));
        double v = 0; for (int r = 0; r < NRES; r++) { double need = max(0.0, (double)P.cons[r] - P.prod[r]) + 0.15 * P.cons[r]; v += RES_IMP[r] * min((double)F.res[r], need) * 8.0; }
        v += F.pop * 0.01 + F.strat * 10 * (0.5 + P.strat) + F.sci * 60 + F.eco * 6;
        v *= (1.0 - F.buildT / W.horizon); if (v <= 0) continue;
        infraK.push_back({(int)infraItems.size(), cost, v}); infraItems.push_back({p, f}); totalCost += cost; ecoPotential += F.eco; sciPotential += F.sci;
      }
    }
    infraBudget = W.budgetAbs > 0 ? W.budgetAbs : (ll)(W.budgetFrac * totalCost);
  }
  KRes solveInfra(const string& alg) {
    int n = (int)infraK.size(); ll B = infraBudget;
    if (B <= 0) return KRes{};
    const bool budgeted = C.budgetMs > 0; const double rem = remMs();
    if (bg.expired()) return KRes{};
    if (budgeted && rem < 0.05 * C.budgetMs) return ksGreedy(infraK, B);   // BUDGET: greedy is O(n log n)
    // BUDGET: size the exact methods by the time left (pessimistic ~2e4 DP cells/ms and ~2e3 B&B nodes/ms, 10 % of what remains). Tune on your machine.
    double cellsOk = budgeted ? max(1e5, 0.10 * rem * 2e4) : 3e8;
    ll nodeLim = budgeted ? max<ll>(20000, (ll)(0.10 * rem * 2e3)) : 3000000;
    ll gran = max<ll>(1, (B + 19999) / 20000);
    if (budgeted) gran = max<ll>(gran, (ll)ceil((double)n * (double)B / cellsOk));
    if (alg == "greedy") return ksGreedy(infraK, B);
    if (alg == "bb") return ksBB(infraK, B, nodeLim);
    if (alg == "dp") return ksDP(infraK, B, gran);
    if (alg == "core") return ksCore(infraK, B, 2000, gran);
    // meta-optimizer: exact DP when the unscaled table is affordable, otherwise B&B (warm-started by greedy, node-limited)
    if (n <= 40) return ksBB(infraK, B);
    if ((double)n * (double)(B + 1) <= cellsOk) return ksDP(infraK, B, 1);
    KRes r = ksBB(infraK, B, nodeLim); if (r.alg == "b&b(limit)") { KRes c = ksCore(infraK, B, 2000, gran); if (c.val > r.val) return c; }
    return r;
  }
  void planInfrastructure() {
    double t0 = nowMs(); buildInfraItems(); KRes r = solveInfra(C.infraAlg); metaInfra = r.alg;
    infraReduction = r.naive > 0 ? 100.0 * (1.0 - r.states / r.naive) : 0;
    for (int id : r.take) {
      facChosen.push_back({infraItems[id].planet, infraItems[id].type});
      pq.push({FAC[infraItems[id].type].buildT, seq++, SE_FAC, infraItems[id].planet, infraItems[id].type, (double)infraK[id].cost});
    }
    S.facValue = r.val; S.facCost = (double)r.cost; say("  infrastructure: " + r.alg + " n=" + to_string(infraK.size()) + " budget=" + to_string(infraBudget) + " chosen=" + to_string(r.take.size()) + " value=" + to_string((int)r.val));
    S.infraMs += nowMs() - t0;
  }

  double planObjective() { double t = 0; for (int s = 0; s < (int)W.ships.size(); s++) if (!W.ships[s].q.empty()) t += evalExact(s, W.ships[s].q); return t; }

  // ===================================================== EXECUTION SIMULATION (discrete events, stochastic outcomes)
  void pushEv(double t, int type, int a = 0, int b = 0, double x = 0) { pq.push({t, seq++, type, a, b, x}); }
  double sampleLeg(const PathInfo& p, const Ship& sh) { double t = 0; for (int id : p.arcs) { const Arc& a = W.g.A[id]; t += R.tri(a.tlo, a.time, a.thi); } return t / sh.speed; }

  void spawnRetry(int mi, double t) {
    Mission n = W.ms[mi]; if (n.retries >= 1) return;
    n.id = (int)W.ms.size(); n.status = M_PENDING; n.ship = -1; n.release = t; n.deadline = max(n.deadline, t + eta(n.o, n.d) * 2 + 24);
    n.prio = min(5, n.prio + 1); n.retries++; n.replans = 0; n.loadArcs.clear(); n.posArcs.clear(); n.delivered = 0; n.plannedArr = 0;
    W.ms.push_back(n);
    if (n.flowRes >= 0 && flows[n.flowRes] && n.flowArc >= 0 && n.flowArc < (int)flows[n.flowRes]->arcs.size()) flows[n.flowRes]->arcs[n.flowArc].missions.push_back(n.id);
    insertExact(n.id); flushDirty();
  }
  void loseMission(int mi, double t) { W.ms[mi].status = M_LOST; S.failedLost++; spawnRetry(mi, t); }

  void dispatch(int s, double t) {
    Ship& sh = W.ships[s]; if (!sh.alive) return;
    if (sh.busy && t < sh.busyUntil - 1e-9) return;
    sh.busy = false;
    if (t < sh.offline) { pushEv(sh.offline, SE_FREE, s); return; }
    while (!sh.q.empty()) {
      int mi = sh.q.front(); Mission& M0 = W.ms[mi];
      if (M0.status != M_PLANNED || M0.ship != s) { sh.q.erase(sh.q.begin()); continue; }
      const PathInfo& pos = route(sh.loc, M0.o, M0.prof, 0, sh.fuelCap); const PathInfo& ld = route(M0.o, M0.d, M0.prof, M0.amount, sh.fuelCap);
      if (!legOk(pos, sh, !sh.refueled) || !legOk(ld, sh, false)) { sh.q.erase(sh.q.begin()); M0.status = M_PENDING; M0.ship = -1; M0.replans++; S.devReplans++; insertExact(mi, s); flushDirty(); continue; }
      double expArr = max(t + pos.tmean / sh.speed, (double)M0.release) + 1 + ld.tmean / sh.speed;
      if (expArr > M0.deadline && M0.replans < 2) {          // decision invalidated by uncertainty drift -> try to move it
        M0.replans++; S.devReplans++; sh.q.erase(sh.q.begin()); M0.status = M_PENDING; M0.ship = -1;
        if (insertExact(mi, s)) { flushDirty(); continue; }
        M0.status = M_PLANNED; M0.ship = s; sh.q.insert(sh.q.begin(), mi);
      }
      Mission& M = W.ms[mi]; sh.q.erase(sh.q.begin()); sh.refueled = true;
      double posT = sampleLeg(pos, sh), start = max(t + posT, (double)M.release);
      S.fuel += pos.fuel; S.distance += pos.dist; S.transportCost += pos.fuel * 2 + sh.opCost * posT;
      M.status = M_LOADING; sh.busy = true; sh.busyUntil = start; sh.bLoc = M.d; sh.bTime = start + 1 + ld.tmean / sh.speed;
      pushEv(start, SE_LOAD, mi, s); return;
    }
    sh.busy = false; sh.bLoc = sh.loc; sh.bTime = t;
  }
  void onLoad(int mi, int s, double t) {
    Mission& M = W.ms[mi];
    Ship& sh = W.ships[s];
    if (M.status != M_LOADING) return;
    if (!sh.alive) { loseMission(mi, t); return; }
    W.settle(M.o, t);
    Planet& P = W.pl[M.o];
    double take = max(0.0, min((double)M.amount, P.stock[M.res]));
    P.stock[M.res] -= take;
    M.delivered = (float)take;
    sh.loc = M.o;
    if (take <= 0) {
      M.delivered = 0;
      M.status = M_UNSERVED;
      M.ship = -1;
      sh.busy = false;
      sh.busyUntil = t;
      sh.bLoc = sh.loc;
      sh.bTime = t;
      pushEv(t, SE_FREE, s);
      return;
    }
    const PathInfo& ld = route(M.o, M.d, M.prof, (float)take, sh.fuelCap);
    if (!legOk(ld, sh, false)) {
      P.stock[M.res] += take;
      M.delivered = 0;
      M.status = M_PENDING;
      M.ship = -1;
      sh.busy = false;
      sh.busyUntil = t;
      sh.bLoc = sh.loc;
      sh.bTime = t;
      S.devReplans++;
      insertExact(mi, s);
      flushDirty();
      pushEv(t, SE_FREE, s);
      return;
    }
    double tt = 0;
    bool fail = false;
    M.actArcs.clear();
    M.actEnd.clear();
    M.willFail = false;
    for (int id : ld.arcs) {
      const Arc& a = W.g.A[id];
      tt += R.tri(a.tlo, a.time, a.thi) / sh.speed;
      if (R.coin(1.0 - a.rel)) { fail = true; break; }
      M.actArcs.push_back(id);
      M.actEnd.push_back((float)tt);
    }
    S.fuel += ld.fuel;
    S.distance += ld.dist;
    S.risk += ld.risk;
    S.transportCost += ld.fuel * 2 + sh.opCost * (tt + 1);
    if (fail) {
      sh.busyUntil = t + tt;
      sh.bLoc = sh.loc;
      sh.bTime = t + tt;
      M.delivered = 0;
      pushEv(t + tt, SE_FREE, s);
      loseMission(mi, t + tt);
      return;
    }
    double tl = t + 1 + tt;
    M.status = M_RUNNING;
    M.actStart = t + 1;
    sh.cur = mi;
    sh.bLoc = M.d;
    sh.bTime = tl;
    sh.busyUntil = tl;
    sh.trips++;
    pushEv(tl, SE_ARRIVE, mi, s, M.token);
  }
  void onArrive(int mi, int s, double t, int token) {
    Mission& M = W.ms[mi];
    Ship& sh = W.ships[s];
    if (M.status != M_RUNNING || token != M.token) return;
    M.actArcs.clear();
    M.actEnd.clear();
    sh.cur = -1;
    if (!sh.alive) { loseMission(mi, t); return; }
    if (M.willFail) {
      sh.busy = false;
      sh.busyUntil = t;
      sh.bLoc = sh.loc;
      sh.bTime = t;
      pushEv(t, SE_FREE, s);
      loseMission(mi, t);
      return;
    }
    W.settle(M.d, t);
    Planet& P = W.pl[M.d];
    double cargo = max(0.0, (double)M.delivered);
    double add = min(cargo, max(0.0, (double)P.cap[M.res] - P.stock[M.res]));
    W.waste[M.res] += cargo - add;
    P.stock[M.res] += add;
    M.delivered = (float)add;
    S.delivered += add;
    M.arrive = t;
    M.status = add > 0 ? (t <= M.deadline ? M_DONE : M_LATE) : M_UNSERVED;
    consumeFlow(M, (float)add);
    sh.loc = M.d;
    sh.busy = false;
    sh.busyUntil = t;
    sh.bLoc = M.d;
    sh.bTime = t;
    pushEv(t, SE_FREE, s);
  }

  // ===================================================== DYNAMIC RE-PLANNING
  int plannedCount() const { int c = 0; for (const Ship& s : W.ships) c += (int)s.q.size(); return c; }
  bool usesRoute(const Mission& M, int r) const {
    for (int a : M.loadArcs) if ((a >> 1) == r) return true;
    for (int a : M.posArcs) if ((a >> 1) == r) return true;
    return false;
  }
  // dependency-index driven invalidation: only missions whose legs use a changed route, and flow pairs whose path uses it
  void onRoutesChanged(const vector<int>& routes, double t) {
    invalidateRoutes(routes); set<int> aff;
    for (int r : routes) { auto it = arcMissions.find(r); if (it == arcMissions.end()) continue;
      for (int m : it->second) if (W.ms[m].status == M_PLANNED && usesRoute(W.ms[m], r)) aff.insert(m); }
    int planned = plannedCount(); S.invalidated += (int)aff.size(); S.recomputed += (int)aff.size(); S.unchanged += max(0, planned - (int)aff.size());
    vector<int> created;
    for (int r = 0; r < NRES; r++) { if (!flows[r]) continue; int touched = 0; for (int rr : routes) touched += flows[r]->invalidateRoute(rr);
      if (touched) { auto c = syncFlow(r, t); created.insert(created.end(), c.begin(), c.end()); } }
    set<int> ss; for (int m : aff) ss.insert(W.ms[m].ship);
    for (int s : ss) if (s >= 0) dirtyShips.insert(s);
    vector<int> sv(ss.begin(), ss.end()); sv.erase(remove(sv.begin(), sv.end(), -1), sv.end());
    repairShips(sv);
    for (int m : created) insertExact(m);
    flushDirty();
  }
  void fullReplan(double t) {         // baseline: throw everything away and re-solve
    clearCache(); vector<int> tasks;
    for (Ship& sh : W.ships) { for (int m : sh.q) { W.ms[m].status = M_PENDING; W.ms[m].ship = -1; tasks.push_back(m); } sh.q.clear(); }
    for (Mission& M : W.ms) if (M.status == M_UNSERVED && M.src != 1) tasks.push_back(M.id);
    vector<int> keep; for (int m : tasks) { if (W.ms[m].src == 1) W.ms[m].status = M_CANCEL; else keep.push_back(m); }
    arcMissions.clear(); planFlows(t);
    for (int r = 0; r < NRES; r++) { auto c = syncFlow(r, t); keep.insert(keep.end(), c.begin(), c.end()); }
    S.recomputed += (int)keep.size(); S.invalidated += (int)keep.size();
    scheduleAll(keep); dirtyShips.clear();
  }
  void reforecast(int p, const vector<int>& rs, double t) { reforecast(vector<int>{p}, rs, t); }
  // batch version: update all terminals first, then ONE re-optimisation per resource (events touching many planets)
  void reforecast(const vector<int>& ps, const vector<int>& rs, double t) {
    vector<int> created;
    for (int p : ps) W.settle(p, t);
    for (int r : rs) {
      ResourceFlow& F = *flows[r];
      for (int p : ps) {
        Forecast f = forecast(p, r, t);
        if (f.need > 0) { if (F.supIdx.count(p)) F.setSupply(p, 0, false); const int room = (int)clamp((double)W.pl[p].cap[r] - W.pl[p].stock[r], 0.0, (double)f.need);
          F.setDemand(p, f.need, f.pen, f.deadline, false, room); }
        else { F.setDemand(p, 0, 0, 0, false); F.setSupply(p, f.surplus, false); }
      }
      F.reoptimize();
      auto c = syncFlow(r, t); created.insert(created.end(), c.begin(), c.end());
    }
    for (int m : created) insertExact(m);
    flushDirty();
  }
  // ---- in-transit re-routing: a loaded ship whose REMAINING path crosses a failed route diverts at the end of its current leg
  void rerouteTransit(const vector<int>& routes, double t, bool pirate) {
    unordered_set<int> rs(routes.begin(), routes.end());
    for (Ship& sh : W.ships) {
      if (!sh.alive || sh.cur < 0) continue; Mission& M = W.ms[sh.cur]; if (M.status != M_RUNNING || M.actArcs.empty()) continue;
      double el = t - M.actStart; int k = 0, n = (int)M.actArcs.size(); while (k < n && M.actEnd[k] <= el) k++;
      if (k >= n) continue;                                            // on the last leg: arrives anyway
      bool onFailedNow = rs.count(M.actArcs[k] >> 1) > 0, ahead = false;
      for (int j = k + 1; j < n && !ahead; j++) ahead = rs.count(M.actArcs[j] >> 1) > 0;
      if (!ahead && !(onFailedNow && pirate)) continue;
      int mi = sh.cur; double endK = M.actStart + M.actEnd[k]; int u = W.g.A[M.actArcs[k]].to;
      if (onFailedNow && pirate && R.coin(0.5)) {                       // intercepted by the blockade
        M.token++; M.status = M_LOST; S.failedLost++; S.transitLost++; M.actArcs.clear(); M.actEnd.clear(); sh.cur = -1; sh.loc = u; sh.busyUntil = endK; sh.bLoc = u; sh.bTime = endK; sh.busy = true; pushEv(endK, SE_FREE, sh.id); spawnRetry(mi, endK); continue; }
      const PathInfo& np = route(u, M.d, M.prof, M.delivered, sh.fuelCap);
      if (!legOk(np, sh, false)) { M.token++; M.status = M_LOST; S.failedLost++; S.transitLost++; M.actArcs.clear(); M.actEnd.clear(); sh.cur = -1; sh.loc = u; sh.busyUntil = endK; sh.bLoc = u; sh.bTime = endK; sh.busy = true; pushEv(endK, SE_FREE, sh.id); spawnRetry(mi, endK); continue; }
      vector<int> arcs(M.actArcs.begin(), M.actArcs.begin() + k + 1); vector<float> ends(M.actEnd.begin(), M.actEnd.begin() + k + 1);
      double acc = M.actEnd[k]; bool fail = false;
      for (int id : np.arcs) { const Arc& a = W.g.A[id]; acc += R.tri(a.tlo, a.time, a.thi) / sh.speed; if (R.coin(1.0 - a.rel)) { fail = true; break; } arcs.push_back(id); ends.push_back((float)acc); }
      M.token++; M.actArcs = arcs; M.actEnd = ends; M.willFail = fail; double tl = M.actStart + acc;
      sh.bLoc = M.d; sh.bTime = tl; sh.busyUntil = tl; pushEv(tl, SE_ARRIVE, mi, sh.id, M.token);
      S.fuel += np.fuel; S.distance += np.dist; S.risk += np.risk; S.transportCost += np.fuel * 2 + sh.opCost * (acc - M.actEnd[k]); S.transitReroutes++; S.devReplans++;
    }
  }
  // ---- retry of unserved missions (a daily sweep: ships may have become free, deadlines may still be reachable)
  void onRetry(double t) {
    double t0 = nowMs(); now_ = t; vector<int> cand;
    for (const Mission& M : W.ms) if (M.status == M_UNSERVED && M.replans < 6 && M.deadline > t + eta(M.o, M.d) * 0.9) cand.push_back(M.id);
    sort(cand.begin(), cand.end(), [&](int a, int b) { return W.ms[a].prio != W.ms[b].prio ? W.ms[a].prio > W.ms[b].prio : W.ms[a].deadline < W.ms[b].deadline; });
    if (cand.size() > 300) cand.resize(300);
    for (int mi : cand) { W.ms[mi].replans++; W.ms[mi].status = M_PENDING; S.retriesTried++; if (insertExact(mi)) S.retriesOk++; }
    flushDirty(); S.replanMs += nowMs() - t0;
    if (t + 24 <= Tend) pushEv(t + 24, SE_RETRY);
  }
  struct Unavail { vector<int> planets; int res; vector<float> saved; };
  vector<Unavail> unavail;

  void onDyn(int idx, double t) {
    DynEvent e = W.ev[idx]; double t0 = nowMs(); now_ = t; S.events++;
    if (C.verbose) say("  t=" + to_string((int)t) + " BEGIN " + EV_NAME[e.type]);
    int planned = plannedCount(); int inv0 = S.invalidated, rec0 = S.recomputed, unc0 = S.unchanged;
    auto routeEvent = [&](int r) { if (C.incremental) onRoutesChanged({r}, t); else fullReplan(t); rerouteTransit({r}, t, e.type == EV_PIRATE); };
    switch (e.type) {
      case EV_WORMHOLE: W.g.setAvail(e.obj, false); routeEvent(e.obj); break;
      case EV_BLOCK: case EV_PIRATE: W.g.setAvail(e.obj, false); pushEv(t + e.dur, SE_RESTORE, e.obj, 0); routeEvent(e.obj); break;
      case EV_DANGER: W.g.scaleRoute(e.obj, 1.2, 1.0, e.sev, 0.9); routeEvent(e.obj); break;
      case EV_SHIPDESTROY: {
        Ship& sh = W.ships[e.obj]; if (!sh.alive) break; sh.alive = false; vector<int> orph = sh.q; sh.q.clear();
        S.invalidated += (int)orph.size(); S.recomputed += (int)orph.size(); S.unchanged += max(0, planned - (int)orph.size());
        for (int m : orph) { W.ms[m].status = M_PENDING; W.ms[m].ship = -1; }
        if (C.incremental) { sort(orph.begin(), orph.end(), [&](int a, int b) { return W.ms[a].prio > W.ms[b].prio; }); for (int m : orph) insertExact(m); flushDirty(); }
        else fullReplan(t);
        break; }
      case EV_MECH: {
        Ship& sh = W.ships[e.obj]; if (!sh.alive) break; sh.offline = max(t, sh.offline) + e.dur;
        S.invalidated += (int)sh.q.size(); S.recomputed += (int)sh.q.size(); S.unchanged += max(0, planned - (int)sh.q.size());
        if (C.incremental) { repairShips({e.obj}); flushDirty(); } else fullReplan(t);
        break; }
      case EV_EMERGENCY: case EV_NEWMISSION: {
        Mission m; int dstPlanet = e.obj;
        if (e.type == EV_EMERGENCY) {
          double amt = 50 + e.sev * 250; int bo = -1;
          auto nb = W.pgrid.nearest(W.g.x[dstPlanet], W.g.y[dstPlanet], 40, [&](int id) { return id != dstPlanet; });
          Mission pm; pm.res = R_MED; pm.amount = (float)amt; pm.capNeed = 2; pm.fleet = -1;    // probe used only for ship eligibility
          ParetoPick bestPk; int tried = 0;
          for (auto& pr : nb) { W.settle(pr.second, t); if (W.pl[pr.second].stock[R_MED] < amt * 1.2) continue;
            double dl = t + eta(pr.second, dstPlanet) * 1.8 + 12;                                // same deadline formula as the mission below
            auto fr = rt.pareto(pr.second, dstPlanet, 6, (float)amt, 1e30f, 200000);
            S.recomputed += 0; lastParetoSize = (int)fr.size();
            if (!fr.empty()) {
              ParetoPick pk = pickParetoRoute(fr, t, dl, refShipFuel(pm, pr.second), 5);
              if (bo < 0 || (bestPk.fallback && !pk.fallback) || (bestPk.fallback == pk.fallback && pk.arrive < bestPk.arrive)) { bo = pr.second; bestPk = pk; }
            }
            if (++tried >= 8) break; }
          if (bo < 0) { say("  emergency: no supplier found"); break; }
          lastParetoSize = bestPk.size; S.pareto_driven_decisions++; S.paretoPicks.push_back({bestPk.idx, bestPk.size}); if (bestPk.fallback) S.paretoFallbacks++;
          say("  emergency @t=" + to_string((int)t) + ": Pareto-driven supplier " + to_string(bo) + ", chose path " + to_string(bestPk.idx) + " of " + to_string(bestPk.size) + (bestPk.fallback ? " (min-time fallback)" : " (lowest-risk feasible)"));
          m.id = (int)W.ms.size(); m.o = bo; m.d = dstPlanet; m.res = R_MED; m.amount = (float)amt; m.release = t; m.prio = 5; m.imp = 3; m.capNeed = 2; m.src = 2;
          m.deadline = t + eta(bo, dstPlanet) * 1.8 + 12;
        } else { m = W.makeMission(e.obj, t, R, R.i(4, 5), 2); m.release = t; m.deadline = t + eta(m.o, m.d) * 2.0 + 12; m.id = (int)W.ms.size(); }
        W.ms.push_back(m); if (C.incremental) { insertExact(m.id); flushDirty(); } else fullReplan(t);
        break; }
      case EV_PRODDROP: { W.settle(e.obj, t); W.pl[e.obj].prod[e.aux] *= (float)(1 - e.sev); if (C.incremental) reforecast(e.obj, {e.aux}, t); else fullReplan(t); break; }
      case EV_POPUP: { W.settle(e.obj, t); Planet& P = W.pl[e.obj]; P.pop *= (float)(1 + e.sev); vector<int> all; for (int r = 0; r < NRES; r++) { P.cons[r] *= (float)(1 + e.sev); all.push_back(r); }
        if (C.incremental) reforecast(e.obj, all, t); else fullReplan(t); break; }
      case EV_RESUNAVAIL: {
        Unavail u; u.res = e.aux; int k = max(3, W.g.n() / 50);
        auto nb = W.pgrid.nearest(W.g.x[e.obj], W.g.y[e.obj], k, [](int) { return true; });
        for (auto& pr : nb) { int p = pr.second; W.settle(p, t); u.planets.push_back(p); float before = W.pl[p].prod[e.aux]; W.pl[p].prod[e.aux] *= (float)e.sev; u.saved.push_back(before - W.pl[p].prod[e.aux]); }
        unavail.push_back(u); pushEv(t + e.dur, SE_RESTORE, (int)unavail.size() - 1, 1);
        if (C.incremental) reforecast(unavail.back().planets, {e.aux}, t); else fullReplan(t);
        break; }
      case EV_NEWCOLONY: {
        newColonyEvents++; int id = W.g.addNode(e.px, e.py); Planet P{}; W.initPlanet(P, R, R.u(2e3, 2e4)); P.x = e.px; P.y = e.py; P.colony = true; P.kind = K_COLONY; P.lastT = t;
        for (int r = 0; r < NRES; r++) { P.prod[r] *= 0.5f; P.stock[r] *= 0.3; }
        W.pl.push_back(P); W.pgrid.insert(id, e.px, e.py);
        auto nb = W.pgrid.nearest(e.px, e.py, 5, [&](int q) { return q != id; });
        for (auto& pr : nb) W.g.addRoute(id, pr.second, World::mkArc(W.g.euclid(id, pr.second), R, false));
        newColonies++; dropNoPath();
        vector<int> all; for (int r = 0; r < NRES; r++) all.push_back(r);
        if (C.incremental) reforecast(id, all, t); else fullReplan(t);
        break; }
    }
    double dt = nowMs() - t0; S.replanMs += dt; lastEventMs = dt;
    evLog.push_back({t, e.type, e.obj, S.invalidated - inv0, S.recomputed - rec0, S.unchanged - unc0, dt});
    if (C.verbose) say("  t=" + to_string((int)t) + " event " + EV_NAME[e.type] + " handled in " + to_string(dt) + " ms");
  }
  int lastParetoSize = 0; double lastEventMs = 0;

  // ---- constraint-filtered Pareto selection: among paths that meet the deadline and the ship's fuel, pick the lowest-risk one (emergency missions) ----
  struct ParetoPick { int idx = -1, size = 0; bool fallback = false; double arrive = 0; PathInfo path; };
  static double paretoRisk(const PathInfo& p) { return p.risk * RISK_SCALE + (1.0 - p.rel) * UNREL_SCALE; }   // same risk objective the label-setting uses
  // fuel level of the nearest eligible ship (ships refuel to full at the first node they reach)
  double refShipFuel(const Mission& probe, int from) const {
    double bd = 1e300, f = 0;
    for (const Ship& sh : W.ships) { if (!eligible(sh, probe)) continue; Tail b = baseState(sh.id); double d = W.g.euclid(b.loc, from);
      if (d < bd) { bd = d; f = sh.refueled ? sh.fuelCap : sh.fuel; } }
    return f;
  }
  ParetoPick pickParetoRoute(const vector<PathInfo>& fr, double t, double deadline, double shipFuel, int prio) const {
    (void)prio;   // selection is constraint-filtered, then lowest risk; priority no longer reweights objectives
    ParetoPick pk; pk.size = (int)fr.size(); if (fr.empty()) return pk;
    int fastest = 0;
    for (int i = 1; i < (int)fr.size(); i++) if (fr[i].tmean < fr[fastest].tmean) fastest = i;
    double bestRisk = 1e300;
    for (int i = 0; i < (int)fr.size(); i++) {
      const PathInfo& p = fr[i];
      if (t + p.tmean > deadline || p.fuel > shipFuel) continue;                      // constraint filter: deadline and ship fuel
      double r = paretoRisk(p);
      bool better = false;
      if (pk.idx < 0) better = true;
      else if (r < bestRisk - 1e-9) better = true;                                    // strictly lower risk
      else if (fabs(r - bestRisk) <= 1e-9) {                                          // tie on risk: faster, then cheaper in fuel
        const PathInfo& c = fr[pk.idx];
        if (p.tmean < c.tmean - 1e-12 || (fabs(p.tmean - c.tmean) <= 1e-12 && p.fuel < c.fuel)) better = true;
      }
      if (better) { bestRisk = r; pk.idx = i; }
    }
    if (pk.idx < 0) { pk.idx = fastest; pk.fallback = true; }                          // nothing feasible: min-time path on the front
    pk.path = fr[pk.idx]; pk.arrive = t + pk.path.tmean; return pk;
  }

  void onFac(int p, int type, double t) {
    W.settle(p, t); Planet& P = W.pl[p]; const FacType& F = FAC[type]; vector<int> rs;
    for (int r = 0; r < NRES; r++) if (F.res[r] > 0) { P.prod[r] += F.res[r]; rs.push_back(r); }
    if (type == 2) P.hospital = 1; P.pop += F.pop; ecoPts += F.eco; sciPts += F.sci; S.facBuilt++;
    if (!rs.empty() && C.incremental) {          // batch: many facilities finish together; re-forecast once per resource every 6 h
      for (int r : rs) pendingFac[r].push_back(p);
      if (!flushPending) { flushPending = true; pushEv(t + 6.0, SE_FLUSH); }
    }
  }
  vector<int> pendingFac[NRES]; bool flushPending = false;
  void flushFacilities(double t) {
    flushPending = false; double t0 = nowMs();
    for (int r = 0; r < NRES; r++) {
      if (pendingFac[r].empty()) continue; vector<int> ps = pendingFac[r]; pendingFac[r].clear();
      sort(ps.begin(), ps.end()); ps.erase(unique(ps.begin(), ps.end()), ps.end()); reforecast(ps, {r}, t);
    }
    S.replanMs += nowMs() - t0;
  }

  ll simSteps = 0, budgetTick = 0;
  void simulate() {
    for (int i = 0; i < (int)W.ev.size(); i++) if (W.ev[i].t <= Tend) pushEv(W.ev[i].t, SE_DYN, i);
    if (C.retryUnserved) pushEv(24, SE_RETRY);
    while (!pq.empty()) {
      if (pq.top().t > Tend) break;
      SEv e = pq.top(); pq.pop(); now_ = e.t;
      if (C.budgetMs > 0 || C.memMB > 0) {
        if (bg.expired() || (C.budgetMs > 0 && elapsed() > C.budgetMs)) { S.timeStopped = true; S.stoppedAt = e.t; Tend = e.t; break; }   // BUDGET: every event (one event can be expensive), not every 16th
        if ((++budgetTick & 15) == 0) memGuard();
      }
      if (C.verbose && (++simSteps % 50000) == 0) say("  [sim] steps=" + to_string(simSteps) + " t=" + to_string(e.t) + " queue=" + to_string(pq.size()) + " cache=" + to_string(rcSize) + " rss=" + to_string((int)peakMemMB()) + "MB");
      switch (e.type) {
        case SE_DYN: onDyn(e.a, e.t); break;
        case SE_FREE: dispatch(e.a, e.t); break;
        case SE_LOAD: onLoad(e.a, e.b, e.t); break;
        case SE_ARRIVE: onArrive(e.a, e.b, e.t, (int)e.x); break;
        case SE_RETRY: onRetry(e.t); break;
        case SE_FAC: onFac(e.a, e.b, e.t); break;
        case SE_FLUSH: flushFacilities(e.t); break;
        case SE_RESTORE:
          if (e.b == 0) {
            bool stillBlocked = false;
            for (const DynEvent& d : W.ev) {
              if (d.t > e.t) break;
              if (d.obj != e.a) continue;
              if (d.type == EV_WORMHOLE ||
                  ((d.type == EV_BLOCK || d.type == EV_PIRATE) && d.t + d.dur > e.t)) {
                stillBlocked = true;
                break;
              }
            }
            if (!stillBlocked && !W.g.A[2 * e.a].avail) {
              W.g.setAvail(e.a, true);
              dropNoPath();
              if (C.incremental) onRoutesChanged({e.a}, e.t);
              else fullReplan(e.t);
            }
          } else if (e.a >= 0 && e.a < (int)unavail.size()) {
            Unavail& u = unavail[e.a];
            for (size_t i = 0; i < u.planets.size(); i++) {
              W.settle(u.planets[i], e.t);
              W.pl[u.planets[i]].prod[u.res] += u.saved[i];
            }
            if (!u.planets.empty()) {
              if (C.incremental) reforecast(u.planets, {u.res}, e.t);
              else fullReplan(e.t);
              u.planets.clear();
              u.saved.clear();
            }
          }
          break;
      }
    }
  }

  // ===================================================== top-level driver + scoring
  void run(const BudgetGuard* cliGuard = nullptr, double cliStartMs = 0) {
    const double planningStarted = nowMs();
    const double T0 = cliGuard ? cliStartMs : planningStarted;
    startMs = T0; inInitial = true; CT.reset();
    // Reserve time for the current event to finish and for final scoring.
    const double cleanupReserveMs = std::min(400.0, 0.20 * C.budgetMs);
    const double softBudgetSec =
        C.budgetMs > 0 ? (C.budgetMs - cleanupReserveMs) / 1000.0 : 0.0;
    bg = cliGuard ? *cliGuard : BudgetGuard(softBudgetSec, C.memMB);
    rt.guard = (C.budgetMs > 0 || C.memMB > 0) ? &bg : nullptr;
    const bool expiredOnEntry = bg.expired();
    if (!expiredOnEntry) calibrate();
    say(string("route planner: ") + (C.alt ? "A*+ALT" : "Dijkstra") + "  kappaT=" + to_string(kappaT) + "  A* search-space reduction vs Dijkstra on sampled queries = " + to_string(routeReduction) + "%");
    planFlows(0); snapshotAllocation(); vector<int> tasks;
    for (Mission& M : W.ms) if (M.status == M_PENDING) tasks.push_back(M.id);
    for (int r = 0; r < NRES; r++) { auto c = syncFlow(r, 0); tasks.insert(tasks.end(), c.begin(), c.end()); }
    say("  prediction: " + to_string(S.predictedShortages) + " predicted shortages (" + to_string((ll)S.predictedShortageUnits) + " units), " + to_string(S.flowMissions) + " proactive flow missions; flow arcs built " + to_string(flowArcsBuilt) + " of naive " + to_string(flowArcsNaive));
    if ((!cliGuard || !expiredOnEntry) && (C.memMB <= 0 || BudgetGuard::rss_mb() <= C.memMB))
      scheduleAll(tasks);
    planInfrastructure(); S.planMs = nowMs() - planningStarted; inInitial = false;
    if (C.simulate) simulate();
    finalize(T0);
  }
  void finalize(double T0) {
    for (int p = 0; p < W.g.n(); p++) W.settle(p, Tend);
    double popTot = 0, loss = 0, wsh = 0, wcons = 0;
    for (const Planet& P : W.pl) {
      popTot += P.pop; double f = 0;
      for (int r = 0; r < NRES; r++) { S.shortageUnits += P.shortage[r]; S.consumedUnits += P.consumed[r]; wsh += RES_IMP[r] * P.shortage[r]; wcons += RES_IMP[r] * P.consumed[r];
        if (RES_CRIT[r] && P.consumed[r] > 0) f = max(f, (double)P.shortage[r] / P.consumed[r]); S.producedUnits += P.prod[r] * Tend / 24.0; }
      loss += P.pop * 0.25 * (1 - 0.5 * P.hospital) * min(1.0, f);
    }
    for (int r = 0; r < NRES; r++) S.wasteUnits += W.waste[r];
    S.survival = 1.0 - loss / max(1.0, popTot); S.resSecurity = 1.0 - wsh / max(1.0, wcons);
    double wTot = 0, wGood = 0; int nm = 0;
    for (const Mission& M : W.ms) {
      double w = M.prio * M.imp;
      switch (M.status) {
        case M_DONE:
          if (M.delivered > 0 && M.amount > 0) {
            S.completedOnTime++;
            wGood += w * clamp((double)M.delivered / M.amount, 0.0, 1.0);
          } else S.unfinished++;
          break;
        case M_LATE:
          if (M.delivered > 0 && M.amount > 0) {
            S.completedLate++;
            wGood += 0.3 * w * clamp((double)M.delivered / M.amount, 0.0, 1.0);
          } else S.unfinished++;
          break;
        case M_LOST: S.failedLost++; break;
        case M_CANCEL: S.cancelled++; continue; case M_UNSERVED: S.unserved++; break; default: S.unfinished++; }
      wTot += w; nm++;
    }
    S.failedLost = 0; for (const Mission& M : W.ms) if (M.status == M_LOST) S.failedLost++;
    S.totalMissions = nm; S.missionScore = wTot > 0 ? wGood / wTot : 1;
    double totalInfraCost = 0;
    for (const KItem& item : infraK) totalInfraCost += (double)item.cost;
    double effectiveBudgetFraction = totalInfraCost > 0
      ? clamp((double)infraBudget / totalInfraCost, 0.0, 1.0) : 0.0;
    double xe = ecoPts / max(1e-9, ecoPotential * effectiveBudgetFraction);
    double xs = sciPts / max(1e-9, sciPotential * effectiveBudgetFraction);
    S.econ = xe / (1 + xe); S.sci = xs / (1 + xs); S.terr = newColonyEvents > 0 ? (double)newColonies / newColonyEvents : 1.0;
    for (const Planet& P : W.pl) { if (P.kind == K_STATION) S.nStations++; else if (P.kind == K_COLONY) S.nColonies++; else S.nPlanets++; }
    S.nFleets = W.nFleets; for (const Ship& sh : W.ships) if (sh.fleet >= 0) S.fleetShips++;
    for (const Mission& M : W.ms) if (M.fleet >= 0 && M.status != M_CANCEL) { S.fleetMissions++; if (M.status == M_DONE && M.delivered > 0) S.fleetOnTime++; }
    { string pk; for (size_t i = 0; i < S.paretoPicks.size(); i++) pk += (i ? " " : "") + to_string(S.paretoPicks[i][0]) + "/" + to_string(S.paretoPicks[i][1]);
      say("  emergency routing: pareto_driven_decisions=" + to_string(S.pareto_driven_decisions) + " (min-time fallbacks " + to_string(S.paretoFallbacks) + "); chosen idx/front size: " + (pk.empty() ? string("-") : pk)); }
    S.totalMs = nowMs() - T0; S.peakMB = peakMemMB(); S.computeSec = S.totalMs / 1000.0;
    double tcU = S.transportCost / max(1.0, S.delivered), wf = S.wasteUnits / max(1.0, S.producedUnits);
    double fail = (double)(S.failedLost + S.completedLate + S.unserved + S.unfinished) / max(1, nm), meanRisk = S.risk / max(1, S.completedOnTime + S.completedLate), fu = S.fuel / max(1.0, S.delivered);
    const ScoreW& w = C.sw;
    double good = w.surv * S.survival + w.sec * S.resSecurity + w.eco * S.econ + w.sci * S.sci + w.terr * S.terr + w.miss * S.missionScore;
    double pen = w.tc * tcU / (tcU + 40) + w.waste * wf / (wf + 0.05) + w.fail * fail + w.risk * meanRisk / (meanRisk + 0.5) + w.energy * fu / (fu + 20) + w.comp * min(1.0, S.computeSec / max(1.0, B() / 1000.0));
    S.score = clamp(w.scale * (good - pen), 0.0, 1000.0);
    if (!std::isfinite(S.score)) S.score = 0.0;
    // competition score alpha*Q - beta*T - gamma*M - delta*R; every term normalised to [0,1] (Q = reward part of the civilization score, no penalties,
    // so time/risk are not counted twice): T = wall time / time budget, M = peak RSS / memory budget (1 GB if none), R = operating cost + risk per unit
    double tn = min(1.0, S.totalMs / B()), mn = min(1.0, S.peakMB / (C.memMB > 0 ? C.memMB : 1024.0)), rn = 0.5 * tcU / (tcU + 40) + 0.5 * meanRisk / (meanRisk + 0.5);
    S.compQ = good; S.compT = tn; S.compM = mn; S.compR = rn; S.compScore = w.scale * (w.alpha * good - w.beta * tn - w.gamma * mn - w.delta * rn);
  }
};
