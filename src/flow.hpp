#pragma once
// Minimum-cost flow: successive shortest paths with potentials + negative-cycle canceling,
// and the ResourceFlow model (terminal-reduced transportation network with INCREMENTAL repair).
#include "router.hpp"

struct MCMF {
  struct E { int to; int cap; double cost; };
  vector<E> e; vector<vector<int>> g; vector<double> pot;
  ll augmentations = 0, cyclesCanceled = 0; bool truncated = false;   // truncated: last ssp() stopped early because of the budget
  static constexpr double INF = 1e300;
  int addNode() { g.emplace_back(); pot.push_back(0); return (int)g.size() - 1; }
  int addArc(int u, int v, int cap, double cost) {
    int id = (int)e.size(); e.push_back({v, cap, cost}); e.push_back({u, 0, -cost}); g[u].push_back(id); g[v].push_back(id + 1); return id;
  }
  int flow(int id) const { return e[id ^ 1].cap; }
  void push(int id, int f) { e[id].cap -= f; e[id ^ 1].cap += f; }

  // SPFA over residual graph (may contain negative arcs, but no negative cycle).
  // Returns false on a negative cycle OR (with a guard) on a budget abort; the caller checks the guard to tell them apart.
  bool initPot(int s, const BudgetGuard* bg = nullptr) {
    int n = (int)g.size(); vector<double> d(n, INF); vector<char> inq(n, 0); vector<int> cnt(n, 0); deque<int> q;
    d[s] = 0; q.push_back(s); inq[s] = 1;
    while (!q.empty()) {
      if (bg && bg->tick()) return false;   // BUDGET
      int u = q.front(); q.pop_front(); inq[u] = 0;
      for (int id : g[u]) if (e[id].cap > 0) {
        int v = e[id].to; double nd = d[u] + e[id].cost;
        if (nd < d[v] - 1e-12) { d[v] = nd; if (!inq[v]) { q.push_back(v); inq[v] = 1; if (++cnt[v] > n + 1) return false; } }
      }
    }
    for (int i = 0; i < n; i++) pot[i] = d[i] < INF ? d[i] : 0;
    return true;
  }
  // Successive shortest paths. The shortest-path search runs BACKWARDS from the sink T over reverse residual arcs and stops
  // when the source S is settled: S has one arc per supplier (10^5 of them) while the neighbourhood of T that matters is small,
  // so each augmentation costs ~ the explored region instead of O(#suppliers). Potentials: pot[v] += H - h(v) for settled v.
  pair<ll, double> ssp(int s, int t, ll limit = LLONG_MAX, const BudgetGuard* bg = nullptr, double share = 0.25) {
    int n = (int)g.size();
    BudgetGuard lim; if (bg) lim = bg->slice(share); const bool useG = bg != nullptr; ull it = 0; truncated = false;
    if (useG && lim.expired()) { truncated = true; return {0, 0.0}; }   // BUDGET: nothing augmented, flow stays valid
    if (!initPot(s, useG ? &lim : nullptr) && useG && lim.expired()) { truncated = true; return {0, 0.0}; }   // BUDGET: potentials unfinished -> do not augment
    ll fl = 0; double cost = 0; vector<double> h(n, INF); vector<int> pe(n, -1); vector<int> touched;
    while (fl < limit) {
      if (useG && lim.expired()) { truncated = true; break; }     // share of the time budget used: keep the partial flow
      for (int v : touched) h[v] = INF; touched.clear();
      priority_queue<pair<double, int>, vector<pair<double, int>>, greater<>> pq;
      h[t] = 0; touched.push_back(t); pq.push({0, t});
      while (!pq.empty()) {
        auto [d, v] = pq.top(); pq.pop();
        if (useG && lim.check(++it)) { truncated = true; break; }
        if (d > h[v] + 1e-12) continue;
        if (v == s) break;
        for (int id : g[v]) {
          int rid = id ^ 1; if (e[rid].cap <= 0) continue;     // residual arc u -> v
          int u = e[id].to; double rc = e[rid].cost + pot[u] - pot[v]; if (rc < 0) rc = 0;
          double nd = d + rc;
          if (nd < h[u] - 1e-12) { if (h[u] >= INF) touched.push_back(u); h[u] = nd; pe[u] = rid; pq.push({nd, u}); }
        }
      }
      if (truncated) break;            // unfinished search: no potential update, no augmentation => flow stays valid
      if (h[s] >= INF) break;
      double H = h[s];
      for (int v : touched) if (h[v] <= H) pot[v] += H - h[v];
      ll f = limit - fl; for (int v = s; v != t; v = e[pe[v]].to) f = min<ll>(f, e[pe[v]].cap);
      double pc = 0; for (int v = s; v != t; ) { int id = pe[v]; pc += e[id].cost; push(id, (int)f); v = e[id].to; }
      fl += f; cost += (double)f * pc; augmentations++;
    }
    return {fl, cost};
  }
  // Negative-cycle canceling (Bellman-Ford rounds + predecessor-graph cycle check after every round, which finds a
  // negative cycle in a few rounds instead of n). Restores optimality after local modifications of the network.
  // With a guard, it stops (also inside a round, which is O(E)) once the budget is gone; the flow stays valid (just possibly sub-optimal).
  int cancelCycles(const BudgetGuard* bg = nullptr) {
    int total = 0, n = (int)g.size();
    BudgetGuard lim; if (bg) lim = *bg; const bool useG = bg != nullptr;
    vector<double> d(n); vector<int> pe(n), color(n);
    while (true) {
      if (useG && lim.expired()) break;
      fill(d.begin(), d.end(), 0.0); fill(pe.begin(), pe.end(), -1); bool found = false, stop = false; vector<int> cyc;
      for (int it = 0; it <= n && !found && !stop; it++) {
        if (useG && lim.expired()) break;
        bool changed = false;
        for (int u = 0; u < n; u++) {
          if (useG && (u & 1023) == 0 && lim.expired()) { stop = true; break; }   // BUDGET: a single round is O(E)
          for (int id : g[u]) if (e[id].cap > 0) {
            int v = e[id].to; if (d[u] + e[id].cost < d[v] - 1e-9) { d[v] = d[u] + e[id].cost; pe[v] = id; changed = true; }
          }
        }
        if (stop || !changed) break;
        fill(color.begin(), color.end(), 0);
        for (int s0 = 0; s0 < n && !found; s0++) {
          if (color[s0]) continue; int x = s0;
          while (x != -1 && color[x] == 0) { color[x] = s0 + 1; x = pe[x] == -1 ? -1 : e[pe[x] ^ 1].to; }
          if (x != -1 && color[x] == s0 + 1) { int y = x; do { cyc.push_back(pe[y]); y = e[pe[y] ^ 1].to; } while (y != x); found = true; }
        }
      }
      if (!found) break;
      int f = INT_MAX; double c = 0; for (int id : cyc) { f = min(f, e[id].cap); c += e[id].cost; }
      if (c > -1e-7 || f <= 0) break;
      for (int id : cyc) push(id, f);
      total++; cyclesCanceled++;
    }
    return total;
  }
};

struct FlowParams { double penBase = 60; int kNear = 8; int kMax = 64; double cover = 1.5; double avgCap = 150; double maxCostMul = 1.0; int prof = P_CARGO; };

// Per-resource transportation model on "terminals" only (surplus and deficit planets).
// Terminal pairs are connected by their route-cost shortest path (found by bounded A*/Dijkstra exploration), which
// is the classic reduction of a min-cost transshipment problem to a transportation problem. Pairs whose shipping
// cost exceeds the shortage penalty are never created (cost-bound pruning).
class ResourceFlow {
public:
  int res; Graph& g; Router& rt; FlowParams P; MCMF mf; int S, T;
  struct Term { int planet; int amt; double pen; double deadline; int node; int srcArc; int sinkArc; int shortArc; vector<int> inc; };
  vector<Term> sup, dem; unordered_map<int, int> supIdx, demIdx;
  struct TArc { int s, d, id, cap; double ucost; vector<int> path; int synced = 0; vector<int> missions; };
  vector<TArc> arcs; unordered_map<int, vector<int>> routeArcs; unordered_map<ull, int> pairArc;
  ll naiveArcs = 0; const BudgetGuard* guard = nullptr;

  ResourceFlow(int r, Graph& G, Router& R, FlowParams p) : res(r), g(G), rt(R), P(p) { S = mf.addNode(); T = mf.addNode(); }

  ull pk(int s, int d) const { return ((ull)s << 32) | (unsigned)d; }
  void addTerm(bool isSup, int planet, int amt, double pen, double deadline,
               int storageRoom = INT_MAX) {
    Term t{planet, amt, pen, deadline, mf.addNode(), -1, -1, -1, {}};
    if (isSup) {
      t.srcArc = mf.addArc(S, t.node, amt, 0);
      supIdx[planet] = (int)sup.size();
      sup.push_back(t);
      return;
    }
    const int merge = mf.addNode();
    t.sinkArc = mf.addArc(merge, T, amt, 0);
    t.shortArc = mf.addArc(S, merge, amt, pen);
    t.srcArc = mf.addArc(t.node, merge, min(amt, storageRoom), 0);
    mf.addArc(t.node, merge, amt, max(1.0, pen));
    demIdx[planet] = (int)dem.size();
    dem.push_back(t);
  }
  int overflowArc(const Term& d) const { return d.srcArc + 2; }
  void resizeStorage(Term& d, int room) {
    const int regular = d.srcArc, overflow = overflowArc(d);
    const int delivered = mf.flow(regular) + mf.flow(overflow);
    const int kept = min(room, delivered);
    mf.e[regular].cap = room - kept;
    mf.e[regular ^ 1].cap = kept;
    mf.e[overflow].cap = d.amt - (delivered - kept);
    mf.e[overflow ^ 1].cap = delivered - kept;
    mf.e[overflow].cost = max(1.0, d.pen);
    mf.e[overflow ^ 1].cost = -mf.e[overflow].cost;
  }
  void linkRoutes(int ai) { for (int id : arcs[ai].path) routeArcs[id >> 1].push_back(ai); }
  void connect(int si, int di, const PathInfo& p) {   // create arc between supplier si and demander di if not present
    ull key = pk(si, di); if (pairArc.count(key)) return;
    TArc a; a.s = si; a.d = di; a.ucost = p.cost / P.avgCap;
    a.cap = min(sup[si].amt, dem[di].amt);   // route capacity limits a single shipment (handled when missions are routed), not total throughput
    for (int id : p.arcs) a.path.push_back(id >> 1);
    a.id = mf.addArc(sup[si].node, dem[di].node, a.cap, a.ucost);
    pairArc[key] = (int)arcs.size(); sup[si].inc.push_back((int)arcs.size()); dem[di].inc.push_back((int)arcs.size());
    arcs.push_back(a); linkRoutes((int)arcs.size() - 1);
  }
  // explore from a terminal and connect to the nearest opposite-side terminals within the cost bound
  void connectFrom(bool fromDemand, int idx) {
    int planet = fromDemand ? dem[idx].planet : sup[idx].planet;
    double maxCost = (fromDemand ? dem[idx].pen : P.penBase * 2) * P.avgCap * P.maxCostMul;
    if (!fromDemand) { double mp = 0; for (auto& d : dem) mp = max(mp, d.pen); maxCost = mp * P.avgCap * P.maxCostMul; }
    int found = 0; double covered = 0, need = fromDemand ? dem[idx].amt : sup[idx].amt;
    // demand-driven neighbourhood: keep adding the next-nearest opposite terminals until at least kNear were found AND
    // their total amount covers cover*need (or kMax reached) -> small arc set, but never starved of capacity
    rt.explore(planet, P.prof, maxCost, 1.0f, [&](int v, double c) {
      if (v == planet) return false;
      int j = -1;
      if (fromDemand) { auto it = supIdx.find(v); if (it != supIdx.end()) j = it->second; }
      else { auto it = demIdx.find(v); if (it != demIdx.end()) j = it->second; }
      if (j >= 0) {
        if (c / P.avgCap < (fromDemand ? dem[idx].pen : dem[j].pen)) {
          PathInfo p = rt.pathTo(planet, v, P.prof);
          if (fromDemand) connect(j, idx, p); else connect(idx, j, p);
          covered += fromDemand ? sup[j].amt : dem[j].amt;
        }
        ++found;
        if (found >= P.kMax || (found >= P.kNear && covered >= P.cover * need)) return true;
      }
      return false;
    });
  }
  void build(const vector<array<double, 4>>& sups, const vector<array<double, 4>>& dems,
             const vector<int>& storageRoom = {}) {  // {planet, amt, pen, deadline}
    for (auto& s : sups) addTerm(true, (int)s[0], (int)s[1], 0, 0);
    for (size_t j = 0; j < dems.size(); ++j) {
      const auto& d = dems[j];
      addTerm(false, (int)d[0], (int)d[1], d[2], d[3], storageRoom.empty() ? INT_MAX : storageRoom[j]);
    }
    naiveArcs = (ll)sup.size() * dem.size();
    for (int j = 0; j < (int)dem.size(); j++) {
      if (guard && guard->expired()) break;   // BUDGET: unconnected demands keep their shortage arc, so the flow stays valid
      connectFrom(true, j);
    }
  }
  ll solve() { auto r = mf.ssp(S, T, LLONG_MAX, guard); return r.first; }

  // ------------ greedy transportation (fast, approximate) -------------
  void solveGreedy() {
    vector<int> ord(dem.size()); iota(ord.begin(), ord.end(), 0);
    sort(ord.begin(), ord.end(), [&](int a, int b) { return dem[a].deadline < dem[b].deadline; });
    bool out = false; ull cnt = 0;
    for (int j : ord) {
      Term& d = dem[j];
      if (!out && (++cnt & 255) == 0 && guard && guard->expired()) out = true;   // BUDGET: remaining demands go straight to their shortage arc
      if (!out) {
        vector<int> inc = d.inc;
        sort(inc.begin(), inc.end(), [&](int a, int b) { return arcs[a].ucost < arcs[b].ucost; });
        for (int ai : inc) {
          TArc& a = arcs[ai]; if (a.ucost >= d.pen) break;
          int rem = mf.e[d.sinkArc].cap; if (rem <= 0) break;
          int f = min({rem, mf.e[sup[a.s].srcArc].cap, mf.e[a.id].cap, mf.e[d.srcArc].cap});
          if (f <= 0) continue;
          mf.push(d.srcArc, f);
          mf.push(sup[a.s].srcArc, f); mf.push(a.id, f); mf.push(d.sinkArc, f);
        }
      }
      int rem = mf.e[d.sinkArc].cap; if (rem > 0) { mf.push(d.shortArc, rem); mf.push(d.sinkArc, rem); }
    }
  }

  // ------------ queries -------------
  double totalCost() const {
    double c = 0; for (auto& a : arcs) c += a.ucost * mf.flow(a.id);
    for (const auto& d : dem) {
      const int overflow = overflowArc(d);
      c += d.pen * mf.flow(d.shortArc) + mf.e[overflow].cost * mf.flow(overflow);
    }
    return c;
  }
  ll shipped() const { ll s = 0; for (auto& a : arcs) s += mf.flow(a.id); return s; }
  ll shortage() const { ll s = 0; for (auto& d : dem) s += mf.flow(d.shortArc); return s; }
  ll totalDemand() const { ll s = 0; for (auto& d : dem) s += d.amt; return s; }

  // ------------ incremental repair -------------
  void cancelArcFlow(int ai, int amt) {
    TArc& a = arcs[ai];
    Term& d = dem[a.d];
    const int overflow = overflowArc(d), wasted = min(amt, mf.flow(overflow));
    mf.push(overflow, -wasted);
    mf.push(d.srcArc, -(amt - wasted));
    mf.push(sup[a.s].srcArc, -amt);
    mf.push(a.id, -amt);
    mf.push(d.sinkArc, -amt);
  }
  void reoptimize() {
    if (guard) { BudgetGuard g0 = *guard; if (g0.expired()) return; }   // out of budget: keep the current (valid, possibly sub-optimal) flow
    mf.cancelCycles(guard); mf.ssp(S, T, LLONG_MAX, guard);
  }
  // A route changed: re-route only the terminal pairs whose stored path used it, cancel their flow, re-optimise locally.
  // NOTE: after the budget has tripped, rt.route() returns "no path" for aborted searches, which disables the pair (cap 0).
  // Do not keep using a flow after the guard tripped.
  int invalidateRoute(int route) {
    auto it = routeArcs.find(route); if (it == routeArcs.end()) return 0;
    vector<int> list = it->second; routeArcs.erase(it);
    sort(list.begin(), list.end()); list.erase(unique(list.begin(), list.end()), list.end());
    int touched = 0;
    for (int ai : list) {
      TArc& a = arcs[ai];
      if (find(a.path.begin(), a.path.end(), route) == a.path.end()) continue;   // stale index entry
      touched++;
      int fl = mf.flow(a.id); if (fl > 0) cancelArcFlow(ai, fl);
      RouteReq q; q.s = dem[a.d].planet; q.t = sup[a.s].planet; q.prof = P.prof; q.minCap = 1.0f;
      PathInfo p = rt.route(q);
      a.path.clear();
      if (!p.ok) { a.cap = 0; a.ucost = 1e6; }
      else {
        a.ucost = p.cost / P.avgCap; a.cap = min(sup[a.s].amt, dem[a.d].amt);
        for (int id : p.arcs) a.path.push_back(id >> 1);
        linkRoutes(ai);
      }
      mf.e[a.id].cap = a.cap; mf.e[a.id ^ 1].cap = 0; mf.e[a.id].cost = a.ucost; mf.e[a.id ^ 1].cost = -a.ucost;
    }
    if (touched) reoptimize();
    return touched;
  }
  void reduceInflow(int j, int excess) {
    Term& d = dem[j];
    int sf = mf.flow(d.shortArc), r = min(sf, excess);
    if (r > 0) { mf.push(d.shortArc, -r); mf.push(d.sinkArc, -r); excess -= r; }
    vector<int> inc = d.inc; sort(inc.begin(), inc.end(), [&](int a, int b) { return arcs[a].ucost > arcs[b].ucost; });
    for (int ai : inc) { if (excess <= 0) break; int fl = mf.flow(arcs[ai].id); int c = min(fl, excess); if (c > 0) { cancelArcFlow(ai, c); excess -= c; } }
  }
  void reduceOutflow(int i, int excess) {
    Term& u = sup[i]; vector<int> inc = u.inc; sort(inc.begin(), inc.end(), [&](int a, int b) { return arcs[a].ucost > arcs[b].ucost; });
    for (int ai : inc) { if (excess <= 0) break; int fl = mf.flow(arcs[ai].id); int c = min(fl, excess); if (c > 0) { cancelArcFlow(ai, c); excess -= c; } }
  }
  // Demand of a planet changed (new/changed shortage forecast). amt<=0 removes it.
  void setDemand(int planet, int amt, double pen, double deadline, bool reopt = true,
                 int storageRoom = INT_MAX) {
    auto it = demIdx.find(planet);
    if (it == demIdx.end()) {
      if (amt <= 0) return;
      addTerm(false, planet, amt, pen, deadline, storageRoom); connectFrom(true, (int)dem.size() - 1);
    } else {
      int j = it->second; Term& d = dem[j]; int old = d.amt; d.pen = pen; d.deadline = deadline;
      if (amt < old) {
        int fl = mf.flow(d.sinkArc); if (fl > amt) reduceInflow(j, fl - amt);
        mf.e[d.sinkArc].cap = amt - mf.flow(d.sinkArc); mf.e[d.shortArc].cap = amt - mf.flow(d.shortArc);
        for (int ai : d.inc) { TArc& a = arcs[ai]; mf.e[a.id].cap = min(a.cap, amt) - mf.flow(a.id); if (mf.e[a.id].cap < 0) mf.e[a.id].cap = 0; }
      } else if (amt > old) {
        mf.e[d.sinkArc].cap += amt - old; mf.e[d.shortArc].cap += amt - old;
      }
      mf.e[d.shortArc].cost = pen; mf.e[d.shortArc ^ 1].cost = -pen;
      d.amt = amt;
      resizeStorage(d, min(amt, storageRoom));
    }
    if (reopt) reoptimize();
  }
  void setSupply(int planet, int amt, bool reopt = true) {
    auto it = supIdx.find(planet);
    if (it == supIdx.end()) { if (amt <= 0) return; addTerm(true, planet, amt, 0, 0); connectFrom(false, (int)sup.size() - 1); }
    else {
      int i = it->second; Term& u = sup[i]; int old = u.amt;
      if (amt < old) { int fl = mf.flow(u.srcArc); if (fl > amt) reduceOutflow(i, fl - amt); mf.e[u.srcArc].cap = amt - mf.flow(u.srcArc); }
      else mf.e[u.srcArc].cap += amt - old;
      u.amt = amt;
    }
    if (reopt) reoptimize();
  }
};

// Exact baseline: min-cost transshipment on the FULL galaxy graph (used only on small/medium instances).
// Runs unguarded: never call it on the extreme preset or with a budget.
struct FullGraphResult { double cost = 0; ll shipped = 0, shortage = 0; double ms = 0; ll arcs = 0; };
inline FullGraphResult fullGraphTransship(Graph& g, const vector<array<double, 4>>& sups, const vector<array<double, 4>>& dems, const FlowParams& P) {
  double t0 = nowMs(); FullGraphResult R; MCMF mf; int N = g.n();
  for (int i = 0; i < N + 2; i++) mf.addNode(); int S = N, T = N + 1;
  for (int r = 0; r < g.routes(); r++) {
    const Arc& a = g.A[2 * r]; if (!a.avail) continue; double c = g.cost(a, P.prof) / P.avgCap;
    mf.addArc(g.from(2 * r), a.to, 1 << 29, c); mf.addArc(a.to, g.from(2 * r), 1 << 29, c); R.arcs += 2;   // per-shipment capacity semantics => no aggregate limit
  }
  vector<int> shortArc; ll totalDem = 0;
  for (auto& s : sups) mf.addArc(S, (int)s[0], (int)s[1], 0);
  for (auto& d : dems) { mf.addArc((int)d[0], T, (int)d[1], 0); shortArc.push_back(mf.addArc(S, (int)d[0], (int)d[1], d[2])); totalDem += (ll)d[1]; }
  auto r = mf.ssp(S, T); R.cost = r.second; R.shipped = r.first;
  for (int id : shortArc) R.shortage += mf.flow(id);
  R.shipped = totalDem - R.shortage; R.ms = nowMs() - t0; return R;
}