// src/router.hpp
#pragma once
// Multi-objective route planning: Dijkstra (baseline), A* with ALT landmark heuristic
// (lazy-invalidated under dynamic graph changes), bounded exploration, and Pareto label-setting.
#include "graph.hpp"

struct PathInfo {
  bool ok = false;
  double cost = 0, dist = 0, time = 0, fuel = 0, risk = 0, rel = 1, tmean = 0, tvar = 0, minCap = 1e18, maxLegFuel = 0;
  vector<int> arcs;   // arc ids in travel order
};
struct RouteReq { int s = 0, t = 0; int prof = P_BALANCED; float minCap = 0; float maxFuelLeg = 1e30f; };

// Flat 4-ary min-heap over (key, value) pairs, used in place of std::priority_queue for the A*/Dijkstra
// inner loops. Semantics (push/pop/top/empty) are identical to the priority_queue<pair<double,int>,...,greater<>>
// it replaces: pop always returns the pair with the smallest .first. A 4-ary heap does fewer comparisons per
// level than a binary heap for this access pattern (push/pop-heavy, no arbitrary erase), which is the only
// operation profile these loops need.
template <class K, class V>
struct FlatHeap4 {
  vector<pair<K, V>> d;
  explicit FlatHeap4(size_t reserve = 0) { if (reserve) d.reserve(reserve); }
  bool empty() const { return d.empty(); }
  size_t size() const { return d.size(); }
  void clear() { d.clear(); }
  inline void push(const pair<K, V>& kv) {
    d.push_back(kv);
    size_t i = d.size() - 1;
    while (i > 0) {
      size_t p = (i - 1) >> 2;
      if (d[p].first <= d[i].first) break;
      std::swap(d[p], d[i]); i = p;
    }
  }
  inline pair<K, V> top() const { return d[0]; }
  inline void pop() {
    d[0] = d.back(); d.pop_back();
    size_t n = d.size(), i = 0;
    while (true) {
      size_t c0 = 4 * i + 1; if (c0 >= n) break;
      size_t best = c0, end = min(n, c0 + 4);
      for (size_t c = c0 + 1; c < end; c++) if (d[c].first < d[best].first) best = c;
      if (d[best].first >= d[i].first) break;
      std::swap(d[i], d[best]); i = best;
    }
  }
};

class Router {
public:
  Graph& g;
  bool useALT = true; int K = 8; int rebuildAfter = 48;
  struct ALT { vector<vector<float>> d; vector<int> lm; bool built = false; bool aborted = false; ull dec = 0; int n = 0; int dirtyQ = 0; };
  ALT alt[NPROF];
  ll altBuilds = 0; double altBuildMs = 0; ll dirtyFallbacks = 0;
  const BudgetGuard* guard = nullptr; double altShare = 0.15; int bigV = 50000, bigK = 4;
  ll budgetAborts = 0;   // BUDGET: number of searches cut short by the guard (callers use it to tell "aborted" from "no path")
  double eucK[NPROF] = {}; ull eucDec[NPROF] = {}; bool eucOk[NPROF] = {};
  vector<double> gs; vector<int> par; vector<unsigned> st; unsigned cur = 0;
  static constexpr float INF = 1e30f;

  // Flat unordered_map route cache, keyed by packRouteKey(from, to, prof, capClass, tankClass).
  // Pre-reserved to 65536 buckets to avoid rehashing during warm-up; replaces the previous
  // tuple<int,int,float>-keyed std::map (ordered-map insert/lookup is O(log n) with pointer-chasing
  // node allocations; this cache is purely an opaque uint64_t -> PathInfo store with no ordering
  // requirement, so unordered_map's O(1) average lookup is a strict improvement here).
  unordered_map<uint64_t, PathInfo> routeCache;
  Router(Graph& G) : g(G) { routeCache.reserve(65536); }

  void ensure() { size_t n = g.n(); if (gs.size() < n) { gs.resize(n); par.resize(n); st.resize(n, 0); } }

  // ---------- full single-source Dijkstra (landmark preprocessing) ----------
  bool sssp(int src, int prof, vector<float>& out, const BudgetGuard* bg = nullptr) {   // false = aborted by budget
    int n = g.n(); out.assign(n, INF);
    vector<double> dd(n, 1e300); ull it = 0;
    FlatHeap4<double, int> pq(256);
    dd[src] = 0; pq.push({0, src});
    while (!pq.empty()) {
      auto [d, u] = pq.top(); pq.pop();
      if (bg && bg->check(++it)) return false;
      if (d > dd[u]) continue;
      for (int id : g.adj[u]) {
        const Arc& a = g.A[id]; if (!a.avail) continue;
        double nd = d + g.cost(a, prof);
        if (nd < dd[a.to]) { dd[a.to] = nd; pq.push({nd, a.to}); }
      }
    }
    for (int v = 0; v < n; v++) if (dd[v] < 1e299) out[v] = (float)dd[v];
    return true;
  }

  // ---------- ALT landmarks: farthest-point selection (k capped at 4 for V >= 50000; aborts at 15 % of the time budget) ----------
  void buildALT(int prof) {
    double t0 = nowMs(); ALT& a = alt[prof]; int n = g.n();
    a.d.clear(); a.lm.clear();
    const int kk = (n >= bigV) ? min(K, bigK) : K;
    BudgetGuard slice; const BudgetGuard* bg = nullptr; if (guard) { slice = guard->slice(altShare); bg = &slice; }
    auto bail = [&]() { a.d.clear(); a.lm.clear(); a.built = false; a.aborted = true; altBuildMs += nowMs() - t0; };
    vector<float> mind(n, INF), tmp;
    if (!sssp(0, prof, tmp, bg)) { bail(); return; }
    int next = 0; float best = -1;
    for (int v = 0; v < n; v++) if (tmp[v] < INF && tmp[v] > best) { best = tmp[v]; next = v; }
    #pragma GCC unroll 8
    for (int k = 0; k < kk && k < n; k++) {
      if (!sssp(next, prof, tmp, bg)) { bail(); return; }
      a.lm.push_back(next); a.d.push_back(tmp);
      best = -1; int nn = next;
      for (int v = 0; v < n; v++) { mind[v] = min(mind[v], tmp[v]); if (mind[v] < INF && mind[v] > best) { best = mind[v]; nn = v; } }
      next = nn;
    }
    a.built = true; a.aborted = false; a.dec = g.decVersion; a.n = n; a.dirtyQ = 0; altBuilds++; altBuildMs += nowMs() - t0;
  }
  // Landmark bounds stay admissible while arc costs only increase. If something got cheaper (decVersion changed)
  // we fall back to plain Dijkstra for `rebuildAfter` queries, then rebuild (amortised lazy rebuild).
  // If preprocessing was aborted by the budget, return nullptr for good: search() then uses the Euclidean heuristic.
  const ALT* prepare(int prof) {
    ALT& a = alt[prof];
    if (a.aborted) return nullptr;
    if (!a.built) { buildALT(prof); return a.built ? &a : nullptr; }
    if (a.dec == g.decVersion && a.n == g.n()) return &a;
    if (++a.dirtyQ >= rebuildAfter) { buildALT(prof); return a.built ? &a : nullptr; }
    dirtyFallbacks++; return nullptr;
  }
  // Admissible + consistent Euclidean fallback: k = min over available arcs of cost/length, so cost(path) >= k * euclid(s,t).
  double eucScale(int prof) {
    if (eucOk[prof] && eucDec[prof] == g.decVersion) return eucK[prof];
    double k = 1e300;
    for (int id = 0; id < (int)g.A.size(); id++) {
      if (guard && (id & 4095) == 0 && guard->expired()) return 0.0;   // BUDGET: h = 0 is admissible; result is not cached
      const Arc& a = g.A[id]; if (!a.avail) continue;
      double e = g.euclid(g.from(id), a.to); if (e < 1e-9) continue;
      k = min(k, g.cost(a, prof) / e);
    }
    eucK[prof] = k < 1e299 ? max(0.0, k) * 0.9999 : 0.0; eucDec[prof] = g.decVersion; eucOk[prof] = true;
    return eucK[prof];
  }
  inline double hAlt(const ALT& a, int v, int t) const {
    double b = 0;
    for (size_t k = 0; k < a.d.size(); k++) {
      float dv = a.d[k][v], dt = a.d[k][t];
      if (dv >= INF || dt >= INF) continue;
      double x = fabs((double)dt - (double)dv); if (x > b) b = x;
    }
    return b * 0.9999;
  }

  PathInfo evaluate(const vector<int>& arcs, int prof) const {
    PathInfo r; r.ok = true; r.arcs = arcs;
    for (int id : arcs) {
      const Arc& a = g.A[id];
      r.cost += g.cost(a, prof); r.dist += a.dist; r.time += a.time; r.fuel += a.fuel; r.risk += a.risk; r.rel *= a.rel;
      r.tmean += Graph::tmean(a); double sd = (a.thi - a.tlo) / 6.0; r.tvar += sd * sd; r.minCap = min(r.minCap, (double)a.cap); r.maxLegFuel = max(r.maxLegFuel, (double)a.fuel);
    }
    return r;
  }

  // ---------- point-to-point search (A* if allowAlt, else Dijkstra) ----------
  // With a guard: an aborted search returns ok == false and increments budgetAborts (compare it before/after to tell abort from "no path").
  PathInfo search(const RouteReq& q, bool allowAlt) {
    ensure(); PathInfo res;
    if (q.s == q.t) { res.ok = true; return res; }
    if (guard && guard->expired()) { budgetAborts++; return res; }   // BUDGET
    const ALT* A = nullptr; if (allowAlt && useALT) A = prepare(q.prof);
    double ek = (!A && allowAlt && useALT && alt[q.prof].aborted) ? eucScale(q.prof) : 0.0;   // budget-aborted ALT => Euclidean heuristic
    auto H = [&](int v) { return A ? hAlt(*A, v, q.t) : ek * g.euclid(v, q.t); };
    ++cur; if (cur == 0) { fill(st.begin(), st.end(), 0u); cur = 1; }
    struct QE { double f, g; int v; };
    FlatHeap4<double, QE> pq(256);
    gs[q.s] = 0; par[q.s] = -1; st[q.s] = cur; pq.push({H(q.s), {H(q.s), 0.0, q.s}});
    bool found = false;
    while (!pq.empty()) {
      if (guard && guard->tick()) { budgetAborts++; return res; }   // BUDGET: report "no route"
      QE e = pq.top().second; pq.pop();
      if (e.g > gs[e.v] + 1e-12) continue;
      CT.nodesExplored++;
      if (e.v == q.t) { found = true; break; }
      for (int id : g.adj[e.v]) {
        const Arc& a = g.A[id];
        if (!a.avail || a.cap < q.minCap || a.fuel > q.maxFuelLeg) continue;
        double ng = e.g + g.cost(a, q.prof); int v = a.to;
        if (st[v] != cur || ng < gs[v] - 1e-12) { st[v] = cur; gs[v] = ng; par[v] = id; double f = ng + H(v); pq.push({f, {f, ng, v}}); }
      }
    }
    if (!found) return res;
    vector<int> arcs; for (int v = q.t; v != q.s; v = g.from(par[v])) arcs.push_back(par[v]);
    reverse(arcs.begin(), arcs.end());
    return evaluate(arcs, q.prof);
  }
  PathInfo route(const RouteReq& q) { return search(q, true); }
  PathInfo dijkstra(const RouteReq& q) { return search(q, false); }

  // ---------- bounded exploration from src; visit(v,cost) returns true to stop ----------
  template <class F> void explore(int src, int prof, double maxCost, float minCap, F visit) {
    ensure();
    if (guard && guard->expired()) { budgetAborts++; return; }   // BUDGET
    ++cur; if (cur == 0) { fill(st.begin(), st.end(), 0u); cur = 1; }
    FlatHeap4<double, int> pq(256);
    gs[src] = 0; par[src] = -1; st[src] = cur; pq.push({0, src});
    while (!pq.empty()) {
      if (guard && guard->tick()) { budgetAborts++; break; }   // BUDGET: callers keep whatever was visited so far
      auto [d, u] = pq.top(); pq.pop();
      if (d > gs[u] + 1e-12) continue;
      if (d > maxCost) break;
      CT.nodesExplored++;
      if (visit(u, d)) break;
      for (int id : g.adj[u]) {
        const Arc& a = g.A[id]; if (!a.avail || a.cap < minCap) continue;
        double nd = d + g.cost(a, prof); if (nd > maxCost) continue; int v = a.to;
        if (st[v] != cur || nd < gs[v] - 1e-12) { st[v] = cur; gs[v] = nd; par[v] = id; pq.push({nd, v}); }
      }
    }
  }
  // path src->v from the parent pointers of the last explore() (v must have been settled)
  PathInfo pathTo(int src, int v, int prof) const {
    vector<int> arcs; for (int x = v; x != src; x = g.from(par[x])) arcs.push_back(par[x]);
    reverse(arcs.begin(), arcs.end()); return evaluate(arcs, prof);
  }

  // ---------- Pareto (time, fuel, risk) label-setting with dominance + per-node label cap ----------
  vector<PathInfo> pareto(int s, int t, int maxLab = 6, float minCap = 0, float maxFuel = 1e30f, ll labelLimit = 3000000) {
    if (guard && guard->expired()) { budgetAborts++; return {}; }   // BUDGET
    struct Lab { double a, b, c; int v, par, arc; bool dead; };
    vector<Lab> L; unordered_map<int, vector<int>> at; vector<int> tg;
    FlatHeap4<double, int> pq(1024);
    L.push_back({0, 0, 0, s, -1, -1, false}); at[s].push_back(0); pq.push({0, 0});
    auto dom = [](const Lab& x, double a, double b, double c) { return x.a <= a && x.b <= b && x.c <= c; };
    while (!pq.empty() && (ll)L.size() < labelLimit) {
      if (guard && guard->tick()) { budgetAborts++; break; }   // BUDGET: targets found so far are complete, valid paths
      int i = pq.top().second; pq.pop();
      if (L[i].dead) continue;
      CT.statesExplored++;
      Lab cu = L[i]; int u = cu.v; if (u == t) continue;
      for (int id : g.adj[u]) {
        const Arc& a = g.A[id]; if (!a.avail || a.cap < minCap || a.fuel > maxFuel) continue;
        double na = cu.a + Graph::tmean(a), nb = cu.b + a.fuel, nc = cu.c + a.risk * RISK_SCALE + (1.0 - a.rel) * UNREL_SCALE;
        bool d = false;
        for (int ti : tg) if (!L[ti].dead && dom(L[ti], na, nb, nc)) { d = true; break; }
        if (d) { CT.pruned++; continue; }
        auto& lst = at[a.to];
        for (int j : lst) if (!L[j].dead && dom(L[j], na, nb, nc)) { d = true; break; }
        if (d) { CT.pruned++; continue; }
        for (int j : lst) if (!L[j].dead && na <= L[j].a && nb <= L[j].b && nc <= L[j].c) L[j].dead = true;
        lst.erase(remove_if(lst.begin(), lst.end(), [&](int j) { return L[j].dead; }), lst.end());
        if ((int)lst.size() >= maxLab) { CT.pruned++; continue; }   // approximation: bounded front per node
        L.push_back({na, nb, nc, a.to, i, id, false});
        int ni = (int)L.size() - 1; lst.push_back(ni);
        if (a.to == t) {
          tg.push_back(ni);
          for (int tj : tg) if (tj != ni && !L[tj].dead && dom(L[ni], L[tj].a, L[tj].b, L[tj].c)) L[tj].dead = true;
        }
        pq.push({na + nb + nc, ni});
      }
    }
    vector<PathInfo> out;
    for (int ti : tg) if (!L[ti].dead) {
      vector<int> arcs; for (int x = ti; L[x].par != -1; x = L[x].par) arcs.push_back(L[x].arc);
      reverse(arcs.begin(), arcs.end()); out.push_back(evaluate(arcs, P_BALANCED));
    }
    sort(out.begin(), out.end(), [](const PathInfo& a, const PathInfo& b) { return a.tmean < b.tmean; });
    return out;
  }

  // ---------- flat unordered_map route cache key packing ----------
  // Packs (from, to, prof, capClass, tankClass) into a single uint64_t for use as the unordered_map key
  // above, replacing the tuple<int,int,float>-keyed std::map buckets. from/to are node ids: given the
  // bit widths below (24 bits each) this supports graphs up to ~16.7M nodes, well beyond realistic use
  // here; prof, capClass and tankClass are small bounded enums/bucket indices. Layout (low to high bits):
  // [capClass:4][tankClass:4][prof:8][to:24][from:24] - capClass/tankClass are expected to be small
  // discretized buckets (e.g. capacity/fuel quantized into classes by the caller), not raw floats, so
  // exact float equality concerns from the original tuple<...,float> key no longer apply: the caller
  // discretizes capacity/fuel into these bucket indices before calling, same as `bucket` did previously.
  static inline uint64_t packRouteKey(int from, int to, int prof, int capClass, int tankClass) {
    return (uint64_t)(uint32_t)(from & 0xFFFFFF) << 40
         | (uint64_t)(uint32_t)(to & 0xFFFFFF) << 16
         | (uint64_t)(uint32_t)(prof & 0xFF) << 8
         | (uint64_t)(uint32_t)(tankClass & 0xF) << 4
         | (uint64_t)(uint32_t)(capClass & 0xF);
  }
};
