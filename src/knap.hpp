#pragma once
// 0/1 knapsack family for infrastructure selection: greedy (2-approx), exact DP, core-DP, branch & bound.
#include "common.hpp"

struct KItem { int id; ll cost; double val; };
struct KRes { double val = 0; ll cost = 0; vector<int> take; double states = 0; double naive = 0; double ms = 0; string alg; };

inline KRes ksGreedy(const vector<KItem>& it, ll B) {
  double t0 = nowMs(); KRes r; r.alg = "greedy"; int n = (int)it.size();
  vector<int> idx(n); iota(idx.begin(), idx.end(), 0);
  sort(idx.begin(), idx.end(), [&](int a, int b) { return it[a].val * it[b].cost > it[b].val * it[a].cost; });
  ll c = 0; double v = 0;
  for (int i : idx) if (c + it[i].cost <= B) { c += it[i].cost; v += it[i].val; r.take.push_back(it[i].id); }
  double bs = 0; int bi = -1;
  for (int i = 0; i < n; i++) if (it[i].cost <= B && it[i].val > bs) { bs = it[i].val; bi = i; }
  if (bs > v) { r.take = {it[bi].id}; v = bs; c = it[bi].cost; }   // max(greedy, best single item) >= OPT/2
  r.val = v; r.cost = c; r.states = n; r.naive = n; r.ms = nowMs() - t0; return r;
}

inline KRes ksDP(const vector<KItem>& it, ll B, ll gran = 1) {
  double t0 = nowMs(); KRes r; r.alg = gran > 1 ? "dp(scaled)" : "dp"; int n = (int)it.size();
  ll Bp = B / gran; vector<ll> w(n); for (int i = 0; i < n; i++) w[i] = max<ll>(1, (it[i].cost + gran - 1) / gran);  // round costs UP => feasible
  vector<double> best(Bp + 1, 0.0); vector<uint64_t> keep((((ull)n * (Bp + 1)) + 63) / 64, 0);
  for (int i = 0; i < n; i++) {
    if (w[i] > Bp) continue;
    for (ll c = Bp; c >= w[i]; c--) {
      double nv = best[c - w[i]] + it[i].val;
      if (nv > best[c]) { best[c] = nv; ull b = (ull)i * (Bp + 1) + c; keep[b >> 6] |= 1ULL << (b & 63); }
    }
  }
  ll c = Bp;
  for (int i = n - 1; i >= 0; i--) { ull b = (ull)i * (Bp + 1) + c; if (keep[b >> 6] >> (b & 63) & 1ULL) { r.take.push_back(it[i].id); r.val += it[i].val; r.cost += it[i].cost; c -= w[i]; } }
  r.states = (double)n * (Bp + 1); r.naive = r.states; r.ms = nowMs() - t0; return r;
}

// Core heuristic (Pisinger): items far from the LP split item are fixed greedily, DP only on a window around it.
inline KRes ksCore(const vector<KItem>& it, ll B, int coreSize, ll gran = 1) {
  double t0 = nowMs(); int n = (int)it.size();
  vector<int> idx(n); iota(idx.begin(), idx.end(), 0);
  sort(idx.begin(), idx.end(), [&](int a, int b) { return it[a].val * it[b].cost > it[b].val * it[a].cost; });
  ll c = 0; int s = 0; while (s < n && c + it[idx[s]].cost <= B) { c += it[idx[s]].cost; s++; }
  int lo = max(0, s - coreSize / 2), hi = min(n, s + coreSize / 2);
  KRes r; r.alg = "core-dp"; ll fixedCost = 0; double fixedVal = 0;
  for (int i = 0; i < lo; i++) { fixedCost += it[idx[i]].cost; fixedVal += it[idx[i]].val; r.take.push_back(it[idx[i]].id); }
  vector<KItem> core; for (int i = lo; i < hi; i++) core.push_back(it[idx[i]]);
  KRes d = ksDP(core, B - fixedCost, gran);
  for (int id : d.take) r.take.push_back(id);
  r.val = fixedVal + d.val; r.cost = fixedCost + d.cost; r.states = d.states; r.naive = (double)n * (double)(B / gran + 1);
  r.ms = nowMs() - t0; return r;
}

struct KBB {
  const vector<KItem>& it; vector<int> ord; vector<double> pv; vector<ll> pc; ll B; double best = 0; vector<char> cur, bestSel;
  ll nodes = 0, nodeLimit; int n; bool aborted = false; ll prunedN = 0;
  KBB(const vector<KItem>& I, ll B_, ll lim) : it(I), B(B_), nodeLimit(lim) {}
  double ub(int i, ll cap, double val) {   // fractional relaxation bound via prefix sums + binary search
    ll target = pc[i] + cap;
    int j = int(upper_bound(pc.begin() + i, pc.end(), target) - pc.begin()) - 1;  // largest j with pc[j] <= target
    double v = val + pv[j] - pv[i];
    if (j < n) { ll rem = target - pc[j]; v += it[ord[j]].val * (double)rem / (double)it[ord[j]].cost; }
    return v;
  }
  void dfs(int i, ll cap, double val) {
    if (aborted) return;
    if (++nodes > nodeLimit) { aborted = true; return; }
    if (val > best + 1e-12) { best = val; bestSel = cur; }
    if (i == n) return;
    if (ub(i, cap, val) <= best + 1e-9) { prunedN++; return; }
    const KItem& x = it[ord[i]];
    if (x.cost <= cap) { cur[i] = 1; dfs(i + 1, cap - x.cost, val + x.val); cur[i] = 0; }
    dfs(i + 1, cap, val);
  }
};
inline KRes ksBB(const vector<KItem>& it, ll B, ll nodeLimit = 5000000) {
  double t0 = nowMs(); int n = (int)it.size(); KBB bb(it, B, nodeLimit); bb.n = n;
  bb.ord.resize(n); iota(bb.ord.begin(), bb.ord.end(), 0);
  sort(bb.ord.begin(), bb.ord.end(), [&](int a, int b) { return it[a].val * it[b].cost > it[b].val * it[a].cost; });
  bb.pv.assign(n + 1, 0); bb.pc.assign(n + 1, 0);
  for (int i = 0; i < n; i++) { bb.pv[i + 1] = bb.pv[i] + it[bb.ord[i]].val; bb.pc[i + 1] = bb.pc[i] + it[bb.ord[i]].cost; }
  bb.cur.assign(n, 0); bb.bestSel.assign(n, 0);
  KRes g = ksGreedy(it, B); bb.best = g.val * 0.999999;   // warm start incumbent
  bb.dfs(0, B, 0);
  KRes r; r.alg = bb.aborted ? "b&b(limit)" : "b&b"; r.states = (double)bb.nodes; r.naive = pow(2.0, min(n, 1000));
  bool any = false; for (int i = 0; i < n; i++) if (bb.bestSel[i]) { any = true; r.take.push_back(it[bb.ord[i]].id); r.val += it[bb.ord[i]].val; r.cost += it[bb.ord[i]].cost; }
  if (!any || r.val < g.val) { r.take = g.take; r.val = g.val; r.cost = g.cost; }
  r.ms = nowMs() - t0; return r;
}
