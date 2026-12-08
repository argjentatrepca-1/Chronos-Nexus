#pragma once
// Dynamic weighted graph (galaxy) + spatial grid.
#include "common.hpp"

struct Arc {            // one direction of a route
  int to;
  float dist, time, fuel, risk, cap, rel, tlo, thi;  // time = modal travel time, [tlo,thi] = range
  bool avail = true;
  bool worm = false;
};

// Mission "personalities": weights of the scalarised multi-objective route cost.
enum Profile { P_CARGO = 0, P_URGENT = 1, P_BALANCED = 2, P_SAFE = 3, NPROF = 4 };
struct Weights { double wd, wf, wt, wr, wu; };
inline const Weights PW[NPROF] = {
  {0.30, 1.00, 0.20, 0.50, 0.50},   // cargo: fuel / cost driven
  {0.05, 0.10, 1.50, 1.00, 1.00},   // urgent (medical): time + safety
  {0.50, 0.50, 0.50, 0.50, 0.50},   // balanced
  {0.10, 0.10, 0.30, 2.00, 2.00}};  // safe: risk + reliability
constexpr double RISK_SCALE = 100.0, UNREL_SCALE = 100.0;

struct Graph {
  vector<float> x, y;
  vector<vector<int>> adj;   // arc ids leaving each node
  vector<Arc> A;             // arcs 2r (u->v) and 2r+1 (v->u) belong to route r
  ull decVersion = 0;        // bumped whenever some arc cost may have DECREASED (invalidates ALT bounds)
  ull version = 0;           // bumped on any change
  int n() const { return (int)x.size(); }
  int routes() const { return (int)A.size() / 2; }
  int addNode(float px, float py) { x.push_back(px); y.push_back(py); adj.emplace_back(); decVersion++; version++; return n() - 1; }
  int addRoute(int u, int v, Arc a) {
    Arc f = a; f.to = v; Arc b = a; b.to = u;
    int id = (int)A.size(); A.push_back(f); A.push_back(b);
    adj[u].push_back(id); adj[v].push_back(id + 1);
    decVersion++; version++; return id >> 1;
  }
  int from(int arc) const { return A[arc ^ 1].to; }
  static inline double tmean(const Arc& a) { return (a.tlo + 4.0 * a.time + a.thi) / 6.0; }  // PERT expected time
  inline double cost(const Arc& a, int p) const {
    const Weights& w = PW[p];
    return w.wd * a.dist + w.wf * a.fuel + w.wt * tmean(a) + w.wr * a.risk * RISK_SCALE + w.wu * (1.0 - a.rel) * UNREL_SCALE;
  }
  double euclid(int u, int v) const { double dx = x[u] - x[v], dy = y[u] - y[v]; return sqrt(dx * dx + dy * dy); }
  void setAvail(int r, bool v) { for (int k = 0; k < 2; k++) A[2 * r + k].avail = v; if (v) decVersion++; version++; }
  // multiply attributes of a route (both directions); decVersion bumped only if something got cheaper
  void scaleRoute(int r, double ft, double ff, double frisk, double frel) {
    for (int k = 0; k < 2; k++) {
      Arc& a = A[2 * r + k];
      a.time *= ft; a.tlo *= ft; a.thi *= ft; a.fuel *= ff; a.risk = min(1.0, a.risk * frisk); a.rel = min(1.0, a.rel * frel);
    }
    if (ft < 1 || ff < 1 || frisk < 1 || frel > 1) decVersion++;
    version++;
  }
};

// Uniform spatial grid of points (id,x,y) supporting k-nearest queries.
struct Grid {
  struct P { int id; float x, y; };
  float cs = 1, L = 1; int w = 1; vector<vector<P>> c;
  void init(float L_, float cell) { L = L_; cs = cell; w = max(1, (int)ceil(L / cs)); c.assign((size_t)w * w, {}); }
  int cx(float v) const { return min(w - 1, max(0, (int)(v / cs))); }
  void insert(int id, float px, float py) { c[(size_t)cx(py) * w + cx(px)].push_back({id, px, py}); }
  template <class Pred>
  vector<pair<float, int>> nearest(float qx, float qy, int k, Pred ok) const {
    priority_queue<pair<float, int>> heap;   // max-heap on distance
    int qcx = cx(qx), qcy = cx(qy);
    for (int r = 0; r <= w; r++) {
      for (int dy = -r; dy <= r; dy++) {
        int yy = qcy + dy; if (yy < 0 || yy >= w) continue;
        bool edgeRow = (dy == -r || dy == r);
        for (int dx = -r; dx <= r; dx += (edgeRow ? 1 : max(1, 2 * r))) {
          int xx = qcx + dx; if (xx < 0 || xx >= w) { if (!edgeRow && r == 0) break; continue; }
          for (const P& p : c[(size_t)yy * w + xx]) {
            if (!ok(p.id)) continue;
            float ddx = p.x - qx, ddy = p.y - qy, d = sqrt(ddx * ddx + ddy * ddy);
            if ((int)heap.size() < k) heap.push({d, p.id});
            else if (d < heap.top().first) { heap.pop(); heap.push({d, p.id}); }
          }
          if (r == 0) break;
        }
      }
      if ((int)heap.size() == k && heap.top().first <= r * cs) break;
    }
    vector<pair<float, int>> out; while (!heap.empty()) { out.push_back(heap.top()); heap.pop(); }
    reverse(out.begin(), out.end()); return out;
  }
};
