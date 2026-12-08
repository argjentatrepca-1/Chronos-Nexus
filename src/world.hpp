#pragma once
// World model + synthetic galaxy generator (small/medium/large/extreme presets).
#include "graph.hpp"

enum Kind { K_PLANET = 0, K_COLONY = 1, K_STATION = 2 };
inline const char* KIND_NAME[3] = {"planet", "colony", "station"};
struct Planet {
  int kind = K_PLANET;                       // vertex type: planet, colony (new settlement) or space station (no population, fuel depot)
  float x, y, pop;
  float prod[NRES], cons[NRES], cap[NRES];   // per-day rates / storage capacity
  double stock[NRES];
  float shortage[NRES], consumed[NRES];      // accumulated unmet / total consumption (units)
  float strat, tech, defense, hospital = 0;
  double lastT = 0; bool colony = false; int facMask = 0;
};
struct FacType { const char* name; double cost, buildT; float res[NRES]; float pop, strat, sci, eco; };
inline FacType FAC[8] = {
  {"EnergyPlant",   400, 120, {0,0,40,0,0,0,0},  0, 1, 0, 2},
  {"Farm",          250,  96, {30,0,0,0,0,0,0},  0, 0.5, 0, 1},
  {"Hospital",      500, 144, {0,0,0,0,10,0,0},  2000, 1, 0, 0},
  {"Factory",       600, 168, {0,0,0,0,0,0,25},  0, 1, 0, 4},
  {"DefenseSystem", 700, 200, {0,0,0,0,0,0,0},   0, 6, 0, 0},
  {"ResearchStn",   800, 240, {0,0,0,0,0,0,0},   0, 1, 8, 1},
  {"Spaceport",     900, 220, {0,0,0,0,0,0,0},   0, 3, 0, 2},
  {"MiningFacility",450, 120, {0,0,0,0,0,20,0},  0, 0.5, 0, 2}};

struct Ship {
  int id, loc; float cap, fuelCap, speed, rel, opCost; int capMask;
  double fuel = 1e9; bool refueled = false;   // fuel = level at the start of the plan; ships refuel to full at the first node they reach (refueled = true from then on)
  bool alive = true; double offline = 0; vector<int> q;
  int bLoc = 0; double bTime = 0;           // state before the first queued mission (location, time)
  bool busy = false; double busyUntil = 0; ll trips = 0;
  int fleet = -1;                           // fleet membership (-1 = independent); fleets share a home base
  int cur = -1;                             // mission currently being executed
};
enum MStatus { M_PENDING, M_PLANNED, M_LOADING, M_RUNNING, M_DONE, M_LATE, M_LOST, M_CANCEL, M_UNSERVED };
struct Mission {
  int id, o, d, res; float amount; double release, deadline; int prio; float imp; int capNeed; int src;  // src 0 given,1 flow,2 emergency/new
  int status = M_PENDING, ship = -1, prof = P_BALANCED; double plannedArr = 0, plannedStart = 0, arrive = 0; float delivered = 0;
  int retries = 0, replans = 0, flowRes = -1, flowArc = -1;
  vector<int> loadArcs, posArcs;
  int fleet = -1;                           // >=0: convoy/escort mission restricted to the ships of that fleet
  bool willFail = false;                    // the re-routed remainder contains a sampled arc failure
  int token = 0;                            // validity token of the pending ARRIVE event (changes when re-routed in transit)
  vector<int> actArcs; vector<float> actEnd; double actStart = 0;   // loaded leg in progress: arcs and cumulative end times
};
enum EvType { EV_WORMHOLE, EV_BLOCK, EV_PIRATE, EV_SHIPDESTROY, EV_EMERGENCY, EV_PRODDROP, EV_NEWCOLONY, EV_POPUP, EV_RESUNAVAIL, EV_NEWMISSION, EV_DANGER, EV_MECH, NEV };
inline const char* EV_NAME[NEV] = {"WormholeCollapse","RouteBlocked","PirateBlockade","ShipDestroyed","EmergencyMedical","ProductionDrop","NewColony","PopulationSurge","ResourceUnavailable","NewHighPriorityMission","RouteDanger","MechanicalFailure"};
struct DynEvent { double t; int type; int obj; double sev, dur; int aux; float px, py; };

struct GenCfg { int N, E, M, ships, events; double budgetFrac = 0.04; string name; double stationFrac = 0.03, colonyFrac = 0.05, fleetMissionFrac = 0.04; int fleetSize = 7; double fleetShipFrac = 0.6; string layout = "uniform"; };   // layout: uniform | clustered | hub
inline GenCfg presetCfg(const string& s) {
  GenCfg c; c.name = s;
  if (s == "small")        c = {100, 500, 50, 0, 14, 0.04, s};
  else if (s == "medium")  c = {1000, 10000, 500, 0, 40, 0.04, s};
  else if (s == "large")   c = {10000, 100000, 5000, 0, 120, 0.04, s};
  else if (s == "extreme") c = {100000, 1000000, 50000, 0, 300, 0.04, s};
  else if (s == "tiny")    c = {40, 160, 20, 0, 12, 0.04, s};
  else throw runtime_error("unknown preset " + s);
  c.ships = max(8, (int)(c.M * 0.5 + c.N * 0.45)); return c;
}

struct World {
  Graph g; vector<Planet> pl; vector<Ship> ships; vector<Mission> ms; vector<DynEvent> ev;
  double L = 0, spacing = 10, horizon = 720; ll budgetAbs = 0; Grid pgrid; vector<int> wormRoutes; double waste[NRES] = {0}; double budgetFrac = 0.04;
  GenCfg cfg; int nFleets = 0;

  void settle(int p, double t) {   // integrate stocks of planet p up to time t (hours); piecewise-linear with clamping
    Planet& P = pl[p]; double dt = (t - P.lastT) / 24.0; if (dt <= 0) return;
    for (int r = 0; r < NRES; r++) {
      double net = (double)P.prod[r] - P.cons[r], ns = P.stock[r] + net * dt; P.consumed[r] += (float)(P.cons[r] * dt);
      if (ns < 0) { P.shortage[r] += (float)(-ns); ns = 0; }
      if (ns > P.cap[r]) { waste[r] += ns - P.cap[r]; ns = P.cap[r]; }
      P.stock[r] = ns;
    }
    P.lastT = t;
  }

  static Arc mkArc(double eu, Rng& R, bool worm) {
    Arc a; a.worm = worm;
    if (worm) { a.dist = (float)(eu * 0.05 + 2); a.time = (float)R.u(5, 12); a.fuel = (float)R.u(8, 20); a.risk = (float)R.u(0.15, 0.3); a.cap = (float)R.u(200, 600); a.rel = (float)R.u(0.88, 0.96); }
    else { a.dist = (float)(eu * R.u(1.0, 1.4)); a.time = (float)(a.dist * R.u(0.8, 1.2)); a.fuel = (float)(a.dist * R.u(0.9, 1.6));
           a.risk = R.coin(0.1) ? (float)R.u(0.15, 0.35) : (float)R.u(0.0, 0.12); a.cap = (float)R.u(100, 1000); a.rel = 1.0f - a.risk * (float)R.u(0.1, 0.4); }
    a.tlo = a.time * 0.8f; a.thi = a.time * (float)R.u(1.4, 1.8); a.avail = true; return a;
  }

  void initPlanet(Planet& P, Rng& R, double pop) {
    static const double pc[NRES] = {0.002, 0.003, 0.004, 0.001, 0.0003, 0.0002, 0.0006};
    P.pop = (float)pop; P.strat = (float)(pow(R.u(), 2) * 1.5); P.tech = (float)R.i(1, 10); P.defense = (float)R.i(0, 10);
    for (int r = 0; r < NRES; r++) {
      double cons = pop * pc[r] * R.u(0.8, 1.2), v = R.u(), prod, stock;
      if (v < 0.14)      { prod = cons * R.u(0.1, 0.7);  stock = cons * R.u(3, 25); }
      else if (v < 0.45) { prod = cons * R.u(1.5, 3.5);  stock = 0; }
      else               { prod = cons * R.u(0.95, 1.2); stock = 0; }
      P.cons[r] = (float)cons; P.prod[r] = (float)prod; P.cap[r] = (float)(max(cons, prod) * R.u(60, 120));
      P.stock[r] = stock > 0 ? stock : P.cap[r] * R.u(0.3, 0.85);
      P.shortage[r] = 0; P.consumed[r] = 0;
    }
    P.lastT = 0;
  }

  int randomPlanet(Rng& R) { for (int t = 0; t < 1000; t++) { int p = R.i(0, g.n() - 1); if (pl[p].kind != K_STATION) return p; } return 0; }
  int nearestOther(int o, double wantDist, Rng& R) {
    double ang = R.u(0, 2 * M_PI); float tx = (float)(g.x[o] + wantDist * cos(ang)), ty = (float)(g.y[o] + wantDist * sin(ang));
    tx = min((float)L, max(0.f, tx)); ty = min((float)L, max(0.f, ty));
    auto nb = pgrid.nearest(tx, ty, 2, [&](int id) { return id != o && pl[id].kind != K_STATION; });
    return nb.empty() ? (o + 1) % g.n() : nb[0].second;
  }
  Mission makeMission(int o, double now, Rng& R, int forcePrio = 0, int src = 0) {
    Mission m; m.id = (int)ms.size(); m.o = o; m.src = src;
    double D = spacing * R.u(4, 20); m.d = nearestOther(o, D, R);
    double r = R.u(); m.res = r < 0.2 ? R_FOOD : r < 0.4 ? R_WATER : r < 0.55 ? R_MED : r < 0.7 ? R_ENERGY : r < 0.8 ? R_FUEL : r < 0.9 ? R_MAT : R_MIN;
    double pr = R.u(); m.prio = forcePrio ? forcePrio : (pr < 0.3 ? 1 : pr < 0.55 ? 2 : pr < 0.75 ? 3 : pr < 0.9 ? 4 : 5);
    m.amount = (float)R.u(20, 300); m.release = now + (src == 0 ? R.u(0, 300) : 0);
    double eta = g.euclid(m.o, m.d) * 1.2 + 6;
    m.deadline = m.release + 12 + eta * (m.prio >= 4 ? R.u(1.5, 2.5) : R.u(2.0, 4.5));
    m.imp = (float)(R.u(0.5, 2.0) * (0.5 + pl[m.d].strat)); m.capNeed = m.res == R_MED ? 2 : (R.coin(0.1) ? 4 : 1);
    return m;
  }

  void generate(const GenCfg& c, ull seed, const BudgetGuard* guard = nullptr) {
    cfg = c; budgetFrac = c.budgetFrac; Rng R(seed); int N = c.N; L = 10 * sqrt((double)N); spacing = L / sqrt((double)N);
    pgrid.init((float)L, (float)max(5.0, 2 * spacing)); pl.assign(N, Planet());
    g.x.reserve(N); g.y.reserve(N); g.adj.reserve(N);
    {   // planet positions
      vector<pair<double, double>> centers; int nc = max(3, N / 200);
      if (c.layout == "clustered") for (int k = 0; k < nc; k++) centers.push_back({R.u(0, L), R.u(0, L)});
      normal_distribution<double> nd(0.0, 1.0);
      for (int i = 0; i < N; i++) {
        double py = R.u(0, L), px = R.u(0, L);     // y drawn first: keeps the original uniform galaxies (and earlier results) reproducible
        if (c.layout == "clustered") { auto& ce = centers[R.i(0, nc - 1)]; double sg = L * 0.035; px = min(L, max(0.0, ce.first + sg * nd(R.g))); py = min(L, max(0.0, ce.second + sg * nd(R.g))); }
        g.addNode((float)px, (float)py); pl[i].x = g.x[i]; pl[i].y = g.y[i];
      }
    }
    g.A.reserve((size_t)c.E * 2 + 16);
    unordered_set<ull> used; used.reserve((size_t)c.E * 2);
    auto key = [](int a, int b) { if (a > b) swap(a, b); return ((ull)a << 32) | (unsigned)b; };
    auto addEdge = [&](int u, int v, bool worm) { used.insert(key(u, v)); int r = g.addRoute(u, v, mkArc(g.euclid(u, v), R, worm)); if (worm) wormRoutes.push_back(r); };
    vector<int> order(N); iota(order.begin(), order.end(), 0); shuffle(order.begin(), order.end(), R.g);
    for (int idx = 0; idx < N; idx++) {   // random nearest-neighbour spanning tree => connected
      int u = order[idx];
      if (idx > 0) { auto nb = pgrid.nearest(g.x[u], g.y[u], 1, [](int) { return true; }); addEdge(u, nb[0].second, false); }
      pgrid.insert(u, g.x[u], g.y[u]);
    }
    int worms = max(1, c.E / 100), extra = c.E - (N - 1) - worms, att = 0;
    int kn = max(12, (int)(3.0 * c.E / N) + 8);          // neighbour pool grows with the requested density so the target is reachable
    vector<int> hubs; if (c.layout == "hub") for (int i = 0; i < max(2, N / 100); i++) hubs.push_back(R.i(0, N - 1));
    while (extra > 0 && att < 30 * (ll)c.E) {
      if (guard && (att & 1023) == 0 && guard->expired()) break;
      att++; bool hubEdge = !hubs.empty() && R.coin(0.4); int u = hubEdge ? hubs[R.i(0, (int)hubs.size() - 1)] : R.i(0, N - 1);
      auto nb = pgrid.nearest(g.x[u], g.y[u], hubEdge ? max(kn, 300) : kn, [&](int id) { return id != u; });
      int v = nb[R.i(0, (int)nb.size() - 1)].second; if (used.count(key(u, v))) continue;
      addEdge(u, v, false); extra--;
    }
    for (int w = 0, tries = 0; w < worms && tries < 50 * worms; tries++) {
      int u = R.i(0, N - 1), v = R.i(0, N - 1); if (u == v || used.count(key(u, v)) || g.euclid(u, v) < min(30 * spacing, 0.3 * L)) continue; addEdge(u, v, true); w++;
    }
    for (int i = 0; i < N; i++) initPlanet(pl[i], R, exp(R.u(log(5e3), log(2e5))));
    for (int i = 0; i < N; i++) {          // vertex types: space stations (uninhabited fuel depots) and colonies (young settlements)
      if (R.coin(c.stationFrac)) {
        Planet& P = pl[i]; P.kind = K_STATION; P.pop = 0; P.strat = (float)R.u(0.2, 1.0);
        for (int r = 0; r < NRES; r++) { P.prod[r] = P.cons[r] = P.cap[r] = 0; P.stock[r] = 0; }
        P.cap[R_FUEL] = (float)R.u(5000, 20000); P.stock[R_FUEL] = P.cap[R_FUEL] * 0.6;
      } else if (R.coin(c.colonyFrac)) { pl[i].kind = K_COLONY; pl[i].pop *= 0.3f; for (int r = 0; r < NRES; r++) { pl[i].cons[r] *= 0.3f; } }
    }
    // ships
    ships.resize(c.ships);
    for (int s = 0; s < c.ships; s++) {
      Ship& sh = ships[s]; sh.id = s; sh.loc = R.i(0, N - 1); static const float caps[4] = {50, 100, 200, 400};
      sh.cap = caps[R.i(0, 3)]; sh.fuelCap = R.coin(0.15) ? (float)R.u(20, 40) : (float)R.u(100, 400); sh.speed = (float)R.u(0.8, 1.5);
      sh.fuel = sh.fuelCap; sh.rel = (float)R.u(0.9, 0.995); sh.opCost = (float)(R.u(1, 4) * sqrt(sh.cap / 100.0));
      sh.capMask = 1 | (R.coin(0.3) ? 2 : 0) | (R.coin(0.3) ? 4 : 0); sh.bLoc = sh.loc; sh.bTime = 0;
    }
    nFleets = 0;
    { vector<int> stations; for (int i = 0; i < N; i++) if (pl[i].kind == K_STATION) stations.push_back(i);
      int inFleets = (int)(c.ships * c.fleetShipFrac), idx = 0;
      while (idx < inFleets) {                  // fleets: groups of ships sharing a home base (a station when one exists)
        int home = (!stations.empty() && R.coin(0.8)) ? stations[R.i(0, (int)stations.size() - 1)] : randomPlanet(R);
        for (int k = 0; k < c.fleetSize && idx < inFleets; k++, idx++) { ships[idx].fleet = nFleets; ships[idx].loc = ships[idx].bLoc = home; }
        nFleets++;
      } }
    // given missions
    ms.reserve(c.M * 3);
    for (int i = 0; i < c.M; i++) { Mission m = makeMission(randomPlanet(R), 0, R, 0, 0); if (nFleets > 0 && R.coin(c.fleetMissionFrac)) m.fleet = R.i(0, nFleets - 1); ms.push_back(m); }
    // dynamic events (hidden from the planner until they occur)
    for (int i = 0; i < c.events; i++) {
      DynEvent e{}; e.type = i < NEV ? i : R.i(0, NEV - 1); e.t = R.u(24, horizon * 0.8);
      switch (e.type) {
        case EV_WORMHOLE: e.obj = wormRoutes.empty() ? R.i(0, g.routes() - 1) : wormRoutes[R.i(0, (int)wormRoutes.size() - 1)]; break;
        case EV_BLOCK: e.obj = R.i(0, g.routes() - 1); e.dur = R.u(48, 200); break;
        case EV_PIRATE: e.obj = R.i(0, g.routes() - 1); e.dur = R.u(60, 160); break;
        case EV_DANGER: e.obj = R.i(0, g.routes() - 1); e.sev = R.u(3, 6); break;
        case EV_SHIPDESTROY: case EV_MECH: e.obj = R.i(0, c.ships - 1); e.dur = R.u(24, 120); break;
        case EV_EMERGENCY: case EV_NEWMISSION: e.obj = randomPlanet(R); e.sev = R.u(0.5, 1.0); break;
        case EV_PRODDROP: e.obj = randomPlanet(R); e.aux = R.i(0, NRES - 1); e.sev = 0.6; break;
        case EV_POPUP: e.obj = randomPlanet(R); e.sev = R.u(0.3, 0.8); break;
        case EV_RESUNAVAIL: e.aux = R.i(0, NRES - 1); e.dur = R.u(72, 160); e.sev = 0.05; e.obj = R.i(0, N - 1); break;
        case EV_NEWCOLONY: e.px = (float)R.u(0, L); e.py = (float)R.u(0, L); break;
      }
      ev.push_back(e);
    }
    sort(ev.begin(), ev.end(), [](const DynEvent& a, const DynEvent& b) { return a.t < b.t; });
  }
};