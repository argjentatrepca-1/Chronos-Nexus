#pragma once
// Input loader / exporter. A galaxy is a folder of CSV files (header row required, '#' comments allowed, columns by name):
//   planets.csv            id,x,y,population[,strategic_importance,technology,defense]
//   planet_resources.csv   planet,resource,production,consumption,storage_capacity,stock     (resource = name or 0..6; rates per day)
//   routes.csv             from,to,distance,travel_time,fuel,risk,capacity,reliability[,time_min,time_max,wormhole,available]
//   ships.csv              id,location,capacity,fuel_capacity,speed,reliability,operating_cost[,capabilities,available_time]
//   missions.csv           origin,destination,resource,amount,deadline,priority,importance[,release,capability]
//   events.csv (optional)  time,type,object,severity,duration[,aux,x,y]   type = name or 0..11
//   infrastructure.csv (optional) name,cost,build_time,population_impact,strategic_value,science_value,economic_value,<one column per resource>
//   meta.csv (optional)    key,value   keys: name, horizon, budget_fraction, infrastructure_budget
// Ids are arbitrary tokens. Route events refer to a route by its 0-based row number in routes.csv.
#include "world.hpp"
#include <fstream>
#include <sstream>
#include <limits>

inline string trimS(string s) { size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n"); return a == string::npos ? "" : s.substr(a, b - a + 1); }
inline string lowerS(string s) { for (auto& c : s) c = (char)tolower((unsigned char)c); return s; }

struct Table {
  string file; vector<string> hdr; vector<vector<string>> rows; vector<int> line;
  int col(const string& n, bool req = true) const {
    for (size_t i = 0; i < hdr.size(); i++) if (lowerS(hdr[i]) == n) return (int)i;
    if (req) throw runtime_error(file + ": missing required column '" + n + "' (found: " + [&] { string s; for (auto& h : hdr) s += h + " "; return s; }() + ")");
    return -1;
  }
  [[noreturn]] void fail(size_t r, const string& msg) const { throw runtime_error(file + ":" + to_string(line[r]) + ": " + msg); }
  const string& str(size_t r, int c) const { if (c >= (int)rows[r].size()) fail(r, "too few columns"); return rows[r][c]; }
  double num(size_t r, int c) const {
    const string& v = str(r, c); try { size_t p; double d = stod(v, &p); if (p != v.size() || !std::isfinite(d)) throw 1; return d; } catch (...) { fail(r, "'" + v + "' is not a valid number"); }
  }
  double numOr(size_t r, int c, double def) const { return (c < 0 || c >= (int)rows[r].size() || rows[r][c].empty()) ? def : num(r, c); }
};
inline bool readCsv(const string& dir, const string& name, Table& t, bool required) {
  string path = dir + "/" + name; ifstream f(path);
  if (!f) { if (required) throw runtime_error("cannot open required file " + path); return false; }
  t.file = name; string ln; int no = 0; bool gotHdr = false;
  while (getline(f, ln)) {
    no++; ln = trimS(ln); if (ln.empty() || ln[0] == '#') continue;
    vector<string> cells; string cur; stringstream ss(ln); while (getline(ss, cur, ',')) cells.push_back(trimS(cur)); if (!ln.empty() && ln.back() == ',') cells.push_back("");
    if (!gotHdr) { t.hdr = cells; gotHdr = true; } else { t.rows.push_back(cells); t.line.push_back(no); }
  }
  if (!gotHdr) throw runtime_error(name + ": empty file (header row missing)");
  return true;
}
inline int resIndex(const Table& t, size_t r, const string& s) {
  string l = lowerS(s);
  for (int k = 0; k < NRES; k++) if (l == lowerS(RES_NAME[k])) return k;
  static const char* alias[NRES] = {"food", "water", "energy", "fuel", "medicine", "minerals", "materials"};
  for (int k = 0; k < NRES; k++) if (l == alias[k]) return k;
  try { size_t p; int v = stoi(l, &p); if (p == l.size() && v >= 0 && v < NRES) return v; } catch (...) {}
  t.fail(r, "unknown resource '" + s + "' (use one of Food, Water, Energy, Fuel, Medicine, RareMinerals, ConstrMaterials or 0-6)");
}

inline void loadWorld(World& W, const string& dir) {
  Table t; unordered_map<string, int> pid, sid;
  // ---- meta
  W.horizon = 720; W.budgetFrac = 0.04; W.budgetAbs = 0; string name = dir;
  double worldSize = 0, spacing = 0;
  W.nFleets = 0;
  if (readCsv(dir, "meta.csv", t, false)) {
    int ck = t.col("key"), cv = t.col("value");
    for (size_t r = 0; r < t.rows.size(); r++) { string k = lowerS(t.str(r, ck));
      if (k == "name") name = t.str(r, cv); else if (k == "horizon") W.horizon = t.num(r, cv); else if (k == "budget_fraction") W.budgetFrac = t.num(r, cv);
      else if (k == "infrastructure_budget") {
        const string& value = t.str(r, cv);
        size_t end = 0;
        try { W.budgetAbs = stoll(value, &end); }
        catch (const std::exception&) { t.fail(r, "invalid infrastructure_budget"); }
        if (end != value.size()) t.fail(r, "infrastructure_budget must be an integer");
      } else if (k == "world_size" || k == "spacing") {
        const double value = t.num(r, cv);
        if (value <= 0) t.fail(r, k + " must be > 0");
        if (k == "world_size") worldSize = value;
        else spacing = value;
      } else t.fail(r, "unknown meta key '" + k + "'"); }
    if (W.horizon <= 0) throw runtime_error("meta.csv: horizon must be > 0");
  }
  // ---- planets
  t = Table(); readCsv(dir, "planets.csv", t, true);
  { int ci = t.col("id"), cx = t.col("x"), cy = t.col("y"), cp = t.col("population"), cs = t.col("strategic_importance", false), ct = t.col("technology", false), cd = t.col("defense", false);
    const int ck = t.col("kind", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      const string& id = t.str(r, ci); if (pid.count(id)) t.fail(r, "duplicate planet id '" + id + "'");
      Planet P{}; P.x = (float)t.num(r, cx); P.y = (float)t.num(r, cy); P.pop = (float)t.num(r, cp); if (P.pop < 0) t.fail(r, "population must be >= 0");
      P.strat = (float)t.numOr(r, cs, 0.5); P.tech = (float)t.numOr(r, ct, 1); P.defense = (float)t.numOr(r, cd, 0); P.lastT = 0;
      const double kind = t.numOr(r, ck, K_PLANET);
      if (kind != K_PLANET && kind != K_COLONY && kind != K_STATION)
        t.fail(r, "kind must be 0, 1, or 2");
      P.kind = (int)kind;
      pid[id] = (int)W.pl.size(); W.pl.push_back(P); W.g.addNode(P.x, P.y);
    }
    if (W.pl.empty()) throw runtime_error("planets.csv: no planets");
  }
  auto planet = [&](const Table& tb, size_t r, int c) { const string& s = tb.str(r, c); auto it = pid.find(s); if (it == pid.end()) tb.fail(r, "unknown planet id '" + s + "'"); return it->second; };
  // ---- planet resources
  t = Table(); readCsv(dir, "planet_resources.csv", t, true);
  { int cp = t.col("planet"), cr = t.col("resource"), cpr = t.col("production"), cc = t.col("consumption"), cap = t.col("storage_capacity"), cst = t.col("stock");
    for (size_t r = 0; r < t.rows.size(); r++) {
      int p = planet(t, r, cp), k = resIndex(t, r, t.str(r, cr)); Planet& P = W.pl[p];
      P.prod[k] = (float)t.num(r, cpr); P.cons[k] = (float)t.num(r, cc); P.cap[k] = (float)t.num(r, cap); P.stock[k] = t.num(r, cst);
      if (P.prod[k] < 0 || P.cons[k] < 0 || P.cap[k] < 0 || P.stock[k] < 0) t.fail(r, "production, consumption, capacity and stock must be >= 0");
      if (P.stock[k] > P.cap[k] + 1e-9) t.fail(r, "stock exceeds storage capacity");
    } }
  // ---- routes
  t = Table(); readCsv(dir, "routes.csv", t, true);
  { int cf = t.col("from"), ct = t.col("to"), cd = t.col("distance"), ctt = t.col("travel_time"), cfu = t.col("fuel"), cri = t.col("risk"), cca = t.col("capacity"), cre = t.col("reliability");
    int clo = t.col("time_min", false), chi = t.col("time_max", false), cw = t.col("wormhole", false), cav = t.col("available", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      int u = planet(t, r, cf), v = planet(t, r, ct); if (u == v) t.fail(r, "route connects a planet to itself");
      Arc a; a.dist = (float)t.num(r, cd); a.time = (float)t.num(r, ctt); a.fuel = (float)t.num(r, cfu); a.risk = (float)t.num(r, cri); a.cap = (float)t.num(r, cca); a.rel = (float)t.num(r, cre);
      if (a.dist < 0 || a.time <= 0 || a.fuel < 0 || a.cap <= 0) t.fail(r, "distance/fuel must be >= 0, travel_time and capacity > 0");
      if (a.risk < 0 || a.risk > 1 || a.rel < 0 || a.rel > 1) t.fail(r, "risk and reliability must be in [0,1]");
      a.tlo = (float)t.numOr(r, clo, a.time * 0.8); a.thi = (float)t.numOr(r, chi, a.time * 1.5);
      if (a.tlo > a.time || a.thi < a.time) t.fail(r, "need time_min <= travel_time <= time_max");
      a.worm = t.numOr(r, cw, 0) != 0; a.avail = t.numOr(r, cav, 1) != 0; int id = W.g.addRoute(u, v, a); if (a.worm) W.wormRoutes.push_back(id);
    }
    if (W.g.routes() == 0) throw runtime_error("routes.csv: no routes"); }
  auto readFleet = [](const Table& table, size_t row, int col) {
    const double value = table.numOr(row, col, -1);
    if (value < -1 || value >= std::numeric_limits<int>::max() || value != std::floor(value))
      table.fail(row, "fleet must be -1 or a nonnegative integer");
    return (int)value;
  };
  // ---- ships
  t = Table(); readCsv(dir, "ships.csv", t, true);
  { int ci = t.col("id"), cl = t.col("location"), cc = t.col("capacity"), cf = t.col("fuel_capacity"), cs = t.col("speed"), cr = t.col("reliability"), co = t.col("operating_cost"), cm = t.col("capabilities", false), ca = t.col("available_time", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      const string& id = t.str(r, ci); if (sid.count(id)) t.fail(r, "duplicate ship id '" + id + "'");
      Ship s; s.id = (int)W.ships.size(); s.loc = planet(t, r, cl); s.cap = (float)t.num(r, cc); s.fuelCap = (float)t.num(r, cf); s.speed = (float)t.num(r, cs); s.rel = (float)t.num(r, cr); s.opCost = (float)t.num(r, co);
      if (s.cap <= 0 || s.fuelCap <= 0 || s.speed <= 0 || s.rel < 0 || s.rel > 1 || s.opCost < 0) t.fail(r, "capacity/fuel/speed must be > 0, reliability in [0,1], cost >= 0");
      s.fuel = t.numOr(r, t.col("initial_fuel", false), s.fuel);
      if (s.fuel < 0) t.fail(r, "initial_fuel must be >= 0");
      s.fleet = readFleet(t, r, t.col("fleet", false));
      W.nFleets = max(W.nFleets, s.fleet + 1);
      s.capMask = (int)t.numOr(r, cm, 1) | 1; s.offline = t.numOr(r, ca, 0); s.bLoc = s.loc; s.bTime = 0; sid[id] = s.id; W.ships.push_back(s);
    } }
  // ---- missions
  t = Table(); readCsv(dir, "missions.csv", t, true);
  { int co = t.col("origin"), cd = t.col("destination"), cr = t.col("resource"), ca = t.col("amount"), cdl = t.col("deadline"), cp = t.col("priority"), ci = t.col("importance"), crel = t.col("release", false), ccap = t.col("capability", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      Mission m; m.id = (int)W.ms.size(); m.o = planet(t, r, co); m.d = planet(t, r, cd); m.res = resIndex(t, r, t.str(r, cr)); m.amount = (float)t.num(r, ca);
      m.release = t.numOr(r, crel, 0); m.deadline = t.num(r, cdl); m.prio = (int)t.num(r, cp); m.imp = (float)t.num(r, ci); m.capNeed = (int)t.numOr(r, ccap, m.res == R_MED ? 2 : 1); m.src = 0;
      if (m.o == m.d) t.fail(r, "origin equals destination"); if (m.amount <= 0) t.fail(r, "amount must be > 0");
      if (m.prio < 1 || m.prio > 5) t.fail(r, "priority must be 1..5"); if (m.deadline <= m.release) t.fail(r, "deadline must be after release");
      m.fleet = readFleet(t, r, t.col("fleet", false));
      W.ms.push_back(m);
    } }
  // ---- infrastructure (optional; replaces the built-in facility table row by row)
  t = Table();
  if (readCsv(dir, "infrastructure.csv", t, false)) {
    static vector<string> names; names.clear(); names.reserve(16);
    if (t.rows.size() > 8) throw runtime_error("infrastructure.csv: at most 8 facility types are supported");
    int cn = t.col("name"), cc = t.col("cost"), cb = t.col("build_time"), cpo = t.col("population_impact", false), cs = t.col("strategic_value", false), csc = t.col("science_value", false), ce = t.col("economic_value", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      names.push_back(t.str(r, cn)); FacType F{}; F.name = names.back().c_str(); F.cost = t.num(r, cc); F.buildT = t.num(r, cb);
      F.pop = (float)t.numOr(r, cpo, 0); F.strat = (float)t.numOr(r, cs, 0); F.sci = (float)t.numOr(r, csc, 0); F.eco = (float)t.numOr(r, ce, 0);
      for (int k = 0; k < NRES; k++) F.res[k] = (float)t.numOr(r, t.col(lowerS(RES_NAME[k]), false), 0);
      if (F.cost <= 0 || F.buildT < 0) t.fail(r, "cost must be > 0 and build_time >= 0");
      FAC[r] = F;
    }
    for (size_t r = t.rows.size(); r < 8; r++) { FAC[r].cost = 1e18; }   // unused slots become unaffordable
  }
  // ---- events
  t = Table();
  if (readCsv(dir, "events.csv", t, false)) {
    int ctm = t.col("time"), cty = t.col("type"), cob = t.col("object"), csv = t.col("severity", false), cdu = t.col("duration", false), cax = t.col("aux", false), cx = t.col("x", false), cy = t.col("y", false);
    for (size_t r = 0; r < t.rows.size(); r++) {
      DynEvent e{}; e.t = t.num(r, ctm); const string ts = lowerS(t.str(r, cty)); e.type = -1;
      for (int k = 0; k < NEV; k++) if (ts == lowerS(EV_NAME[k])) e.type = k;
      if (e.type < 0) { try { size_t p; int v = stoi(ts, &p); if (p == ts.size() && v >= 0 && v < NEV) e.type = v; } catch (...) {} }
      if (e.type < 0) t.fail(r, "unknown event type '" + t.str(r, cty) + "'");
      e.sev = t.numOr(r, csv, 0); e.dur = t.numOr(r, cdu, 0); e.aux = (int)t.numOr(r, cax, 0); e.px = (float)t.numOr(r, cx, 0); e.py = (float)t.numOr(r, cy, 0);
      const string& o = t.str(r, cob);
      switch (e.type) {
        case EV_WORMHOLE: case EV_BLOCK: case EV_PIRATE: case EV_DANGER: { int v = (int)t.num(r, cob); if (v < 0 || v >= W.g.routes()) t.fail(r, "route index out of range"); e.obj = v; break; }
        case EV_SHIPDESTROY: case EV_MECH: { auto it = sid.find(o); if (it == sid.end()) t.fail(r, "unknown ship id '" + o + "'"); e.obj = it->second; break; }
        case EV_NEWCOLONY: e.obj = 0; break;
        default: { auto it = pid.find(o); if (it == pid.end()) t.fail(r, "unknown planet id '" + o + "'"); e.obj = it->second; }
      }
      if ((e.type == EV_PRODDROP || e.type == EV_RESUNAVAIL) && (e.aux < 0 || e.aux >= NRES)) t.fail(r, "aux must be a resource index 0..6");
      if (e.type == EV_PRODDROP && (e.sev <= 0 || e.sev > 1)) t.fail(r, "severity of ProductionDrop must be in (0,1]");
      if (e.type == EV_RESUNAVAIL && e.sev <= 0) e.sev = 0.05;
      if (e.t < 0 || e.t > W.horizon) continue;   // outside the simulated horizon
      W.ev.push_back(e);
    }
    std::stable_sort(W.ev.begin(), W.ev.end(), [](const DynEvent& a, const DynEvent& b) { return a.t < b.t; });
  }
  // ---- derived data
  int N = (int)W.pl.size(); double mx = 1; for (auto& P : W.pl) mx = max({mx, (double)P.x, (double)P.y});
  W.L = worldSize > 0 ? worldSize : mx * 1.0001;
  W.spacing = spacing > 0 ? spacing : W.L / sqrt((double)N); W.pgrid.init((float)W.L, (float)max(1.0, 2 * W.spacing));
  for (int i = 0; i < N; i++) W.pgrid.insert(i, W.pl[i].x, W.pl[i].y);
  W.cfg = GenCfg{N, W.g.routes(), (int)W.ms.size(), (int)W.ships.size(), (int)W.ev.size(), W.budgetFrac, name};
}

// Writes a world in the loader's format (used for the sample data set and the round-trip test).
inline void exportWorld(const World& W, const string& dir) {
  if (!makeDir(dir)) throw runtime_error("cannot create " + dir);
  auto open = [&](const char* n) { FILE* f = fopen((dir + "/" + n).c_str(), "w"); if (!f) throw runtime_error(string("cannot write ") + n); return f; };
  FILE* f = open("meta.csv"); fprintf(f, "key,value\nname,%s\nhorizon,%.17g\nbudget_fraction,%.17g\n", W.cfg.name.c_str(), W.horizon, W.budgetFrac); if (W.budgetAbs != 0) fprintf(f, "infrastructure_budget,%lld\n", W.budgetAbs);
  if (W.L > 0) fprintf(f, "world_size,%.17g\n", W.L);
  if (W.spacing > 0) fprintf(f, "spacing,%.17g\n", W.spacing);
  fclose(f);
  f = open("planets.csv"); fprintf(f, "id,x,y,population,strategic_importance,technology,defense,kind\n");
  for (size_t i = 0; i < W.pl.size(); i++) { auto& P = W.pl[i]; fprintf(f, "P%zu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d\n", i, P.x, P.y, P.pop, P.strat, P.tech, P.defense, P.kind); } fclose(f);
  f = open("planet_resources.csv"); fprintf(f, "planet,resource,production,consumption,storage_capacity,stock\n");
  for (size_t i = 0; i < W.pl.size(); i++) for (int k = 0; k < NRES; k++) { auto& P = W.pl[i]; fprintf(f, "P%zu,%s,%.9g,%.9g,%.9g,%.17g\n", i, RES_NAME[k], P.prod[k], P.cons[k], P.cap[k], P.stock[k]); } fclose(f);
  f = open("routes.csv"); fprintf(f, "from,to,distance,travel_time,fuel,risk,capacity,reliability,time_min,time_max,wormhole,available\n");
  for (int r = 0; r < W.g.routes(); r++) { const Arc& a = W.g.A[2 * r]; fprintf(f, "P%d,P%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d\n", W.g.from(2 * r), a.to, a.dist, a.time, a.fuel, a.risk, a.cap, a.rel, a.tlo, a.thi, a.worm ? 1 : 0, a.avail ? 1 : 0); } fclose(f);
  f = open("ships.csv"); fprintf(f, "id,location,capacity,fuel_capacity,speed,reliability,operating_cost,capabilities,available_time,initial_fuel,fleet\n");
  for (auto& s : W.ships) fprintf(f, "S%d,P%d,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%.17g,%.17g,%d\n", s.id, s.loc, s.cap, s.fuelCap, s.speed, s.rel, s.opCost, s.capMask, s.offline, s.fuel, s.fleet); fclose(f);
  f = open("missions.csv"); fprintf(f, "origin,destination,resource,amount,deadline,priority,importance,release,capability,fleet\n");
  for (auto& m : W.ms) if (m.src == 0) fprintf(f, "P%d,P%d,%s,%.9g,%.17g,%d,%.9g,%.17g,%d,%d\n", m.o, m.d, RES_NAME[m.res], m.amount, m.deadline, m.prio, m.imp, m.release, m.capNeed, m.fleet); fclose(f);
  f = open("events.csv"); fprintf(f, "time,type,object,severity,duration,aux,x,y\n");
  for (auto& e : W.ev) { string o; switch (e.type) { case EV_WORMHOLE: case EV_BLOCK: case EV_PIRATE: case EV_DANGER: o = to_string(e.obj); break; case EV_SHIPDESTROY: case EV_MECH: o = "S" + to_string(e.obj); break; case EV_NEWCOLONY: o = "-"; break; default: o = "P" + to_string(e.obj); }
    fprintf(f, "%.17g,%s,%s,%.17g,%.17g,%d,%.9g,%.9g\n", e.t, EV_NAME[e.type], o.c_str(), e.sev, e.dur, e.aux, e.px, e.py); } fclose(f);
  f = open("infrastructure.csv"); fprintf(f, "name,cost,build_time,population_impact,strategic_value,science_value,economic_value"); for (int k = 0; k < NRES; k++) fprintf(f, ",%s", RES_NAME[k]); fprintf(f, "\n");
  for (int i = 0; i < 8; i++) { fprintf(f, "%s,%.17g,%.17g,%.9g,%.9g,%.9g,%.9g", FAC[i].name, FAC[i].cost, FAC[i].buildT, FAC[i].pop, FAC[i].strat, FAC[i].sci, FAC[i].eco); for (int k = 0; k < NRES; k++) fprintf(f, ",%.9g", FAC[i].res[k]); fprintf(f, "\n"); } fclose(f);
}
