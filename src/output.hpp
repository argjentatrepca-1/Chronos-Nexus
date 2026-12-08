#pragma once

// Machine-readable and human-readable civilization plan exports.
#include "planner.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <system_error>

inline string routeStr(const Graph& g, const vector<int>& arcs) {
  if (arcs.empty()) return "";

  string route = to_string(g.from(arcs.front()));
  for (int id : arcs) {
    route += '>';
    route += to_string(g.A[id].to);
  }
  return route;
}

inline void dumpPlan(const string& dir, World& W, Planner& P) {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(fs::path(dir), ec);
  if (ec) throw std::runtime_error("Cannot create output directory '" + dir + "': " + ec.message());
  const fs::path base(dir);

  auto open = [&](const string& name) -> std::ofstream {
    const fs::path path = base / name;
    std::ofstream f(path, std::ios::out | std::ios::trunc);
    if (!f.is_open()) throw std::runtime_error("Cannot open output file: " + path.string());
    return f;
  };

  auto finish = [&](std::ofstream& f, const string& name) {
    f.flush();
    if (!f.good()) throw std::runtime_error("Cannot write output file: " + (base / name).string());
  };

  auto csv = [](const string& s) -> string {
    if (s.find_first_of(",\"\r\n") == string::npos) return s;
    string value = "\"";
    for (char c : s) {
      if (c == '"') value += '"';
      value += c;
    }
    return value + '"';
  };

  static const char* ST[] = {
    "pending", "planned", "loading", "running", "done",
    "late", "lost", "cancelled", "unserved"
  };
  auto status = [&](int n) -> string {
    return n >= 0 && n < 9 ? ST[n] : "unknown";
  };

  vector<vector<int>> byShip(W.ships.size());
  for (size_t i = 0; i < W.ms.size(); ++i) {
    const Mission& M = W.ms[i];
    if (M.ship >= 0 && (size_t)M.ship < byShip.size() && M.status != M_CANCEL)
      byShip[M.ship].push_back((int)i);
  }
  for (auto& q : byShip) {
    sort(q.begin(), q.end(), [&](int a, int b) {
      const Mission& x = W.ms[a];
      const Mission& y = W.ms[b];
      return x.plannedStart != y.plannedStart ? x.plannedStart < y.plannedStart : x.id < y.id;
    });
  }

  vector<array<double, 5>> shortages;
  for (int p = 0; p < (int)W.pl.size(); ++p) {
    for (int r = 0; r < NRES; ++r) {
      const auto forecast = P.forecast(p, r, P.now_);
      if (forecast.need > 0) {
        shortages.push_back({
          (double)p, (double)r, forecast.days, (double)forecast.need, forecast.deadline
        });
      }
    }
  }

  {
    auto f = open("missions.csv");
    f << std::fixed << std::setprecision(2);
    f << "mission,src,resource,origin,dest,amount,priority,deadline_h,ship,departure_h,"
         "planned_arrival_h,route,route_hops,status,arrive_h,departure_time,delivered_qty,route_nodes\n";
    for (const Mission& M : W.ms) {
      const string nodes = routeStr(W.g, M.loadArcs);
      f << M.id << ',' << M.src << ',' << RES_NAME[M.res] << ',' << M.o << ',' << M.d << ','
        << M.amount << ',' << M.prio << ',' << M.deadline << ',' << M.ship << ','
        << M.plannedStart << ',' << M.plannedArr << ',' << csv(nodes) << ',' << M.loadArcs.size()
        << ',' << status(M.status) << ',' << M.arrive << ',' << M.plannedStart << ',' << M.delivered
        << ',' << csv(nodes) << '\n';
    }
    finish(f, "missions.csv");
  }

  {
    auto f = open("spacecraft_assignments.csv");
    f << std::fixed << std::setprecision(2);
    f << "ship_id,leg_index,mission_id,origin,destination,departure_time,arrival_time,cargo_qty\n";
    for (size_t s = 0; s < byShip.size(); ++s) {
      for (size_t i = 0; i < byShip[s].size(); ++i) {
        const Mission& M = W.ms[byShip[s][i]];
        f << s << ',' << i << ',' << M.id << ',' << M.o << ',' << M.d << ','
          << M.plannedStart << ',' << M.plannedArr << ',' << M.amount << '\n';
      }
    }
    finish(f, "spacecraft_assignments.csv");
  }

  {
    auto f = open("resource_allocation.csv");
    f << "src_planet,dst_planet,resource,allocated_qty,unmet_demand\n";
    for (const auto& a : P.allocPlan) {
      f << a.from << ',' << a.to << ',' << RES_NAME[a.res] << ','
        << (a.unmet ? 0LL : a.units) << ',' << (a.unmet ? a.units : 0LL) << '\n';
    }
    finish(f, "resource_allocation.csv");
  }

  {
    auto f = open("infrastructure.csv");
    f << "planet,facility\n";
    for (const auto& c : P.facChosen) {
      f << c.first << ',' << csv(FAC[c.second].name) << '\n';
    }
    finish(f, "infrastructure.csv");
  }

  {
    auto f = open("predicted_shortages.csv");
    f << std::fixed << std::setprecision(2);
    f << "planet,resource,days_until_empty,units_needed,delivery_deadline_h\n";
    for (const auto& s : shortages) {
      f << (int)s[0] << ',' << RES_NAME[(int)s[1]] << ',' << s[2] << ','
        << s[3] << ',' << s[4] << '\n';
    }
    finish(f, "predicted_shortages.csv");
  }

  {
    auto f = open("replanning_log.csv");
    f << std::fixed << std::setprecision(2);
    f << "event_time,event_type,target_id,action,old_plan,new_plan\n";
    for (const auto& e : P.evLog) {
      string action;
      auto addAction = [&](const char* name) {
        if (!action.empty()) action += '+';
        action += name;
      };
      if (e.invalidated > 0) addAction("invalidate");
      if (e.recomputed > 0) addAction("recompute");
      if (e.unchanged > 0) addAction("retain");

      f << e.t << ',' << csv(EV_NAME[e.type]) << ',' << e.obj << ',';
      if (action.empty()) {
        f << "no_change,none,none\n";
      } else {
        f << action << ",invalidated_decisions=" << e.invalidated
          << ";unchanged_decisions=" << e.unchanged
          << ",recomputed_decisions=" << e.recomputed
          << ";unchanged_decisions=" << e.unchanged << '\n';
      }
    }
    finish(f, "replanning_log.csv");
  }

  {
    auto f = open("civilization_plan.txt");
    f << std::fixed << std::setprecision(2);
    f << "CHRONOS NEXUS - CIVILIZATION PLAN\n================================\n\n";
    f << "CIVILIZATION SCORES\n-------------------\n"
      << "Score: " << P.S.score << "\nCompetition score: " << P.S.compScore
      << "\nSurvival: " << P.S.survival << "\nResource security: " << P.S.resSecurity
      << "\nEconomic: " << P.S.econ << "\nScience: " << P.S.sci
      << "\nTerritory: " << P.S.terr << "\nMission success: " << P.S.missionScore << "\n\n";

    f << "RESOURCE ALLOCATION (INITIAL PLAN)\n----------------------------------\n";
    long long allocated = 0, unmet = 0;
    for (const auto& a : P.allocPlan) {
      if (a.unmet) {
        unmet += a.units;
        f << "Unmet: planet " << a.to << " / " << RES_NAME[a.res] << " / " << a.units << '\n';
      } else {
        allocated += a.units;
        f << "Transfer " << a.from << " -> " << a.to << " / " << RES_NAME[a.res]
          << " / qty=" << a.units << " / unit cost=" << a.unitCost << " / hops=" << a.hops << '\n';
      }
    }
    f << "Allocated: " << allocated << "\nUnmet: " << unmet << "\n\n";

    f << "SPACECRAFT SCHEDULES\n--------------------\n";
    for (size_t s = 0; s < byShip.size(); ++s) {
      f << "Ship " << s << " / missions=" << byShip[s].size() << '\n';
      for (size_t i = 0; i < byShip[s].size(); ++i) {
        const Mission& M = W.ms[byShip[s][i]];
        f << "  Leg " << i << " / mission=" << M.id << " / " << M.o << " -> " << M.d
          << " / resource=" << RES_NAME[M.res] << " / cargo=" << M.amount
          << " / departure=" << M.plannedStart << " / arrival=" << M.plannedArr
          << " / delivered=" << M.delivered << " / status=" << status(M.status)
          << " / route=" << routeStr(W.g, M.loadArcs) << '\n';
      }
    }

    f << "\nINFRASTRUCTURE\n--------------\n";
    for (const auto& c : P.facChosen) {
      f << "Planet " << c.first << " / " << FAC[c.second].name << '\n';
    }
    f << "Facilities built: " << P.S.facBuilt << "\nValue: " << P.S.facValue
      << "\nCost: " << P.S.facCost << "\n\n";

    f << "CURRENT SHORTAGE FORECASTS\n-------------------------\n";
    for (const auto& s : shortages) {
      f << "Planet " << (int)s[0] << " / " << RES_NAME[(int)s[1]] << " / days=" << s[2]
        << " / needed=" << s[3] << " / deadline_h=" << s[4] << '\n';
    }

    f << "\nDYNAMIC REPLANNING (EVENT SUMMARY)\n----------------------------------\n";
    for (const auto& e : P.evLog) {
      f << "Time " << e.t << " / " << EV_NAME[e.type] << " / target=" << e.obj
        << " / invalidated=" << e.invalidated << " / recomputed=" << e.recomputed
        << " / unchanged=" << e.unchanged << " / duration_ms=" << e.ms << '\n';
    }

    f << "\nEXECUTION RESULTS\n-----------------\n"
      << "Missions: " << P.S.totalMissions << "\nOn time:" << P.S.completedOnTime
      << "\nLate: " << P.S.completedLate << "\nLost: " << P.S.failedLost
      << "\nUnserved: " << P.S.unserved << "\nDelivered: " << P.S.delivered
      << "\nShortage units: " << P.S.shortageUnits << "\nWaste units: " << P.S.wasteUnits
      << "\nTransport cost: " << P.S.transportCost << "\nFuel: " << P.S.fuel
      << "\nDistance: " << P.S.distance << "\nEvents: " << P.S.events
      << "\nReplanning ms: " << P.S.replanMs << "\nExecution ms: " << P.S.totalMs
      << "\nPeak memory MB: " << P.S.peakMB << "\n\n";

    f << "OPTIMIZATION\n------------\n"
      << "Scheduling: " << P.metaSched << "\nFlow: " << P.metaFlow
      << "\nInfrastructure: " << P.metaInfra
      << "\nScheduling search reduction (%): " << P.schedReduction
      << "\nFlow reduction (%): " << P.flowReduction
      << "\nRoute reduction (%): " << P.routeReduction << '\n';
    finish(f, "civilization_plan.txt");
  }
}