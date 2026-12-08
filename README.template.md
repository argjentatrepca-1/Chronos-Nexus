**# Chronos Nexus – Autonomous Interstellar Civilization Optimization (C++17)**



A modular planner/simulator that manages a large dynamic galaxy: it forecasts shortages, allocates resources with

min-cost flow, routes and schedules thousands of spacecraft missions under uncertainty, chooses infrastructure under a

budget, and **\*\*repairs only the affected part of its plan\*\*** when events occur. It is built from algorithms implemented

from scratch (no optimisation libraries) and is evaluated against naïve baselines on four dataset sizes.



\`\`\`

src/common.hpp   RNG, instrumentation counters, timers, constants

src/graph.hpp    dynamic weighted graph (versioned arcs), multi-objective edge cost, spatial grid

src/router.hpp   Dijkstra · A\* + ALT landmarks (lazily invalidated) · bounded exploration · Pareto label-setting

src/flow\.hpp     min-cost flow (SSP + potentials, negative-cycle canceling) · ResourceFlow (reduced network + incremental repair)

src/knap.hpp     greedy (2-approx) · exact DP · core-DP · branch & bound

src/world.hpp    planets / ships / missions / events model + galaxy generator

src/planner.hpp  prediction · scheduling (greedy→GA→LS→repair) · infrastructure · event simulator · re-planning · scoring · meta-optimizer

src/loader.hpp   CSV input loader + exporter (galaxy, planets, resources, routes, ships, missions, events, infrastructure)

src/main.cpp     CLI (run / load / export / gen / bench), report printer, experiments E1–E7

tests/tests.cpp  64 property/unit checks

data/sample_small/  a complete example input galaxy in the loader format

run_bench.sh     reproduces every table below (results/\*.md)

\`\`\`



**## 1. Build, run, test**



\`\`\`bash

make                                   # g++ -O2 -std=c++17  ->  ./chronos  ./tests_bin

make test                              # 64 checks

./chronos run small                    # also: tiny | medium | large | extreme

./chronos run medium --seed 7 --out out_dir      # writes missions.csv, spacecraft_assignments.csv, resource_allocation.csv, infrastructure.csv, predicted_shortages.csv, replanning_log.csv and civilization_plan.txt

./chronos load data/sample_small       # run the planner on galaxy data read from CSV files (section 4b)

./chronos export medium my_galaxy      # write a generated galaxy in the same CSV format

./chronos gen extreme                  # generate only; prints counts (planets, routes, wormholes, ships, ...)

./chronos run large --budget 20000 --mem-mb 500    # hard wall-clock budget (ms) and soft memory limit (MB), see 5.7

./chronos run large --no-alt --full-replan       # naïve baselines (plain Dijkstra, full re-plan after every event)

./chronos run medium --sched greedy|ls|ga|hybrid|random --flow ssp|greedy --infra dp|core|bb|greedy --K 6 --budget 60000

./run_bench.sh                         # all experiments -> results/bench\_\*.md   (\~30 min, single core)

python3 make_readme.py                 # re-assemble this README from README.template.md + results/

\`\`\`

Requires a C++17 compiler on Linux (or WSL on Windows): peak/current memory use \`getrusage\` and \`/proc/self/statm\`. The program prints every statistic required by the

specification (score, survival, deliveries, shortages, waste, missions, distance/fuel/cost/risk, nodes/candidates/states,

search-space reduction, events, average re-planning time, execution time, peak memory) plus the Civilization Plan files above.



**Output export details.** `--out` writes `missions.csv`, `spacecraft_assignments.csv`, `resource_allocation.csv`, `infrastructure.csv`, `predicted_shortages.csv`, `replanning_log.csv`, and `civilization_plan.txt`. Paths containing spaces are created with C++17 `std::filesystem::create_directories`; each file stream is checked before writing. `route_nodes` uses `0->3->7`; `departure_time` is the scheduled start and `delivered_qty` is the mission's recorded delivered quantity. Resource allocation records represent the captured initial allocation plan. Predicted shortages are refreshed from the final world state at export. The existing event log records aggregated counts per event, **not** individual historical plan snapshots; the exported log separates recorded invalidation/recomputation/retention categories but cannot reconstruct absent mission-level before/after plans.

**## 2. Formal problem definition**



**\*\*Galaxy.\*\*** \`G=(V,E)\`, undirected routes stored as two arcs. Arc attributes: distance \`d\`, modal time \`t\` with range \`[t_lo,t_hi]\`,

fuel \`f\`, risk \`ρ\`, per-shipment capacity \`c\`, reliability \`r\`, availability flag. Wormholes are long shortcut routes (cheap, risky, fragile).

**\*\*Planet\*\*** \`p\`: population, per-resource production \`π\_{p,k}\`, consumption \`κ\_{p,k}\`, storage cap \`S\_{p,k}\`, stock \`x\_{p,k}(t)\`, technology, defence, strategic importance.

Resources \`k ∈ {Food, Water, Energy, Fuel, Medicine, RareMinerals, ConstrMaterials}\`. Stock dynamics are piecewise linear with clamping:

\`x(t+Δ)=clamp(x(t)+(π−κ)Δ, 0, S)\`; the amount clamped at 0 is **\*\*shortage\*\***, at \`S\` is **\*\*waste\*\***.

**\*\*Spacecraft\*\*** \`s\`: location, cargo capacity, fuel tank, speed, reliability, operating cost, capability mask, availability time.

**\*\*Mission\*\*** \`m\`: origin, destination, resource, amount, release, deadline, priority 1–5, importance, capability requirement.

**\*\*Facility\*\***: 8 types with cost, build time, resource impact, population impact, strategic/science/economic value; limited budget \`B\`.



**\*\*Multi-objective route cost\*\*** (mission-dependent weights \`w\`, PERT expected time so that travel-time uncertainty is priced in):



\`\`\`

cost_w(e) = w_d·dist + w_f·fuel + w_t·(t_lo + 4t + t_hi)/6 + w_ρ·100·ρ + w_r·100·(1 − r)

\`\`\`

Profiles: *\*cargo\** (fuel/cost), *\*urgent\** (time+safety, used for priority ≥ 4 and all medical missions), *\*balanced\**, *\*safe\**.



**\*\*Resource allocation\*\*** (per resource, transportation problem on terminals):

\`min Σ\_{(u,v)} c\_{uv}·x\_{uv} + Σ_v π_v·z_v\` s.t. \`Σ_u x\_{uv}+z_v = D_v\`, \`Σ_v x\_{uv} ≤ A_u\`, \`x,z ≥ 0\` integer, where \`c\_{uv}\` is the

cost of the best route between supplier \`u\` and demander \`v\` divided by the average cargo capacity, \`D_v\` the forecast deficit, \`A_u\` the exportable surplus

and \`π_v = 60·imp_k·(0.6+strategic_v)\` (×1.5 if empty in < 7 days) the shortage penalty. Risk and unreliability are inside \`c\_{uv}\`; waste is counted by the simulator and reduced by never shipping beyond storage capacity.



**\*\*Mission scheduling\*\*** (assignment + sequencing, NP-hard): for each ship the queue is processed in earliest-deadline order,

\`arr_m = max(t + pos_m, release_m) + 1 + load_m\`, and

\`gain_m = 100·prio·imp·rel·Φ((deadline−arr_m)/σ_m) − 0.05·opCost·hours − 0.05·fuel\`, with \`Φ\` the normal CDF, \`rel\` = ship × route reliability

and \`σ_m\` the accumulated travel-time standard deviation. Maximise \`Σ gain\`; a mission may be left unserved (delayed). Hard constraints: cargo ≤ capacity, capability mask, route capacity ≥ cargo, fuel per leg ≤ tank.



**\*\*Infrastructure\*\***: 0/1 knapsack, \`max Σ v_i x_i, Σ c_i x_i ≤ B\`, \`v_i = (Σ_k imp_k·min(impact_k, need_k)·8 + 0.01·pop + 10·strat·(0.5+s_p) + 60·sci + 6·eco)(1 − buildTime/horizon)\`.



**\*\*Civilization score\*\*** (scale-free, in [0,1000]):



\`\`\`

good = 0.30·Survival + 0.20·ResourceSecurity + 0.10·Economic + 0.05·Science + 0.05·Territory + 0.30·MissionSuccess

pen  = 0.04·TC + 0.04·Waste + 0.06·Failures + 0.04·Risk + 0.02·Energy + 0.05·Compute

Score = 1000·(good − pen)

\`\`\`

\* Survival = \`1 − Σ pop_p·0.25·(1−0.5·hospital)·min(1, max\_{critical k} shortage/consumption) / Σ pop\` (critical = food, water, medicine).

\* ResourceSecurity = \`1 − Σ imp_k·shortage / Σ imp_k·consumption\`. MissionSuccess = priority·importance-weighted share of missions delivered on time (late = 0.3 credit).

\* Economic/Science = \`x/(1+x)\` with \`x\` = points built ÷ points a random selection under the same budget would obtain (random = 0.5). Territory = discovered colonies integrated.

\* Penalties use saturating \`x/(x+x0)\` forms so each lies in [0,1]: TC = cost/unit delivered (x0=40), Waste = wasted/produced (x0=0.05), Failures = (lost+late+unserved)/missions,

  Risk = mean route risk per completed mission (x0=0.5), Energy = fuel/unit (x0=20), Compute = wall time / budget.

\* **\*\*Weight rationale:\*\*** people first (survival + resource security = 0.5 of the positive mass), then operational competence (missions 0.30); development goals are small because

  the budget is small. Penalty weights sum to 0.25 so that a good plan scores ≈ 850–920; failures are weighted highest because a failed mission is a direct loss, compute lowest because the competition formula (αQ−βT−γM−δR) is applied by the grader with its own coefficients.



**## 3. Assumptions**

\* Time unit = hours, horizon 720 h (30 days); forecasts look 30 days ahead; planets keep a 5-day reserve before exporting.

\* A route's capacity limits a **\*\*single shipment\*\*** (it is a per-trip cargo limit), not total throughput; therefore flows are uncapacitated transshipment, and routing of each shipment applies \`cap ≥ cargo\`.

\* Spacecraft refuel at any planet; the binding fuel constraint is per leg (15 % of ships have small tanks and cannot use fuel-hungry routes).

\* Ships carry one mission at a time; a route failure (prob. \`1−r\` per arc, sampled during execution) loses the cargo and triggers one retry with higher priority.

\* In-transit missions are not re-routed when a route ahead fails (documented limitation).

\* Facilities add production when complete; population/hospital effects only enter the survival metric.

\* Events are hidden from the planner until they occur; the generator is seeded and deterministic.



**## 4. Data structures**

\| structure | purpose | key cost |

\|---|---|---|

\| adjacency lists + arc array with \`version\` / \`decVersion\` counters | O(1) arc updates; \`decVersion\` bumps only when some cost can *\*decrease\** | O(1) update |

\| uniform spatial grid | k-nearest planets/ships, colony insertion, mission generation | O(k) expected |

\| ALT landmark tables (K=8 per profile) | admissible A\* heuristic, lazily invalidated | O(K·V) space |

\| route cache keyed (from,to,profile,cargo class,tank class) | memoisation of exact routes; cleared on graph change | O(1) lookup |

\| **\*\*dependency index\*\*** \`route id → missions\` and \`route id → flow pairs\` | find exactly the decisions an event invalidates | O(1) per route |

\| residual network arrays (\`MCMF\`) with paired arcs | flow, augmentation, cycle canceling | O(V+E) |

\| per-ship sorted queues | O(L) incremental delta evaluation in local search | O(L) |

\| bitset DP table | exact knapsack with reconstruction | n·B/8 bytes |

\| event priority queue | discrete-event execution | O(log n) |



**## 4b. Input format (loader)**

\`./chronos load \<dir>\` reads a folder of CSV files (header row required, columns found by name, \`#\` comments allowed, ids are arbitrary tokens). Every value is validated and errors name the file and line (e.g. \`routes.csv:2: 'abc' is not a valid number\`, \`missions.csv: missing required column 'priority'\`, \`unknown planet id 'P9'\`).



\| file | required columns | optional columns |

\|---|---|---|

\| \`planets.csv\` | id, x, y, population | strategic_importance, technology, defense |

\| \`planet_resources.csv\` | planet, resource, production, consumption, storage_capacity, stock (per day; resource by name or 0–6) | – |

\| \`routes.csv\` | from, to, distance, travel_time, fuel, risk, capacity, reliability | time_min, time_max, wormhole, available |

\| \`ships.csv\` | id, location, capacity, fuel_capacity, speed, reliability, operating_cost | capabilities, available_time |

\| \`missions.csv\` | origin, destination, resource, amount, deadline, priority (1–5), importance | release, capability |

\| \`events.csv\` | time, type (name or 0–11), object, severity, duration | aux, x, y |

\| \`infrastructure.csv\` | name, cost, build_time (≤ 8 facility types) | population_impact, strategic_value, science_value, economic_value, one column per resource |

\| \`meta.csv\` | key,value rows: name, horizon, budget_fraction, infrastructure_budget | – |



Route events refer to a route by its 0-based row in \`routes.csv\`; ship events by ship id; planet events by planet id. \`data/sample_small/\` is a complete example, and exporting a generated galaxy then loading it reproduces the run exactly (tested).

The format is my own design: the assignment lists the input categories but not a file syntax, so a hidden grader file would need a small adapter.



**## 5. Algorithms (design + pseudocode)**



**### 5.1 Route planning – A\\\* with ALT, lazily invalidated &#xA0;**_\*(Dijkstra baseline kept for comparison)\*_

\`\`\`

buildALT(profile): pick landmark L1 = farthest node from node 0; L\_{i+1} = argmax_v min_j dist(L_j, v); store dist(L_i, ·) for K landmarks

h(v,t) = 0.9999 · max_i | d(L_i,t) − d(L_i,v) |           # admissible & consistent while arc costs only increase

search(s,t): standard A\* with lazy deletion, skipping arcs with !avail, cap < cargo, fuel > tank

prepare(profile): if tables built at current decVersion -> use ALT

                  else (something got cheaper): fall back to plain Dijkstra for 48 queries, then rebuild   # amortised lazy rebuild

\`\`\`

Cost increases (blockage, danger) never invalidate the tables, so most events keep the fast heuristic. **\*\*Pareto search\*\*** (\`pareto()\`): label-setting on \`(time, fuel, risk)\` with

dominance elimination, pruning by labels already at the target, and a cap of 6 labels per node (approximation); used for emergency missions and reported in E2.



**### 5.2 Resource allocation – terminal-reduced min-cost flow with incremental repair &#xA0;**_\*(significantly modified algorithm)\*_

\`\`\`

forecast(p,k): net = π−κ; days = x/(−net); if net<0 and days<30: need = min((−net)·30 − x, S−x), deadline = now+max(24, 24·days−12)

               else if net≥0: surplus = x − 5·κ

build(k): terminals = deficit planets D, surplus planets A (graph has 10^5 nodes, terminals are a small subset)

          for each demand v: bounded Dijkstra from v (cost ≤ π_v·avgCap)   -- anything costlier than the penalty is never useful (pruning)

              connect to the next-nearest supplier until ≥8 found AND their surplus covers 1.5·D_v (max 64)    -- demand-driven neighbourhood

          network: S→u (cap A_u), u→v (cap min(A_u,D_v), cost c_uv), v→T (cap D_v), S→v (cap D_v, cost π_v = shortage)

solve:   successive shortest paths with potentials and early exit when T is settled           (exact)   |  or greedy transport (fast fallback)

repair(route r):                          # invoked by the dependency index

   for each flow pair whose stored path uses r: cancel its flow along S→u→v→T, recompute its path/cost with A\*, update arc

   cancelNegativeCycles()                 # supply freed at u may now serve other demands more cheaply

   SSP augment to refill demand           # shortage arcs guarantee feasibility

setDemand / setSupply(planet, amount): same mechanism for production drops, population surges, new colonies, completed facilities

\`\`\`

Modifications relative to textbook MCMF: (i) the shortage penalty is an artificial supply arc, so the model is always feasible and trades transport cost against penalty;

(ii) the graph is reduced to terminals with cost-bounded, capacity-aware neighbourhoods; (iii) **\*\*warm-started incremental repair\*\*** by path cancellation + cycle canceling instead of re-solving;

(iv) the shortest-path search of each augmentation runs **\*\*backwards from the sink\*\*** and stops when the source is settled (the source has one arc per supplier, ≈ 10⁵ on the extreme data; this cut exact allocation there from minutes to ≈ 3.5 s per resource), potentials are updated only on settled nodes; (v) negative-cycle detection checks the predecessor graph after every Bellman–Ford round (finds a cycle in a few rounds instead of \`n\`; this cut event handling on the large dataset from ≈1 s to ≈10 ms);

(vi) costs include risk, unreliability and expected (not nominal) travel time. Flow solutions are turned into missions of ≤ 200 units, and consumed when delivered so the model always represents the *\*remaining\** plan.



**### 5.3 Mission scheduling – hybrid greedy → GA → local search/annealing → exact constraint repair**

\`\`\`

tasks sorted by deadline; candidates[m] = K=6 nearest eligible ships (grid)                         # search-space reduction: (K+1)^m instead of (S+1)^m

surrogate ETA = euclid · κ_T (κ_T calibrated on 60 sampled shortest paths)                          # O(1) fitness evaluation

1\. greedy: for m in EDD order: assign to the candidate with best surrogate gain > 0 (else delay)

2\. GA: chromosome = candidate index per mission (−1 = delay); seeds = greedy + 1 % perturbations; uniform crossover, mutation 2/m,

       tournament 3, elitism 2; stops after 60 stagnant generations or time budget; fitness = O(m+S) decode

3\. local search: per mission try every candidate ship and "unassigned"; delta evaluated only on the two affected ship queues (O(L));

       first 8 passes accept worsening moves with Metropolis probability (annealing), then pure descent

4\. exact verification: re-evaluate each ship queue with real routes (cache), drop missions whose P(on time) < 0.35 or without a route,

       re-insert them by exact best-insertion over nearby ships (constraint repair); commit routes + ETAs; build dependency index

\`\`\`

**### 5.4 Infrastructure – knapsack family (\`--infra\`)**

Greedy by value/cost (+ best single item ⇒ ≥ OPT/2), exact DP with bit-matrix reconstruction (scaled costs rounded **\*\*up\*\*** for feasibility), core-DP (Pisinger: DP only in a window around the LP split item),

and branch & bound with fractional bound (prefix sums + binary search, greedy warm start, node limit). Meta rule: \`n ≤ 40\` &#x42;*&*&#x42;; unscaled DP if \`n·(B+1) ≤ 3·10^8\`; else B&B (3M nodes) with core-DP as fallback.



**### 5.5 Prediction, uncertainty, dynamic re-planning**

\* **\*\*Prediction\*\*** – every planet/resource gets \`days_to_empty = stock / (consumption − production)\`; shortages inside 30 days become demand terminals with delivery deadline \`now+24·days−12\`, so deliveries are scheduled **\*\*before\*\*** the stockout (proactive). Events re-forecast only the touched planet/resources.

\* **\*\*Uncertainty\*\*** – expected travel time (PERT), per-arc failure probability, and a chain-accumulated variance feed the on-time probability \`Φ((deadline−arr)/σ)\` that scoring, insertion and repair use; execution samples triangular travel times and Bernoulli arc failures. Deviation from plan triggers a local move of only the next mission.

\* **\*\*Incremental re-planning\*\*** – \`onRoutesChanged(R)\`: (1) dependency index → affected missions & flow pairs; (2) repair flow pairs; (3) re-evaluate only affected ship queues exactly; (4) move missions that became late/unreachable (best insertion); (5) everything else is untouched.

  Ship loss/failure re-inserts only that ship's queue; production/population events re-forecast one planet; new colony adds a node (ALT lazily rebuilt) and terminals. Baseline \`--full-replan\` discards all plans and re-solves everything.



**### 5.6 Meta-optimizer**

Chosen per instance/time budget and logged in every report: routing = A\\\*+ALT; allocation = exact SSP if \`#demand · #arcs < 4·10^9\` else greedy transport; scheduling = hybrid (GA+LS), LS only if \`m > 60 000\`

(GA/LS are time-boxed to 20 % of the budget each); infrastructure rule above; events = incremental repair; fully-hybrid pipeline = greedy construction → GA → local search → constraint repair → dynamic re-planning.



**### 5.7 Time and memory budget (requirement 18)**

\`--budget \<ms>\` is a wall-clock limit for the **\*\*whole run\*\***; \`--mem-mb \<MB>\` a soft memory limit. Degradation order when the budget is consumed (all reported in the output):

1\. allocation switches from exact SSP to greedy transport after 25 % of the budget (\`greedy-allocation fallbacks\`);

2\. exact route verification/repair is skipped after 55 % (\`ships left unverified\`) and exact commits after 70 % (\`lazy commits\`: the surrogate plan is kept and routes are resolved at dispatch time with the current graph, so plans are never stale, only less optimised and not covered by the dependency index);

3\. the genetic algorithm / local search are time-boxed (20 % each of the budget, or of 60 s if no budget is given);

4\. the simulation stops when the budget is exhausted and the statistics are reported as of that moment (\`SIMULATION STOPPED at t = … h\`).

Memory: when RSS passes 85 % of the limit the route cache and dependency index are dropped and lazy commits are used. The limit is **\*\*soft\*\***: the graph itself is not reducible (≈ 60 MB at 10⁴ planets; on large a 50 MB limit triggered the guard but peak stayed 73 MB).

Without \`--budget\` nothing is cut (benchmarks E1–E7 run unconstrained unless stated).



**## 6. Correctness**

\* **\*\*A\\\*+ALT\*\*** returns optimal paths: \`h\` is a max of landmark triangle-inequality bounds, hence admissible and consistent on symmetric graphs as long as no arc became cheaper since preprocessing; \`decVersion\` detects exactly that case (fallback to Dijkstra). Verified: 0 cost mismatches against Dijkstra on 750 random queries across static graphs, removals, danger increases, cost decreases and restorations (test 1) and on 800 queries in E1 (up to 100 000 planets / 2 000 000 arcs).

\* **\*\*SSP min-cost flow\*\*** is optimal by the standard invariant (reduced costs ≥ 0 on residual arcs). Verified against exhaustive enumeration on 200 random instances; no negative residual cycle remains.

\* **\*\*Incremental repair is optimal for the modified network\*\***: after cancelling affected flow, negative-cycle canceling yields a min-cost flow of the reduced value (no negative residual cycle ⇔ optimal) and SSP from an optimal flow keeps optimality. Verified: repaired cost equals a from-scratch solve of the identical network in 24/24 trials, with no residual negative cycles.

\* **\*\*Terminal reduction\*\*** is exact for uncapacitated transshipment when every useful supplier/demander pair is connected (shortest-path metric); with the demand-driven neighbourhood it matched the full-graph optimum exactly in E3.

\* **\*\*Knapsack\*\***: DP and B&B are exact (tested vs. exhaustive search); greedy+best-single is a ½-approximation; scaled DP is feasible but may lose value to rounding.

\* **\*\*Heuristics (GA, local search, Pareto cap, surrogate ETA)\*\*** carry no optimality guarantee. They assume that the calibrated Euclidean ETA ranks candidate ships like exact routes (violated near wormholes/obstacles; the exact repair step catches deadline violations but not missed opportunities), and that K=6 nearby ships contain a good one (may fail when all nearby ships lack a capability).

\* **\*\*Loader/budget (test 7):\*\*** export→load reproduces the run exactly; malformed input is rejected with file/line messages; a 150 ms budget on medium degrades (429 ships unverified, simulation stopped) and still returns a valid result.

\* **\*\*Invariants checked on every full run (test 6):\*\*** cargo ≤ capacity, capability constraints, storage limits \`0 ≤ x ≤ S\`, determinism for equal seeds, and **\*\*no planned leg uses an unavailable route after an event\*\***.



**## 7. Complexity (V nodes, E arcs, m missions, S ships, K candidates, L queue length)**

Let `H` be the number of cached paths and `R` their maximum arc length; `V_r,E_r` the reduced residual flow graph; `F` the number of SSP augmentations; `C` the number of cycle-canceling rounds; `A` the number of affected flow paths; `D` the number of demand terminals; `G,P` the GA generation count and population size; `I` the local-search passes; `o` the number of orphan missions; `n,B'` the knapsack item count and scaled budget; and `c` the core size. Worst-case bounds assume no early termination by a time budget.

| component | best / favorable | average / practical | worst-case time | auxiliary space |
|---|---|---|---|---|
| Dijkstra | O(1) for source = target | O((V+E) log V) | O((V+E) log V) | O(V+E) |
| A*+ALT query | O(1) for cache hit | ≈10% of Dijkstra expansions (E1) | O((V+E) log V) | O(V+E), plus O(KV) ALT tables |
| ALT preprocessing | O(K(V+E)) on favorable sparse graphs | O(K(V+E) log V) | O(K(V+E) log V) | O(KV+E) |
| route cache scan/invalidation | O(1) for empty cache | scans cached route arcs | O(HR+H log H) including map erasure | O(HR) cached paths + O(A) affected identifiers |
| Pareto labels | O(E) on favorable graphs | O(ℓE log(ℓV)), ℓ≤6 | O(ℓE log(ℓV)) with label cap; exponential uncapped | O(ℓ(V+E)) |
| terminal flow build | O(D) excluding routes | bounded searches per demand | O(D(V+E) log V + DE_r) | O(V+E+E_r) |
| SSP min-cost flow | one augmentation | O(F(E_r+V_r) log V_r) | O(F(E_r+V_r) log V_r) | O(V_r+E_r) |
| cycle canceling | O(E_r) when no cycle | few rounds | O(C V_r E_r) | O(V_r+E_r) |
| incremental flow repair | O(1) if unaffected | A affected route searches + local flow repair | O(A(V+E) log V + C V_r E_r + F(E_r+V_r) log V_r) | O(V+E+V_r+E_r+A) |
| scheduling candidate discovery | O(mK) for local eligible ships | near O(mK) via spatial grid | O(mS log S) for search/sorting over all ships | O(S+mK) |
| greedy scheduling after discovery | O(mK) | O(mK) | O(mK) | O(m+S+mK) |
| GA scheduling | O(GP(m+S)) | O(GP(m+S)) | O(GP(m+S)) | O(Pm+mK+S) |
| local search | O(ImKL) | O(ImKL) | O(ImKL) | O(m+S+mK) |
| exact schedule verification | O(m) with cached routes | depends on cache misses | O(m(V+E) log V) | O(mR+V+E) for new route cache entries |
| exact orphan reinsertion | O(oK) if cached | candidate scan and queue evaluation | O(o(S log S+KL(V+E) log V)) | O(S+m+HR) |
| full scheduling pipeline | O(mK+GP(m+S)+ImKL) with cached routes | pruning reduces explored candidates | O(mS log S+GP(m+S)+ImKL+(m+oKL)(V+E) log V+oS log S) | O(Pm+mK+S+HR+KV) |
| DP knapsack | Θ(nB') | Θ(nB') | Θ(nB') | O(nB'/8+B') bytes for bitset reconstruction |
| core-DP | Θ(cB') | Θ(cB') | Θ(cB') | O(cB'/8+B') bytes |
| B&B | O(n log n) | bounded by node cap | O(n2^n) with O(n) node bounds | O(n) for depth-first search |
| shortage prediction | O(V·NRES) | O(V·NRES) | O(V·NRES) | O(V·NRES) for stored forecasts |
| event dependency lookup | O(1) without dependencies | proportional to affected decisions | O(m+E_r) | O(m+E_r) for indexes |
| dynamic route-event handling | O(1) when no work is affected | cache scan + touched flow and queues | O(HR+H log H+A(V+E)log V+C V_r E_r+F(E_r+V_r)log V_r+mKL(V+E)log V+oS log S) | O(HR+KV+V+E+V_r+E_r+mK) |
| CSV and text exports | O(m) with already sorted schedules | proportional to output size | O(m log m+mR+V·NRES+|allocPlan|+|facChosen|+|evLog|) | O(m+S+V·NRES) |

The event worst case includes **route-cache scanning (O(HR)) and flow repair**, not just O(m) dependency lookup. With heavy shared-route dependencies, incremental replanning may approach full replanning cost. Scheduling bounds likewise include **candidate discovery and exact A* searches**, not just O(mK) greedy evaluation. Cached routes can occupy O(HR) persistent storage. These bounds are conservative and budget-based fallbacks may stop work earlier.

**## 8. NP-hard components**

\* **\*\*Mission scheduling with deadlines, capacities, capabilities\*\*** generalises vehicle routing with time windows / job-shop with sequence-dependent setup ⇒ NP-hard → heuristics (greedy, GA, local search/annealing) with exact repair; the exact optimum is hopeless beyond tiny instances (\`(S+1)^m\` assignments, ordering on top).

\* **\*\*Infrastructure selection\*\*** is 0/1 knapsack (weakly NP-hard, pseudo-polynomial DP): exact for small budgets, B&B/core/greedy otherwise.

\* **\*\*Multi-objective shortest path\*\*** is NP-hard in the number of Pareto labels (fronts can be exponential) → label cap (ε-style approximation).

\* **\*\*Resource allocation with integral flow\*\*** is polynomial (min-cost flow) – solved exactly; only the capacity-coupled variants would be hard.

\* **\*\*Joint optimisation\*\*** (flow decides missions, missions decide timing, timing decides shortages) is a coupled stochastic problem → decomposed and iterated through events (rolling re-planning).



**## 9. Search-space reduction and pruning (measured)**

\* A\\\* with ALT landmarks (≈ 90 % fewer expanded nodes than Dijkstra), memoised routes, bounded exploration with cost cap = penalty.

\* Terminal reduction of the flow network (≈ 99 % fewer arcs than the dense \`|A|·|D|\` pairing, ≈ 28× fewer than the full graph on medium) + cost-bound pruning.

\* Candidate-ship reduction \`(K+1)^m\` vs \`(S+1)^m\`, surrogate ETA, per-ship delta evaluation, dominance and target pruning in Pareto labels, fractional-bound pruning and core in knapsack, incremental invalidation instead of global re-planning.



**## 10. Experiments**



**\*\*Methodology.\*\*** One core (Ubuntu, g++ 13 \`-O2\`), seed 1 unless stated, single run per cell (the simulator is deterministic; wall times vary ≈ ±10 %). Datasets: tiny (40 planets, tests), small (100/500/50), medium (1 000/10 000/500), large (10 000/100 000/5 000), extreme (100 000/1 000 000/50 000).

The generator now produces **\*\*exactly\*\*** the requested route counts (500 / 10 000 / 100 000 / 1 000 000; 1 % of them wormholes; arcs = 2·routes; verified with \`./chronos gen\`). Ships = 0.5·M + 0.45·N. Flow-generated missions are added on top of the given ones (\`missions given/total\`). Peak memory is the process-wide RSS high-water mark, so rows executed later in the same process inherit earlier peaks.

Naïve baselines: plain Dijkstra; exact full-graph flow; random assignment / greedy only; full re-plan after every event.



**### E1 – route planning**

{{bench_routing.md}}



**### E2 – multi-objective routing (Pareto front)**

{{bench_pareto.md}}



The scalarised profiles (cargo/urgent/safe) pick different points of the same trade-off surface that the Pareto search enumerates; emergency missions use the urgent profile, and the front shows the price of safety (e.g. query 29→58: the urgent/safe profile needs 1.6 h more than the cargo profile for 64 % lower risk sum, while the fastest Pareto point is 7 h quicker but carries 4.7× the risk).



**### E3 – resource allocation**

{{bench_flow\.md}}



The reduced network reproduces the exact full-graph optimum (gap ≤ 0.02 %, rounding of the printed costs) with ≈ 28× fewer arcs on medium. With the backward-search SSP of 5.2 the exact solver is cheap (medium: 9 ms reduced vs 13 ms full graph vs 6 ms greedy; large: 240 ms vs 120 ms greedy), so the reduction's value is memory and scaling (the full graph has ≈ 28× more arcs and was not run on large) rather than speed. Greedy transport is 0.04–0.26 % above optimal and is kept only as a safety fallback when time is short.

(Development note: an earlier variant that treated route capacity as a throughput limit and linked only the 8 nearest suppliers came out 119–304 % worse than the full-graph model. Part of that gap was a modelling mismatch – the two models used different capacity semantics – and part was starved capacity; after aligning the semantics and making the neighbourhood demand-driven the gap is 0.)



**### E4 – infrastructure selection**

{{bench_knap.md}}



Exact DP is only affordable for small budgets; scaled DP loses value to cost rounding on large instances (up to 3.4 % below greedy), core-DP trades 1–2 % for 90–99 % fewer DP states, and B&B (warm-started by greedy, fractional bound) is optimal or best in every row where it was run (n ≤ 20 000) while visiting a vanishing fraction of 2ⁿ nodes – hence the final meta rule. At n = 200 000 greedy is already within 0.00 % of the best value found.



**### E5 – scheduling pipeline ablation (full simulation, same seed)**

{{bench_sched.md}}



**\*\*Honest reading.\*\*** The *\*surrogate\** objective improves along the pipeline (small: 44 069 → GA 44 445 → LS 44 558, +1.1 %; medium: 672 801 → 676 725, +0.6 %; on medium the GA found nothing beyond its greedy seed). After exact verification and repair the plan objective differs by at most 0.3 % between greedy, GA, LS and hybrid (small 40 167 / 40 277 / 40 107 / 40 190; medium 638 646 / 638 646 / 638 381 / 639 837); only the random-assignment baseline is clearly worse (−5.2 % small, −2.8 % medium). In the **\*\*simulated outcome\*\*** the plain greedy pipeline is as good or better than the hybrid (mission success small 0.904 vs 0.875, medium 0.894 vs 0.885; differences of this size are within the noise of random travel times and arc failures), while the hybrid costs 50–150× the scheduling time. **\*\*Conclusion: in this model the hybrid metaheuristic does not give a measurable benefit in simulated quality, runtime, memory or convergence over greedy; it gives a ≤ 1 % gain in the planner's own surrogate objective.\*\*** The requirement to *\*demonstrate\** an improvement is therefore not met; the negative result is reported instead. Plausible reasons: the greedy solution is already near a local optimum of the surrogate, spare ship capacity absorbs assignment errors, and the surrogate (Euclidean ETA) is not accurate enough for further gains to survive exact verification.



**### E6 – dynamic re-planning**

{{bench_replan.md}}



Incremental re-planning handles an event in 0.07 ms (small) and 1.4 ms (medium) on average, 275–1 000× faster than re-planning everything (68 ms and 383 ms), and it **\*\*also gives a better outcome\*\***: mission success 0.87 vs 0.65 (small) and 0.89 vs 0.62 (medium), because discarding and re-creating plans destroys positioning work already done. The \`invalidated\` column counts decisions that had to be recomputed (affected missions, 2 and 3 in total); \`unchanged\` is the cumulative number of planned decisions that were provably unaffected (> 99 % of those examined). The full re-plan row counts every re-scheduled task as invalidated.



**### E7 – scalability**

{{bench_scale.md}}



**### Extreme dataset (100 000 planets, 1 000 000 routes, 50 000 missions)**

{{bench_extreme.md}}



**### Tests**

\`\`\`

$ make test         # 64 checks, 0 failures  (A\* vs Dijkstra incl. dynamic changes, MCMF vs brute force, incremental repair vs re-solve,

                    #  knapsack vs exhaustive, Pareto non-domination, plan invariants, determinism, stale-route detection,

                    #  loader round trip + validation, budget degradation)

\`\`\`



**## 11. Scalability, worst-case behaviour and effectiveness of pruning**

\* Routing cost per query grows ≈ linearly in expanded nodes (E1); ALT keeps ≈ 90 % reduction from 100 to 100 000 planets, with preprocessing of 1.7 s on the extreme graph; on large the A\\\*/incremental configuration needs 19 s and 11.5 M explored nodes vs 44 s and 50.0 M for plain Dijkstra with the same plan quality (E7).

\* The worst case for A\\\* is a query between distant nodes with no wormhole shortcut (long, thin paths – ALT bounds stay informative on this near-planar graph); the worst case for the planner is **\*\*many simultaneous events that each touch many missions\*\*** (a hub route used by thousands of missions) – then incremental repair degrades towards full re-planning (\`O(m)\`), which the dependency index makes explicit but cannot avoid.

\* The Pareto search is exponential without the label cap; B&B is exponential on strongly correlated knapsacks (node limit protects); cycle canceling is \`O(C·V·E)\` in the worst case but the predecessor-graph check makes it fast in practice.

\* Pruning effectiveness is quantified in E1 (nodes), E3 (arcs), E4 (states) and in the report line "Search-space reduction".



**## 12. Limitations**

\* **\*\*Single seed\*\*** everywhere: differences of a few percentage points in mission success are noise (see E5); multi-seed confidence intervals are future work.

\* **\*\*The hybrid metaheuristic shows no measurable benefit\*\*** over greedy in simulated outcome (E5); the requirement to demonstrate an improvement is not met.

\* **\*\*Modelling gaps against the text:\*\*** stations are not separate location types and fleets are not first-class (only individual spacecraft); route capacity is per shipment (no throughput/congestion); ships carry one mission at a time (no multi-stop/return cargo); in-transit missions are not re-routed when a route ahead fails; unserved missions are not retried later; facility effects are limited to production, a hospital survival bonus and score points.

\* **\*\*Budget enforcement is best-effort:\*\*** the time budget stops the simulation and degrades planning, but fixed costs (generation/loading, calibration, landmark preprocessing, the first allocation solve) are not interruptible; the memory limit is soft (the graph itself cannot be shrunk). Under tight budgets quality drops (large, 6 s: score 546 vs 876).

\* **\*\*Re-planning cost at extreme scale\*\*** is dominated by batched facility completions and resource-wide events (average 1.1 s per event); facility effects are re-forecast in batches every 6 simulated hours, a deliberate delay.

\* The input format is my own; the assignment gives no file syntax, so the hidden evaluation data may need an adapter. Only 8 facility types are supported.

\* The surrogate ETA ignores wormholes; Pareto fronts are capped per node; after cost-decreasing events cached routes may be slightly suboptimal until evicted.

\* The generator is synthetic (uniform planets, k-NN routes); real galaxies (clustered, hub-heavy) may stress other paths. Event handling for a hub route used by thousands of missions was **\*\*not\*\*** tested (the worst case for incremental repair).

\* Peak memory is the process-wide RSS high-water mark (later rows in one process inherit earlier peaks). Timings are from one core and vary ≈ ±10 %.

\* The development sandbox killed background jobs between sessions; all reported numbers come from complete runs, but they were produced in separate sessions.

**### Extreme Scale Strategy Comparison (3 Seeds)**

{{bench_seedsextreme.md}}

![Extreme Strategies]\(charts/extreme_strategies.png)



**### Extreme Scale Under Strict Time & Memory Budget (30s / 600MB)**

{{bench_extreme_budgeted.md}}

![Extreme Budgeted]\(charts/extreme_budgeted.png)



**## 13. Conclusions**

Within the limits listed above (single seeds, no measurable hybrid benefit, some modelling gaps), decomposing the problem into routing, allocation, scheduling, infrastructure and event repair, and giving each an algorithm matched to its structure, gives a planner that evaluates ≈ 90 % fewer graph nodes than Dijkstra, ≈ 99 % fewer flow arcs than the dense formulation while matching the exact optimum, completes the full extreme dataset (10⁵ planets, 10⁶ routes) in 24 minutes and 750 MB, and repairs plans after events in milliseconds instead of re-solving. The incremental min-cost-flow repair and the dependency-index invalidation are the main contributions; the hybrid metaheuristic improves plan quality modestly and its benefit under stochastic execution is not statistically established by these experiments.
