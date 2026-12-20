# Autonomous Delivery Agent: Modelling and Route Planning with a Fuel-Aware, Tunnel-Aware Heuristic

AUTHORS: Raja Muhammad Abdussamie Tahir; CMS 502890 | Arsal Zaheer; CMS 534669 | M Usman; CMS 502542 | Naveera Farhan; CMS 502364

ABSTRACT: We model a parcel-delivery vehicle in a {{grid_n}}×{{grid_n}} grid city with four terrain costs, a fuel limit with charging stations and teleport tunnels as one deterministic search problem with state (position, delivered set, fuel). BFS, UCS, DLS, IDS, Greedy best-first and A* are implemented from scratch. We design a heuristic that combines exact terrain-and-tunnel distances, a minimum spanning tree over the remaining stops and a fuel-feasibility term that charges the detour to a charging station. We prove it admissible and consistent, and an exhaustive machine check over {{cons_edges}} state-graph edges confirms consistency. On our instance A* with this heuristic finds the optimal cost-{{opt_cost}} plan with {{exp_ours}} expansions, {{ratio_ucs}}× fewer than UCS and {{ratio_base}}× fewer than the best baseline. Over 20 seeded scenarios it expands {{sc_exp_ours}} nodes (mean ± 95% CI) against {{sc_exp_ucs}} for UCS. A proposed third twist, a carrying capacity of K = {{t3_K}}, raises the optimal cost by {{t3_increase}}%.

KEYWORDS: A* search, admissible heuristic, consistency, minimum spanning tree, fuel-constrained routing, iterative deepening

## Introduction

An autonomous vehicle leaves a depot and must deliver every parcel at the least total cost. The course generator `oel_instance.py`, seeded with our four CMS IDs, produced instance **{{instance_id}}**: a {{grid_n}}×{{grid_n}} grid with obstacle density {{density}} ({{n_blocked}} blocked cells) and terrain costs road {{cost_road}}, grass {{cost_grass}}, mud {{cost_mud}} and ford {{cost_ford}}. The depot is at {{start}}, and the {{n_stops}} stops are at {{stops}}. The generator assigned two twists, and we propose a third:

- **Fuel limit with charging stations.** The tank holds {{fuel_cap}} actions, and every move or teleport uses one unit. Entering a station or the depot refills it, and with zero fuel the agent is stranded. The {{n_stations}} stations are at {{stations}}.
- **Teleport tunnels.** There are {{n_tunnels}} pairs, {{tunnels}}, and a teleport costs {{tunnel_cost}}.
- **Carrying capacity (our proposal).** At most K = {{t3_K}} parcels are carried at a time, and the vehicle reloads at the depot.

Station and tunnel positions are drawn from an RNG seeded with the instance ID. The shortest tour that ignores fuel needs {{tour_moves}} actions against a {{fuel_cap}}-action tank, so refuelling is mandatory. A sufficient-condition check (every stop lies on a refuel-stop-refuel round trip within one tank, and every refuel point is reachable from the depot) reports **{{solvable}}**. The generator's rival ({{adversary}}) and slip probability ({{slip}}) are kept for the semester project.

FIG: results/figures/city_map.png | Instance {{instance_id}}: terrain, depot (star), stops (numbered), charging stations (triangles) and tunnel pairs (diamonds). | 3.3 | city

## Problem Modelling

### Vectorised cost map

The grid is a NumPy integer array with codes 0-3 for terrain and −1 for blocked cells. We append +∞ to the four terrain costs, so the array lut = [c_road, c_grass, c_mud, c_ford, ∞] and one fancy-indexing lookup, lut[grid], gives the cost of entering every cell, with code −1 mapping to ∞. Table I compares this with a Python double loop. The outputs are identical, and the vectorised version is {{speedup}}× faster on our grid and {{speedup_big}}× faster on a 10×10 tiling. Fig. {{FIG:costmap}} shows both functions.

TABLE: Cost-map construction time
{{TABLE:A1_cost_map_timing}}

FIG: report/screenshots/cropped/fig_cost_map.png | Vectorised and loop cost-map code in `src/instance.py`. | 3.3 | costmap

### PEAS description

TABLE: PEAS description of the delivery agent
{{TABLE:A2_peas}}

### Environment and agent type

The environment is fully observable, deterministic, sequential, static, discrete, single-agent and known (Table III). These properties make offline search before acting valid. The agent is **goal-based**: it must reach "all delivered" without running out of fuel. We make it **utility-based** by preferring the cheapest plan, with utility equal to minus the path cost and fuel as a hard constraint.

TABLE*: Task-environment classification
{{TABLE:A3_environment}}

A **simple reflex agent** fails on our city. Its rule is "step to the free neighbour that most reduces the Manhattan distance to the nearest pending stop". Because the rule depends only on the current percept, a repeated (position, pending set) pair repeats forever. Leaving the depot, the agent is **{{reflex_outcome}} after {{reflex_steps}} steps** between {{reflex_loop}} and delivers {{reflex_delivered}} of {{n_stops}} parcels (Fig. {{FIG:reflex}}; console output in Fig. {{FIG:reflexout}}). It also ignores its fuel gauge, so it could never plan the refuelling detours that a {{tour_moves}}-action tour needs.

FIG: results/figures/reflex_agent.png | The simple reflex agent gets stuck between two cells next to the depot. | 2.4 | reflex

FIG: report/screenshots/cropped/fig_reflex_out.png | Console output of `src/reflex_agent.py`: an endless loop after 9 steps. | 3.3 | reflexout

## Search Formulation

- **State:** (row, col, mask, fuel), where bit i of the mask marks stop i as delivered.
- **Initial state:** {{s0}}.
- **Goal test:** mask = {{goal_mask}}, so every parcel is delivered. The agent does not have to return to the depot.
- **Actions:** N/S/W/E into a free neighbour cost the terrain cost of the new cell. TELEPORT on a tunnel end costs {{tunnel_cost}}. Every action needs fuel ≥ 1 and uses one unit.
- **Transition effects:** entering an undelivered stop sets its bit, and entering a station or the depot sets fuel to {{fuel_cap}}.

The upper bound on the state space is {{space}} states. Each twist changes the model, not only the drawing:

- **Fuel** adds a state dimension, creates dead ends at zero fuel, and makes a detour to a station worth taking.
- **Tunnels** add long-range edges of cost {{tunnel_cost}}, which makes plain Manhattan distance inadmissible.
- **The third twist** adds load ∈ {0..K}, giving a bound of {{space3}} states.

Fig. {{FIG:succ}} shows the successor function: fuel drops by one per action and refills on a refuel cell, a stop sets its bit, and with the third twist a stop delivers only while a parcel is aboard.

FIG: report/screenshots/cropped/fig_successors.png | `successors()` in `src/problem.py`: both twists live in the transition model. | 3.3 | succ

All six algorithms are written from scratch with `deque` and `heapq` and share one interface (initial state, goal test, successors). BFS tests for the goal when a node is generated. UCS and A* test when a node is popped and keep a best-g table with lazy deletion, so A* stays correct even when a weighted heuristic is inconsistent. A* breaks ties towards the larger g. DLS uses an explicit stack with cycle checks on the current path, so its memory is O(b·d), and IDS repeats DLS with limits 0, 1, 2, …. Each run records nodes expanded, the most nodes stored at once, wall time, and peak memory measured with `tracemalloc`. Fig. {{FIG:astar}} shows the shared UCS/A* loop.

FIG: report/screenshots/cropped/fig_astar.png | Main loop of UCS and A* in `src/search.py`, written from scratch with `heapq`. | 3.3 | astar

## Heuristic Design

### Definition

Let U be the set of undelivered stops and R the refuel cells (the depot and the stations). Let d(x,y) be the exact cheapest cost from x to y on the relaxed map, which keeps the real terrain and tunnels but drops the fuel limit; it is precomputed by backward Dijkstra from every stop and refuel cell. Let m(x,y) be the fewest actions from x to y (by BFS), and MST(U) the minimum spanning tree of U with edge weight min(d(i,j), d(j,i)). Our heuristic is h = max(B, F), where

- **B** = min over j ∈ U of d(pos, j), plus MST(U). This is the route part.
- **F** = min over f ∈ R of [d(pos, f) + min over j ∈ U of d(f, j)], plus MST(U), when fuel < min over j ∈ U of m(pos, j), and 0 otherwise. This is the fuel part.

Both parts are stored per mask as grid arrays before the search ({{h_build_s}} s, {{h_build_mb}} MB for all heuristics), so evaluating h takes two table lookups. Textbook grid heuristics look at one target and ignore terrain, tunnels and fuel. Ours bounds the whole remaining tour and charges a refuelling detour when the tank cannot reach any stop. Fig. {{FIG:hours}} shows the code.

FIG: report/screenshots/cropped/fig_h_ours.png | `h_ours` in `src/heuristics.py`: route part B, fuel part F and (third twist) capacity part C. | 3.3 | hours

### Admissibility proof

**B:** any plan visits U in some order u1,…,uk. Dropping the fuel limit can only lower its cost, so the cost is at least d(pos,u1) + d(u1,u2) + … ≥ min over j of d(pos,j) plus the weight of a Hamiltonian path over U. That is at least min over j of d(pos,j) + MST(U), because a Hamiltonian path is a spanning tree.

**F:** if fuel < m(pos,j) for every j ∈ U, no stop can be reached on the remaining fuel, so the plan must first enter some refuel cell f. Getting there costs at least d(pos,f), and from f the plan still visits all of U, which by the argument for B costs at least min over j of d(f,j) + MST(U).

The maximum of two admissible heuristics is admissible.

### Consistency proof and exhaustive test

**B.** On a step with no delivery, the triangle inequality of exact distances gives B(n) ≤ c + B(n′). On a step that delivers stop k, B(n) ≤ d(n,k) + MST(U) ≤ c + MST(U), and MST(U) ≤ MST(U∖k) + min over j of d(k,j) = B(n′).

**F.** If F is active at n and n′ is not a refuel cell, the fuel drops by 1 and m(n,j) ≤ 1 + m(n′,j). So F stays active at n′, and d(n,f) ≤ c + d(n′,f). If n′ is a refuel cell f*, F(n) ≤ d(n,f*) + min over j of d(f*,j) + MST(U) ≤ c + B(n′).

h depends on fuel only through the test fuel < M(pos). We therefore check h(n) ≤ c + h(n′) on **every** cell × mask × action, at every fuel value where h(n) or h(n′) can change: {1, M(n)−1, M(n), M(n′), M(n′)+1, full tank}. Table IV shows that our heuristic, its ablations and the tunnel-safe baselines are consistent. The textbook c_min·Manhattan heuristic violates consistency by {{plain_worst}} on the teleport {{plain_edge}}, and so does our heuristic without tunnel awareness. Since h is consistent and h(goal) = 0, the test also certifies admissibility for every state of our instance.

TABLE*: Exhaustive consistency test on our instance
{{TABLE:B3_consistency}}

### Comparison with the baselines

We compare two tunnel-safe baselines: **h_manhattan**, the cheapest terrain cost × Manhattan distance to the nearest undelivered stop, and **h_farthest**, the same distance to the farthest stop. Both allow any chain of tunnels, using Floyd-Warshall over the tunnel ends. All A* variants return the optimal cost {{opt_cost}} (Table V). Ours starts at h = {{h0_ours}} against {{h0_manh}} and {{h0_far}}, expands {{exp_ours}} nodes against {{exp_manh}}, {{exp_far}} and {{exp_ucs}} for UCS, and needs {{mem_ours}} MB of search memory against {{mem_ucs}} MB for UCS. The effective branching factor b* falls accordingly.

TABLE*: Our heuristic vs baselines on instance {{instance_id}} (UCS = A* with h = 0)
{{TABLE:B3_heuristic_comparison}}

## Inadmissible Heuristics and Memory Limits

### A faster but inadmissible heuristic

Weighted A* (f = g + w·h with w > 1), A* with h_sum (the sum of the distances to every remaining stop) and Greedy best-first (f = h) all overestimate. With w = 1.5, A* expands {{b4_w15_ratio}}× fewer nodes but returns cost {{b4_w15_cost}} (**{{b4_w15_gap}}**). Greedy expands {{b4_greedy_ratio}}× fewer nodes ({{b4_greedy_exp}}) but returns **{{b4_greedy_cost}}**, a gap of {{b4_greedy_gap}}. h_sum is both slower and worse, at {{b4_hsum_cost}} ({{b4_hsum_gap}}, {{b4_hsum_gappct}}%). Over the 20 scenarios Greedy is worse in {{b4_sc_greedy_worse}} cases (mean gap {{b4_sc_greedy_gap}}), and weighted A* with w = 1.5 in {{b4_sc_w15_worse}} (mean gap {{b4_sc_w15_gap}}).

TABLE: Inadmissible searches on our instance
{{TABLE:B4_inadmissible_instance}}

### IDS vs A* under a memory limit

We limit the number of nodes held at once (Table VII). A* with our heuristic needs only {{b5_ours_min_limit}} nodes for the full task. A* with h_manhattan and UCS need {{b5_manh_min_limit}} and {{b5_ucs_min_limit}} nodes and fail under every smaller limit. IDS never holds more than {{b5_ids_stored}} nodes, but it regenerates the tree at each depth: after {{b5_ids_exp}} expansions ({{b5_ids_time}} s) it was still at depth {{b5_ids_depth}}, while the plan needs {{opt_actions}} actions. On short tasks with one parcel left k actions away (Fig. {{FIG:b5}}), IDS solves up to k = {{b5_k}} while holding {{b5_k_ids_stored}} nodes, fewer than A*'s {{b5_k_astar_stored}}. Under a {{b5_small}}-node limit it is the only algorithm that finishes that task. But its expansions grow exponentially ({{b5_k_ids_exp}} against {{b5_k_astar_exp}} for A*), and it failed for k = {{b5_ids_unsolved}}. IDS trades time for memory. A* with a strong heuristic is better on both counts until its tables exceed the limit.

TABLE: Full task under a memory limit (nodes held at once; selected limits)
{{TABLE:B5_memory_limit_full_task|1,3,7}}

FIG: results/figures/B5_ids_vs_astar.png | Short tasks: IDS memory stays tiny while its expansions explode. | 3.4 | b5

## Experiments

### Setup

`python run_all.py` reproduces every table and figure in this report, and the report itself. We ran each algorithm on our instance and on 20 random scenarios. The scenarios are seeded with SHA-256 of our sorted CMS IDs plus the scenario index, use the generator of `oel_instance.py` on 20-26 grids with 3-5 stops, and include both twists. Each scenario's fuel is 1.2× the smallest solvable tank. DLS uses a depth limit equal to the fewest actions of any plan (found by BFS), and DLS and IDS each get a budget of 100,000 expansions. Results are reported as mean ± 95% CI (Student t, 19 degrees of freedom).

TABLE*: Every algorithm on our instance
{{TABLE:C_instance_all_algorithms}}

TABLE*: 20 random scenarios, mean ± 95% confidence interval
{{TABLE:C_scenarios_main}}

### Results

All A* variants and UCS are optimal in every scenario. BFS minimises the number of actions rather than the cost, giving a gap of {{sc_gap_bfs}}%, and Greedy's gap is {{sc_gap_greedy}}%. DLS and IDS solve {{sc_solved_dls}} and {{sc_solved_ids}} scenarios within the budget, because the plans are 40-120 actions deep. A* with our heuristic expands {{sc_exp_ours}} nodes, against {{sc_exp_manh}} (h_manhattan), {{sc_exp_far}} (h_farthest) and {{sc_exp_ucs}} (UCS). A paired Wilcoxon signed-rank test against {{sc_base}} gives p = {{sc_p}}, with fewer nodes in {{sc_fewer}} scenarios. Fig. {{FIG:routes}} shows the routes: A* takes cheap road and grass, BFS takes the fewest-action route through mud and ford ({{inst_bfs_cost}}), and Greedy commits to a poor stop order ({{inst_greedy_cost}}).

FIG*: results/figures/C_routes_instance.png | Routes on our instance. Black circles mark refuelling; both twists shape the plan. | 5.6 | routes

### Ablation study

We removed one part of our heuristic at a time (Table X). Without the MST part, expansions rise to {{abl_nomst}}, and on our instance from {{exp_ours}} to {{inst_abl_nomst}}. Without the fuel part they rise to {{abl_nofuel}}, and on our instance to {{inst_abl_nofuel}}. The fuel part matters most when the tank is tight. Without tunnel awareness, h overestimates through teleports: the search is not always faster, and it returns a worse plan in {{abl_notun_worse}} scenarios (gap {{abl_notun_gap}}%). Every part therefore either prunes the search or keeps the heuristic admissible.

TABLE*: Ablation: our heuristic with one part removed (20 scenarios; last two columns: our instance)
{{TABLE:C_ablation}}

### Third twist: carrying capacity

With K = {{t3_K}}, the state gains a load component ({{t3_space}} states). Our heuristic remains admissible as a relaxation, and we add a capacity part C: when load = 0, C = d(pos, depot) + min over j of d(depot, j) + MST(U). The consistency test with the twist on checked {{t3_cons_edges}} edges and found no violation. The optimal cost rises from {{t3_cost_off}} to {{t3_cost_on}} (+{{t3_increase}}%), with {{t3_returns}} depot return(s). The capacity part cuts expansions by {{t3_saving}}% ({{t3_exp_cap}} against {{t3_exp_nocap}}), and UCS ({{t3_exp_ucs}} expansions) confirms the optimum.

TABLE: Third twist off vs on
{{TABLE:T3_results}}

### Live parameter change (viva)

`viva_check.py` applies one change from the command line, with no code edit. In Fig. {{FIG:viva}} the tank is cut from 50 to 40 actions: two stops lose their single-tank round trip, the heuristic is re-checked on 1,272,319 edges and stays consistent, and A* finds the new optimum (cost 728, 148 actions) in 4.5 s in total.

FIG: report/screenshots/cropped/fig_viva_out.png | Console output of `viva_check.py --fuel 40`. | 3.3 | viva

## Conclusion

Formulating the delivery task as a single state-space search with fuel in the state, and pairing A* with a heuristic built from exact relaxed distances, an MST bound and a fuel-feasibility bound, gives optimal plans with one to two orders of magnitude fewer expansions than UCS or the textbook-style baselines. The exhaustive consistency test turns the proof into a machine check, and it caught the inadmissibility of the textbook Manhattan heuristic once tunnels exist. Inadmissible heuristics buy speed at a measurable cost gap, and IDS buys memory at an exponential cost in time. The `viva_check.py` script re-solves the instance after a live parameter change in under 30 seconds.

## References

[1] S. Russell and P. Norvig, *Artificial Intelligence: A Modern Approach*, 4th ed. Pearson, 2021.
[2] P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. Syst. Sci. Cybern.*, vol. 4, no. 2, pp. 100-107, 1968.
[3] R. E. Korf, "Depth-first iterative-deepening: An optimal admissible tree search," *Artificial Intelligence*, vol. 27, no. 1, pp. 97-109, 1985.
[4] I. Pohl, "Heuristic search viewed as path finding in a graph," *Artificial Intelligence*, vol. 1, no. 3, pp. 193-204, 1970.
[5] R. C. Prim, "Shortest connection networks and some generalizations," *Bell Syst. Tech. J.*, vol. 36, no. 6, pp. 1389-1401, 1957.
