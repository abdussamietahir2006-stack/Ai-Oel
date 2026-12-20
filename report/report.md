# Autonomous Delivery Agent: Modelling and Route Planning with a Fuel-Aware, Tunnel-Aware Heuristic

AUTHORS: Raja Muhammad Abdussamie Tahir; CMS 502890 | Arsal Zaheer; CMS 534669 | M Usman; CMS 502542 | Naveera Farhan; CMS 502364

ABSTRACT: We model a parcel-delivery vehicle in a 39×39 grid city with four terrain costs, a fuel limit with charging stations and teleport tunnels as one deterministic search problem with state (position, delivered set, fuel). BFS, UCS, DLS, IDS, Greedy best-first and A* are implemented from scratch. We design a heuristic that combines exact terrain-and-tunnel distances, a minimum spanning tree over the remaining stops and a fuel-feasibility term that charges the detour to a charging station. We prove it admissible and consistent, and an exhaustive machine check over 1,277,299 state-graph edges confirms consistency. On our instance A* with this heuristic finds the optimal cost-570 plan with 14,631 expansions, 46× fewer than UCS and 21× fewer than the best baseline. Over 20 seeded scenarios it expands 5,721 ± 6,453 nodes (mean ± 95% CI) against 81,353 ± 42,046 for UCS. A proposed third twist, a carrying capacity of K = 3, raises the optimal cost by 40.7%.

KEYWORDS: A* search, admissible heuristic, consistency, minimum spanning tree, fuel-constrained routing, iterative deepening

## Introduction

An autonomous vehicle leaves a depot and must deliver every parcel at the least total cost. The course generator `oel_instance.py`, seeded with our four CMS IDs, produced instance **c7ecfe06**: a 39×39 grid with obstacle density 0.229 (365 blocked cells) and terrain costs road 4, grass 5, mud 8 and ford 9. The depot is at (38, 23), and the 6 stops are at (8, 14), (19, 32), (13, 13), (6, 17), (22, 29), (3, 6). The generator assigned two twists, and we propose a third:

- **Fuel limit with charging stations.** The tank holds 50 actions, and every move or teleport uses one unit. Entering a station or the depot refills it, and with zero fuel the agent is stranded. The 4 stations are at (17, 20), (36, 1), (28, 16), (35, 11).
- **Teleport tunnels.** There are 3 pairs, (14, 5)-(36, 38), (25, 9)-(34, 28), (15, 2)-(38, 13), and a teleport costs 6.
- **Carrying capacity (our proposal).** At most K = 3 parcels are carried at a time, and the vehicle reloads at the depot.

Station and tunnel positions are drawn from an RNG seeded with the instance ID. The shortest tour that ignores fuel needs 100 actions against a 50-action tank, so refuelling is mandatory. A sufficient-condition check (every stop lies on a refuel-stop-refuel round trip within one tank, and every refuel point is reachable from the depot) reports **SOLVABLE**. The generator's rival (chaser) and slip probability (0.14) are kept for the semester project.

FIG: results/figures/city_map.png | Instance c7ecfe06: terrain, depot (star), stops (numbered), charging stations (triangles) and tunnel pairs (diamonds). | 3.3 | city

## Problem Modelling

### Vectorised cost map

The grid is a NumPy integer array with codes 0-3 for terrain and −1 for blocked cells. We append +∞ to the four terrain costs, so the array lut = [c_road, c_grass, c_mud, c_ford, ∞] and one fancy-indexing lookup, lut[grid], gives the cost of entering every cell, with code −1 mapping to ∞. Table I compares this with a Python double loop. The outputs are identical, and the vectorised version is 119× faster on our grid and 146× faster on a 10×10 tiling. Fig. 2 shows both functions.

TABLE: Cost-map construction time
| Grid | Size | Vectorised (ms) | Python loop (ms) | Speed-up |
|---|---|---|---|---|
| our grid | 39x39 | 0.0084 | 1.008 | 119x |
| tiled 10x10 | 390x390 | 0.6945 | 101.149 | 146x |

FIG: report/screenshots/cropped/fig_cost_map.png | Vectorised and loop cost-map code in `src/instance.py`. | 3.3 | costmap

### PEAS description

TABLE: PEAS description of the delivery agent
| PEAS | Description |
|---|---|
| Performance | Deliver all 6 parcels at minimum total path cost (terrain + teleport costs); never run out of fuel; plan quickly with few nodes and little memory |
| Environment | Instance c7ecfe06: 39x39 grid of road/grass/mud/ford/blocked cells (costs {'road': 4, 'grass': 5, 'mud': 8, 'ford': 9}), depot (38, 23), 6 stops, 4 charging stations (twist 1), 3 tunnel pairs (twist 2, cost 6) |
| Actuators | Move N/S/W/E; TELEPORT on a tunnel end; drop parcel on entering a stop; refuel on entering a station or the depot |
| Sensors | GPS position; fuel gauge (0-50); city map with terrain, stations and tunnels; list of delivered parcels |

### Environment and agent type

The environment is fully observable, deterministic, sequential, static, discrete, single-agent and known (Table III). These properties make offline search before acting valid. The agent is **goal-based**: it must reach "all delivered" without running out of fuel. We make it **utility-based** by preferring the cheapest plan, with utility equal to minus the path cost and fuel as a hard constraint.

TABLE*: Task-environment classification
| Property | Our task | Justification |
|---|---|---|
| Observable | Fully | The map, the agent's position, its fuel and the delivered set are all known (no fog twist), so the state is visible. |
| Deterministic | Deterministic | Each action has one outcome: no slip and no wind in the OEL task (slip is only used in the semester project). |
| Episodic | Sequential | Fuel spent now limits later moves, and the delivery order decides the cost of everything after it. |
| Static | Static | Nothing changes while the agent plans: no traffic, no rival in the OEL task. |
| Discrete | Discrete | Finite cells, integer fuel levels, five actions, integer costs. |
| Agents | Single | Only our vehicle acts. The rival 'chaser' is for the semester project only. |
| Known | Known | The cost and twist rules are given, so the agent can predict every outcome. |

A **simple reflex agent** fails on our city. Its rule is "step to the free neighbour that most reduces the Manhattan distance to the nearest pending stop". Because the rule depends only on the current percept, a repeated (position, pending set) pair repeats forever. Leaving the depot, the agent is **stuck in an endless loop after 9 steps** between (37, 29), (38, 29) and delivers 0 of 6 parcels (Fig. 3; console output in Fig. 4). It also ignores its fuel gauge, so it could never plan the refuelling detours that a 100-action tour needs.

FIG: results/figures/reflex_agent.png | The simple reflex agent gets stuck between two cells next to the depot. | 2.4 | reflex

FIG: report/screenshots/cropped/fig_reflex_out.png | Console output of `src/reflex_agent.py`: an endless loop after 9 steps. | 3.3 | reflexout

## Search Formulation

- **State:** (row, col, mask, fuel), where bit i of the mask marks stop i as delivered.
- **Initial state:** (38, 23, 0, 50).
- **Goal test:** mask = 63, so every parcel is delivered. The agent does not have to return to the depot.
- **Actions:** N/S/W/E into a free neighbour cost the terrain cost of the new cell. TELEPORT on a tunnel end costs 6. Every action needs fuel ≥ 1 and uses one unit.
- **Transition effects:** entering an undelivered stop sets its bit, and entering a station or the depot sets fuel to 50.

The upper bound on the state space is 3,773,184 states. Each twist changes the model, not only the drawing:

- **Fuel** adds a state dimension, creates dead ends at zero fuel, and makes a detour to a station worth taking.
- **Tunnels** add long-range edges of cost 6, which makes plain Manhattan distance inadmissible.
- **The third twist** adds load ∈ {0..K}, giving a bound of 15,092,736 states.

Fig. 5 shows the successor function: fuel drops by one per action and refills on a refuel cell, a stop sets its bit, and with the third twist a stop delivers only while a parcel is aboard.

FIG: report/screenshots/cropped/fig_successors.png | `successors()` in `src/problem.py`: both twists live in the transition model. | 3.3 | succ

All six algorithms are written from scratch with `deque` and `heapq` and share one interface (initial state, goal test, successors). BFS tests for the goal when a node is generated. UCS and A* test when a node is popped and keep a best-g table with lazy deletion, so A* stays correct even when a weighted heuristic is inconsistent. A* breaks ties towards the larger g. DLS uses an explicit stack with cycle checks on the current path, so its memory is O(b·d), and IDS repeats DLS with limits 0, 1, 2, …. Each run records nodes expanded, the most nodes stored at once, wall time, and peak memory measured with `tracemalloc`. Fig. 6 shows the shared UCS/A* loop.

FIG: report/screenshots/cropped/fig_astar.png | Main loop of UCS and A* in `src/search.py`, written from scratch with `heapq`. | 3.3 | astar

## Heuristic Design

### Definition

Let U be the set of undelivered stops and R the refuel cells (the depot and the stations). Let d(x,y) be the exact cheapest cost from x to y on the relaxed map, which keeps the real terrain and tunnels but drops the fuel limit; it is precomputed by backward Dijkstra from every stop and refuel cell. Let m(x,y) be the fewest actions from x to y (by BFS), and MST(U) the minimum spanning tree of U with edge weight min(d(i,j), d(j,i)). Our heuristic is h = max(B, F), where

- **B** = min over j ∈ U of d(pos, j), plus MST(U). This is the route part.
- **F** = min over f ∈ R of [d(pos, f) + min over j ∈ U of d(f, j)], plus MST(U), when fuel < min over j ∈ U of m(pos, j), and 0 otherwise. This is the fuel part.

Both parts are stored per mask as grid arrays before the search (5.86 s, 22.2 MB for all heuristics), so evaluating h takes two table lookups. Textbook grid heuristics look at one target and ignore terrain, tunnels and fuel. Ours bounds the whole remaining tour and charges a refuelling detour when the tank cannot reach any stop. Fig. 7 shows the code.

FIG: report/screenshots/cropped/fig_h_ours.png | `h_ours` in `src/heuristics.py`: route part B, fuel part F and (third twist) capacity part C. | 3.3 | hours

### Admissibility proof

**B:** any plan visits U in some order u1,…,uk. Dropping the fuel limit can only lower its cost, so the cost is at least d(pos,u1) + d(u1,u2) + … ≥ min over j of d(pos,j) plus the weight of a Hamiltonian path over U. That is at least min over j of d(pos,j) + MST(U), because a Hamiltonian path is a spanning tree.

**F:** if fuel < m(pos,j) for every j ∈ U, no stop can be reached on the remaining fuel, so the plan must first enter some refuel cell f. Getting there costs at least d(pos,f), and from f the plan still visits all of U, which by the argument for B costs at least min over j of d(f,j) + MST(U).

The maximum of two admissible heuristics is admissible.

### Consistency proof and exhaustive test

**B.** On a step with no delivery, the triangle inequality of exact distances gives B(n) ≤ c + B(n′). On a step that delivers stop k, B(n) ≤ d(n,k) + MST(U) ≤ c + MST(U), and MST(U) ≤ MST(U∖k) + min over j of d(k,j) = B(n′).

**F.** If F is active at n and n′ is not a refuel cell, the fuel drops by 1 and m(n,j) ≤ 1 + m(n′,j). So F stays active at n′, and d(n,f) ≤ c + d(n′,f). If n′ is a refuel cell f*, F(n) ≤ d(n,f*) + min over j of d(f*,j) + MST(U) ≤ c + B(n′).

h depends on fuel only through the test fuel < M(pos). We therefore check h(n) ≤ c + h(n′) on **every** cell × mask × action, at every fuel value where h(n) or h(n′) can change: {1, M(n)−1, M(n), M(n′), M(n′)+1, full tank}. Table IV shows that our heuristic, its ablations and the tunnel-safe baselines are consistent. The textbook c_min·Manhattan heuristic violates consistency by +206.0 on the teleport (36, 38, 31) --TELEPORT--> (14, 5, 31), and so does our heuristic without tunnel awareness. Since h is consistent and h(goal) = 0, the test also certifies admissibility for every state of our instance.

TABLE*: Exhaustive consistency test on our instance
| Heuristic | Edges checked | Worst h(n)-c-h(n') | Verdict | Worst edge (pos, mask) | Test time (s) |
|---|---|---|---|---|---|
| h_ours (fuel + tunnels + MST) | 1,277,299 | +0.0 | CONSISTENT |  | 2.6 |
| h_ours without fuel part | 221,320 | +0.0 | CONSISTENT |  | 0.4 |
| h_ours without MST part | 1,277,299 | +0.0 | CONSISTENT |  | 2.5 |
| h_ours without tunnel awareness | 1,277,299 | +243.0 | NOT consistent | (36, 38, 31) --TELEPORT--> (14, 5, 31) | 2.6 |
| baseline h_manhattan (tunnel-safe) | 221,824 | +0.0 | CONSISTENT |  | 0.4 |
| baseline h_farthest (tunnel-safe) | 221,824 | +0.0 | CONSISTENT |  | 0.5 |
| textbook c_min x Manhattan (no tunnels) | 221,824 | +206.0 | NOT consistent | (36, 38, 31) --TELEPORT--> (14, 5, 31) | 0.9 |

### Comparison with the baselines

We compare two tunnel-safe baselines: **h_manhattan**, the cheapest terrain cost × Manhattan distance to the nearest undelivered stop, and **h_farthest**, the same distance to the farthest stop. Both allow any chain of tunnels, using Floyd-Warshall over the tunnel ends. All A* variants return the optimal cost 570 (Table V). Ours starts at h = 476 against 88 and 142, expands 14,631 nodes against 472,626, 307,008 and 673,822 for UCS, and needs 5.4 MB of search memory against 159.3 MB for UCS. The effective branching factor b* falls accordingly.

TABLE*: Our heuristic vs baselines on instance c7ecfe06 (UCS = A* with h = 0)
| Search | h(start) | Cost | Actions | Expanded | Max stored | Time (s) | Peak MB | b* | max h-h* | Admissible |
|---|---|---|---|---|---|---|---|---|---|---|
| UCS | 0 | 570 | 118 | 673,822 | 714,503 | 65.86 | 159.3 | 1.0977 | +0 | yes |
| A* h_ours | 476 | 570 | 118 | 14,631 | 25,240 | 0.88 | 5.4 | 1.0584 | +0 | yes |
| A* h_manhattan | 88 | 570 | 118 | 472,626 | 522,910 | 50.72 | 133.1 | 1.0941 | +0 | yes |
| A* h_farthest | 142 | 570 | 118 | 307,008 | 351,154 | 21.69 | 82.2 | 1.0897 | +0 | yes |

## Inadmissible Heuristics and Memory Limits

### A faster but inadmissible heuristic

Weighted A* (f = g + w·h with w > 1), A* with h_sum (the sum of the distances to every remaining stop) and Greedy best-first (f = h) all overestimate. With w = 1.5, A* expands 1.9× fewer nodes but returns cost 574 (**+4**). Greedy expands 4.8× fewer nodes (3,033) but returns **590**, a gap of +20. h_sum is both slower and worse, at 636 (+66, 11.6%). Over the 20 scenarios Greedy is worse in 20/20 cases (mean gap 22.78%), and weighted A* with w = 1.5 in 8/20 (mean gap 0.97%).

TABLE: Inadmissible searches on our instance
| Search | Cost | Gap | Gap % | Expanded | Fewer nodes | Max stored | Time (s) |
|---|---|---|---|---|---|---|---|
| A* h_ours (w=1, admissible) | 570 | +0 | +0.0% | 14,631 | 1.0x | 25,240 | 0.74 |
| Weighted A* w=1.5 | 574 | +4 | +0.7% | 7,712 | 1.9x | 9,807 | 0.25 |
| Weighted A* w=2 | 574 | +4 | +0.7% | 10,488 | 1.4x | 11,324 | 0.33 |
| Weighted A* w=3 | 574 | +4 | +0.7% | 14,546 | 1.0x | 13,647 | 0.43 |
| Weighted A* w=5 | 574 | +4 | +0.7% | 18,800 | 0.8x | 15,932 | 0.55 |
| A* h_sum (inadmissible) | 636 | +66 | +11.6% | 34,973 | 0.4x | 35,597 | 1.21 |
| Greedy h_ours | 590 | +20 | +3.5% | 3,033 | 4.8x | 5,413 | 0.07 |

### IDS vs A* under a memory limit

We limit the number of nodes held at once (Table VII). A* with our heuristic needs only 50,000 nodes for the full task. A* with h_manhattan and UCS need 1,000,000 and 1,000,000 nodes and fail under every smaller limit. IDS never holds more than 64 nodes, but it regenerates the tree at each depth: after 2,000,001 expansions (35 s) it was still at depth 13, while the plan needs 118 actions. On short tasks with one parcel left k actions away (Fig. 8), IDS solves up to k = 12 while holding 55 nodes, fewer than A*'s 68. Under a 60-node limit it is the only algorithm that finishes that task. But its expansions grow exponentially (269,162 against 12 for A*), and it failed for k = 14, 16. IDS trades time for memory. A* with a strong heuristic is better on both counts until its tables exceed the limit.

TABLE: Full task under a memory limit (nodes held at once; selected limits)
| Memory limit (nodes) | A* h_ours | A* h_manhattan | UCS |
|---|---|---|---|
| 10,000 | OUT OF MEMORY | OUT OF MEMORY | OUT OF MEMORY |
| 50,000 | cost 570 (stored 25,240) | OUT OF MEMORY | OUT OF MEMORY |
| 1,000,000 | cost 570 (stored 25,240) | cost 570 (stored 522,910) | cost 570 (stored 714,503) |

FIG: results/figures/B5_ids_vs_astar.png | Short tasks: IDS memory stays tiny while its expansions explode. | 3.4 | b5

## Experiments

### Setup

`python run_all.py` reproduces every table and figure in this report, and the report itself. We ran each algorithm on our instance and on 20 random scenarios. The scenarios are seeded with SHA-256 of our sorted CMS IDs plus the scenario index, use the generator of `oel_instance.py` on 20-26 grids with 3-5 stops, and include both twists. Each scenario's fuel is 1.2× the smallest solvable tank. DLS uses a depth limit equal to the fewest actions of any plan (found by BFS), and DLS and IDS each get a budget of 100,000 expansions. Results are reported as mean ± 95% CI (Student t, 19 degrees of freedom).

TABLE*: Every algorithm on our instance
| Algorithm | Solved | Cost | Gap % | Expanded | Runtime (ms) | Peak KB | Note |
|---|---|---|---|---|---|---|---|
| BFS | yes | 604 | +6.0 | 716,845 | 22,918 | 165,101 |  |
| UCS | yes | 570 | +0.0 | 673,822 | 65,856 | 163,145 |  |
| DLS(L=118) | no | - | - | 100,001 | 823 | 21 | stopped: node limit |
| IDS | no | - | - | 100,001 | 1,085 | 3 | stopped: node limit while searching depth 11 |
| Greedy h_ours | yes | 590 | +3.5 | 3,033 | 74 | 608 |  |
| A* h_manhattan | yes | 570 | +0.0 | 472,626 | 50,718 | 136,328 |  |
| A* h_farthest | yes | 570 | +0.0 | 307,008 | 21,686 | 84,224 |  |
| A* h_ours | yes | 570 | +0.0 | 14,631 | 882 | 5,505 |  |

TABLE*: 20 random scenarios, mean ± 95% confidence interval
| Algorithm | Solved | Path cost | Gap to optimum % | Nodes expanded | Runtime (ms) | Peak memory (KB) |
|---|---|---|---|---|---|---|
| BFS | 20/20 | 195.3 ± 39.1 | 14.39 ± 3.68 | 69,694 ± 36,179 | 2,181.1 ± 1,194.8 | 14,315.2 ± 7,415.8 |
| UCS | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 81,353 ± 42,046 | 7,389.2 ± 5,126.6 | 22,797.7 ± 12,695.0 |
| DLS | 0/20 | n/a | n/a | 100,001 ± 0 | 2,259.9 ± 594.6 | 15.0 ± 2.6 |
| IDS | 0/20 | n/a | n/a | 100,001 ± 0 | 2,007.6 ± 349.8 | 3.5 ± 0.0 |
| Greedy h_ours | 20/20 | 214.0 ± 48.6 | 22.78 ± 8.00 | 1,097 ± 654 | 47.9 ± 44.6 | 191.3 ± 146.8 |
| A* h_manhattan | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 66,706 ± 37,277 | 7,294.2 ± 5,118.3 | 18,152.1 ± 9,514.7 |
| A* h_farthest | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 56,165 ± 33,893 | 6,254.7 ± 4,444.2 | 16,119.8 ± 8,954.7 |
| A* h_ours | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 5,721 ± 6,453 | 448.6 ± 404.0 | 2,070.2 ± 2,229.8 |

### Results

All A* variants and UCS are optimal in every scenario. BFS minimises the number of actions rather than the cost, giving a gap of 14.39 ± 3.68%, and Greedy's gap is 22.78 ± 8.00%. DLS and IDS solve 0/20 and 0/20 scenarios within the budget, because the plans are 40-120 actions deep. A* with our heuristic expands 5,721 ± 6,453 nodes, against 66,706 ± 37,277 (h_manhattan), 56,165 ± 33,893 (h_farthest) and 81,353 ± 42,046 (UCS). A paired Wilcoxon signed-rank test against A* h_farthest gives p = 9.5e-07, with fewer nodes in 20/20 scenarios. Fig. 9 shows the routes: A* takes cheap road and grass, BFS takes the fewest-action route through mud and ford (604), and Greedy commits to a poor stop order (590).

FIG*: results/figures/C_routes_instance.png | Routes on our instance. Black circles mark refuelling; both twists shape the plan. | 5.6 | routes

### Ablation study

We removed one part of our heuristic at a time (Table X). Without the MST part, expansions rise to 48,281.4 ± 28,353.3, and on our instance from 14,631 to 321,590. Without the fuel part they rise to 8,536.3 ± 10,069.1, and on our instance to 18,717. The fuel part matters most when the tank is tight. Without tunnel awareness, h overestimates through teleports: the search is not always faster, and it returns a worse plan in 3/20 scenarios (gap 1.10 ± 1.64%). Every part therefore either prunes the search or keeps the heuristic admissible.

TABLE*: Ablation: our heuristic with one part removed (20 scenarios; last two columns: our instance)
| Algorithm | Solved | Path cost | Gap to optimum % | Nodes expanded | Runtime (ms) | Peak memory (KB) | Worse plans | Instance cost | Instance expanded |
|---|---|---|---|---|---|---|---|---|---|
| A* h_ours | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 5,721 ± 6,453 | 448.6 ± 404.0 | 2,070.2 ± 2,229.8 | 0/20 | 570 | 14,631 |
| - MST part | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 48,281 ± 28,353 | 5,998.3 ± 3,760.5 | 15,035.2 ± 8,537.6 | 0/20 | 570 | 321,590 |
| - fuel part | 20/20 | 172.1 ± 36.1 | 0.00 ± 0.00 | 8,536 ± 10,069 | 1,194.6 ± 1,572.1 | 2,803.9 ± 3,243.2 | 0/20 | 570 | 18,717 |
| - tunnel awareness | 20/20 | 174.4 ± 36.8 | 1.10 ± 1.64 | 4,950 ± 6,354 | 736.5 ± 1,048.6 | 1,735.3 ± 2,150.5 | 3/20 | 570 | 13,078 |

### Third twist: carrying capacity

With K = 3, the state gains a load component (15,092,736 states). Our heuristic remains admissible as a relaxation, and we add a capacity part C: when load = 0, C = d(pos, depot) + min over j of d(depot, j) + MST(U). The consistency test with the twist on checked 5,105,538 edges and found no violation. The optimal cost rises from 570 to 802 (+40.7%), with 1 depot return(s). The capacity part cuts expansions by 23% (224,934 against 291,438), and UCS (2,933,020 expansions) confirms the optimum.

TABLE: Third twist off vs on
| Twist | Search | Cost | Actions | Expanded | Max stored | Time (s) | Depot returns |
|---|---|---|---|---|---|---|---|
| OFF | UCS | 570 | 118 | 673,822 | 714,503 | 20.65 | 0 |
| OFF | A* h_ours | 570 | 118 | 14,631 | 25,240 | 0.56 | 0 |
| ON | UCS | 802 | 160 | 2,933,020 | 3,059,098 | 94.77 | 1 |
| ON | A* h_ours (no cap part) | 802 | 160 | 291,438 | 375,359 | 12.78 | 1 |
| ON | A* h_ours + cap part | 802 | 160 | 224,934 | 287,247 | 10.05 | 1 |

### Live parameter change (viva)

`viva_check.py` applies one change from the command line, with no code edit. In Fig. 10 the tank is cut from 50 to 40 actions: two stops lose their single-tank round trip, the heuristic is re-checked on 1,272,319 edges and stays consistent, and A* finds the new optimum (cost 728, 148 actions) in 4.5 s in total.

FIG: report/screenshots/cropped/fig_viva_out.png | Console output of `viva_check.py --fuel 40`. | 3.3 | viva

## Conclusion

Formulating the delivery task as a single state-space search with fuel in the state, and pairing A* with a heuristic built from exact relaxed distances, an MST bound and a fuel-feasibility bound, gives optimal plans with one to two orders of magnitude fewer expansions than UCS or the textbook-style baselines. The exhaustive consistency test turns the proof into a machine check, and it caught the inadmissibility of the textbook Manhattan heuristic once tunnels exist. Inadmissible heuristics buy speed at a measurable cost gap, and IDS buys memory at an exponential cost in time. The `viva_check.py` script re-solves the instance after a live parameter change in under 30 seconds.

## References

[1] S. Russell and P. Norvig, *Artificial Intelligence: A Modern Approach*, 4th ed. Pearson, 2021.
[2] P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. Syst. Sci. Cybern.*, vol. 4, no. 2, pp. 100-107, 1968.
[3] R. E. Korf, "Depth-first iterative-deepening: An optimal admissible tree search," *Artificial Intelligence*, vol. 27, no. 1, pp. 97-109, 1985.
[4] I. Pohl, "Heuristic search viewed as path finding in a graph," *Artificial Intelligence*, vol. 1, no. 3, pp. 193-204, 1970.
[5] R. C. Prim, "Shortest connection networks and some generalizations," *Bell Syst. Tech. J.*, vol. 36, no. 6, pp. 1389-1401, 1957.
