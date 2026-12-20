# Viva notes: Autonomous Delivery Agent (instance c7ecfe06)

Raja Muhammad Abdussamie Tahir (502890) | Arsal Zaheer (534669) | M Usman (502542) | Naveera Farhan (502364)

## Live change: what to type

| Instructor asks | Command (about 20 s) |
|---|---|
| Move a stop | `py -3.14 src/viva_check.py --stop 2 19 20`. If the cell is blocked, the script prints the nearest free cells. |
| Change a terrain cost | `py -3.14 src/viva_check.py --terrain mud 3` |
| Change the fuel tank | `py -3.14 src/viva_check.py --fuel 40`. The sufficient check can no longer guarantee a solution, but A* still finds one: cost 728. |
| Change the teleport cost | `py -3.14 src/viva_check.py --tunnel-cost 2` |
| Change the number of stations | `py -3.14 src/viva_check.py --stations 2` |
| Third twist with another K | `py -3.14 src/viva_check.py --carry 2` |

## Likely questions

**Why is fuel in the state?**
Two visits to the same cell with different fuel have different futures: one can reach a stop, the other must refuel first. Without fuel in the state, a search would merge them and could return an infeasible plan. The bound is 1156 × 64 × 51 = 3,773,184 states.

**Why is your heuristic admissible?**
Drop the fuel limit. That relaxation can only make plans cheaper. Any plan visits the remaining stops in some order, so its cost is at least the distance to the first stop plus a Hamiltonian path over the stops. A Hamiltonian path is a spanning tree, so it costs at least the MST. That gives B.

For F: if the fuel left is less than the fewest actions to any stop, the plan must enter a refuel cell first. So it pays d(pos, f), and from f it still needs at least min_j d(f, j) + MST.

The max of two admissible heuristics is admissible.

**Is it consistent? How do you know?**
Yes. The triangle inequality handles ordinary steps. For a delivery step, MST(U) ≤ MST(U∖k) + min_j d(k, j). For F, the fuel threshold drops by at most 1 per action.

`consistency_test` checks h(n) ≤ c + h(n′) on every cell × mask × action, at every fuel value where h can change: 1,277,299 edges with no violation. Since h is consistent and h(goal) = 0, h is admissible everywhere on our instance.

**What did the test catch?**
The textbook heuristic c_min × Manhattan, without tunnels, violates consistency by +206 on the teleport (36,38) → (14,5). A teleport of cost 6 jumps across the map, so straight-line distance overestimates. Our baselines therefore allow chains of tunnels (Floyd-Warshall over the tunnel ends).

**Why does BFS cost more (604 vs 570)?**
BFS minimises the number of actions, not the cost. It returns the first fewest-actions plan, which passes through mud and ford.

**Why do DLS and IDS fail on the full task?**
The plan is 118 actions deep. DLS and IDS check for cycles only on the current path, so the tree grows roughly as 3^depth. IDS reached depth 13 after 2 million expansions while holding only 64 nodes. On a short task (k = 12 actions) IDS succeeds with 55 nodes. That is fewer than A* (68) or UCS (556), so under a 60-node limit only IDS finishes. It needs 269,162 expansions against 12 for A*.

**Weighted A* and Greedy?**
w·h overestimates, so A* can stop before proving its plan optimal. With w = 1.5 the cost is 574 (+4) with 1.9× fewer nodes. Greedy gives 590 (+20) with 4.8× fewer nodes. Over the 20 scenarios, Greedy is worse in every scenario.

**Why does the optimal route use no tunnels?**
A teleport costs 6 plus the walk to the tunnel entrance, and the tunnel ends lie away from the depot-to-stops corridor. UCS proves it: the 570 plan has 0 teleports. Tunnels still matter for the heuristic, because ignoring them makes h overestimate.

**How is memory measured?**
We count the nodes held at once (frontier plus reached table; for DLS, the successor lists on the path), and we measure peak Python memory with `tracemalloc` around the search only. The heuristic tables are built before the search and reported separately.

**How is the 95% CI computed?**
Mean ± t(0.975, 19) · s / √20 over the 20 scenarios. A paired Wilcoxon signed-rank test compares the node counts of our heuristic with the best baseline.

**The third twist?**
Carrying capacity K = 3. The state gains `load`. h_ours stays admissible as a relaxation. The capacity part adds d(pos, depot) + min_j d(depot, j) + MST when the vehicle is empty. The optimal cost goes from 570 to 802 with one depot return, and the capacity part cuts expansions from 291,438 to 224,934.

## Who presents what

| Member | Files |
|---|---|
| Raja Muhammad Abdussamie Tahir (502890) | `heuristics.py` (proofs, consistency test), `heuristic_compare.py`, `twist3.py` |
| Arsal Zaheer (534669) | `search.py`, `inadmissible.py` (B4), `memory_limit.py` (B5) |
| M Usman (502542) | `problem.py`, `twists.py`, `reflex_agent.py`, `peas.py`, `viva_check.py` |
| Naveera Farhan (502364) | `instance.py`, `viz.py`, `scenarios.py`, `experiments.py`, `run_all.py`, `report_builder.py` |
