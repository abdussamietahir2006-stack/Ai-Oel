# Work plan: CS-370 OEL, Autonomous Delivery Agent

Raja Muhammad Abdussamie Tahir (502890) | Arsal Zaheer (534669) | M Usman (502542) | Naveera Farhan (502364)

This plan maps every requirement of the OEL brief to the file that delivers it, describes the order of the work, and lists how each requirement is checked.

## 1. Instance

| Item | Value |
|---|---|
| Command | `py -3.14 oel_instance.py 502890 534669 502542 502364` (also run inside `src/instance.py`) |
| Instance ID | c7ecfe06 |
| City | 39×39 grid, density 0.229, costs road 4 / grass 5 / mud 8 / ford 9 |
| Depot and stops | Depot (38,23); 6 stops |
| Assigned twists | fuel limit with charging stations; teleport tunnels |
| Third twist (ours) | carrying capacity K = 3 with depot reloading (`docs/twist3_proposal.md`) |
| Semester project | rival "chaser", slip 0.14, adversary depth 6 (stored in `data/`) |

## 2. Requirement → deliverable map

| Brief | Requirement | File | Output |
|---|---|---|---|
| 3.5 | Stamp on every output | `src/common.py` (`save_table`, `stamp_figure`), footer of the report | every table, figure, log and page |
| A1 | NumPy grid, vectorised cost map, compared with a loop | `src/instance.py` | Table A1 |
| A2 | PEAS including both twists | `src/peas.py`, `src/twists.py` | Tables A2, A2 solvability; `city_map.png` |
| A3 | Environment classification with justifications | `src/peas.py` | Table A3 |
| A4 | Agent type, and why a simple reflex agent fails | `src/peas.py`, `src/reflex_agent.py` | Tables A4 and A4b; `reflex_agent.png` |
| B1 | BFS, UCS, DLS, IDS, Greedy and A* from scratch | `src/search.py` | used everywhere |
| B2 | One search problem (position, mask, fuel; plus load) | `src/problem.py` | console output of step B2 |
| B3 | Own heuristic, admissibility proof, consistency test, at least 2 baselines | `src/heuristics.py`, `src/heuristic_compare.py` | Tables B3a and B3b; `B3_heuristics.png` |
| B4 | A faster inadmissible heuristic gives a worse plan, with the gap | `src/inadmissible.py` | Tables B4a and B4b; `B4_routes.png`, `B4_tradeoff.png` |
| B5 | IDS vs A* under a memory limit | `src/memory_limit.py` | Tables B5a and B5b; `B5_ids_vs_astar.png` |
| C1 | One command | `run_all.py` | `results/run_all_log.txt` |
| C2 | All algorithms, our instance + 20 seeded scenarios, mean ± 95% CI | `src/scenarios.py`, `src/experiments.py` | Tables C1 and C2; `scenarios_raw.csv`; `C_scenarios_ci.png` |
| C3 | Route visualisation of 2 or more algorithms | `src/viz.py`, `src/experiments.py` | `C_routes_instance.png` (A*, BFS, Greedy) |
| C4 | Ablation | `src/experiments.py` | Table C3; `C_ablation.png` |
| C5 | IEEE report, 4-6 pages | `report/report_template.md`, `src/report_builder.py` | `report/report.docx`, `report.pdf`, `report.md` |
| 3.3 | Third twist | `src/twist3.py` | Tables T3a and T3b; `T3_routes.png` |
| Viva | Live parameter change within 5 minutes | `src/viva_check.py` | `viva_check.txt`; `viva_route.png` |
| 6 | README, requirements | `README.md`, `requirements.txt` | |

## 3. Design decisions

1. **State** = (row, col, delivered_mask, fuel), plus load with the third twist. Fuel must be in the state: the same cell with different fuel has different futures.
2. **Fuel rule:** every action uses 1 fuel, including teleports. Entering a station or the depot refuels. Zero fuel means a dead end.
3. **Heuristic** = max(B, F) [, C].
   - B: exact relaxed distance to the nearest stop plus an MST over the remaining stops.
   - F: a refuelling detour, applied when the tank cannot reach any stop.
   - C (third twist): a depot return when the vehicle is empty.
   - Each part comes with a proof, and an exhaustive consistency test serves as the machine check.
4. **Baselines are tunnel-safe:** plain Manhattan distance is inadmissible with teleports. The test shows this, and we use that result in the report.
5. **Memory:** peak memory is measured with `tracemalloc`, and the number of nodes held is counted for the memory limits. Heuristic tables are built before the search and reported separately.
6. **Reproducibility:** everything is seeded from the CMS IDs. The report is filled from `results/summary.json`, so its numbers always match the latest run.
7. **Viva speed:** `viva_check.py` takes command-line flags, so no file is edited during the viva, and it finishes in about 20 s.

## 4. Order of work

1. Generate the instance and check the ID; place the twists and check solvability.
2. Model the problem (A1-A4).
3. Write and test the search algorithms on the instance (B1-B2).
4. Design the heuristic, then prove it and run the exhaustive consistency test; compare it with the baselines (B3).
5. Run B4 and B5.
6. Run the scenario experiments, CI tables, ablation and route figures (C2-C4).
7. Run the third twist experiment.
8. Fill the report from the results, build the docx/pdf, and check the page count.
9. Write the README and viva notes; run `run_all.py` once from a clean state.

## 5. Verification checklist

- [x] The instance ID from our CMS IDs is c7ecfe06, and the grid matches the earlier copy byte for byte.
- [x] The vectorised cost map equals the loop output (assert).
- [x] Each plan is replayed with `problem.replay` and its cost re-computed (`twist3` and the B3 checks).
- [x] UCS, every A* variant and the twist-ON UCS agree on the optimal cost.
- [x] The consistency test reports 0 violations for h_ours and catches the textbook Manhattan heuristic.
- [x] Every table, figure and report page carries the stamp.
- [x] `viva_check.py` re-solves after a stop, terrain or fuel change in under 30 s.
