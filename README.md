# CS-370 OEL: Autonomous Delivery Agent, Modelling and Route Planning

Raja Muhammad Abdussamie Tahir (502890) | Arsal Zaheer (534669) | M Usman (502542) | Naveera Farhan (502364)

Instance **c7ecfe06** was generated with `py -3.14 oel_instance.py 502890 534669 502542 502364`. It is a 39×39 grid with terrain costs road 4 / grass 5 / mud 8 / ford 9, the depot at (38,23) and 6 stops.

**Twists**

| Twist | Origin | What it changes |
|---|---|---|
| Fuel limit with charging stations | assigned | Every action uses 1 fuel from a 50-action tank. Entering a station or the depot refuels. Fuel is part of the state. |
| Teleport tunnels | assigned | 3 tunnel pairs, each teleport costs 6. Adds a TELEPORT action and changes the cost function. |
| Carrying capacity K = 3 | our proposal ([docs/twist3_proposal.md](docs/twist3_proposal.md)) | Adds `load` to the state. The vehicle reloads at the depot. |

**Our heuristic** is a fuel-aware, tunnel-aware Nearest + MST heuristic: `h = max(B, F)`.

- **B** is the exact relaxed distance (terrain and tunnels) to the nearest undelivered stop, plus the MST of the undelivered stops.
- **F** is a refuelling-detour bound, used when the tank cannot reach any stop.

It comes with proofs of admissibility and consistency, and an exhaustive consistency test (1.28 million edges, no violation). See `src/heuristics.py` and Section IV of the report.

## Setup (Windows, Python 3.14)

```
py -3.14 -m pip install -r requirements.txt
```

Only numpy, scipy, matplotlib and python-docx are used. Every search algorithm is written from scratch in `src/search.py`. If Microsoft Word is installed, the report is also exported to PDF.

## One command reproduces everything

```
py -3.14 -u run_all.py           # full run, about 11 minutes (664 s measured)
py -3.14 -u run_all.py --quick   # skips the two slowest runs (twist-ON UCS, full-task IDS)
```

This command:

1. Regenerates the instance from the CMS IDs.
2. Runs Parts A, B and C and the third twist.
3. Writes every table to `results/tables/` and every figure to `results/figures/`.
4. Fills the report template with the new numbers and builds `report/report.docx` and `report/report.pdf`.

The full console output goes to `results/run_all_log.txt`. Every table, figure, log section and report page carries the group stamp.

Each step can also be run on its own, for example `py -3.14 src/heuristic_compare.py`.

## Live change at the viva

No file needs to be edited. The script takes about 20 seconds:

```
py -3.14 src/viva_check.py --stop 2 19 20        # move stop 2 (a blocked cell prints the nearest free cells)
py -3.14 src/viva_check.py --terrain mud 3       # change a terrain cost
py -3.14 src/viva_check.py --fuel 40             # change the tank size
py -3.14 src/viva_check.py --tunnel-cost 2       # change the teleport cost
py -3.14 src/viva_check.py --stations 2          # regenerate with a different number of stations
py -3.14 src/viva_check.py --carry 2             # third twist on, with K = 2
```

Flags can be combined. Add `--ucs` to confirm the optimum with UCS as well.

The script reloads the city, rebuilds the twists, checks solvability, re-runs the consistency test of our heuristic, and solves the changed city with A*. It then prints the original and new cost, nodes and time, and draws `results/figures/viva_route.png`.

You can also make a permanent change in `src/config.py` (`STOP_OVERRIDES`, `TERRAIN_COST_OVERRIDES`, `TWIST_OVERRIDES`).

## Files

| File | Part | Purpose |
|---|---|---|
| `oel_instance.py` | given | The instructor's generator (unchanged) |
| `run_all.py` | C1 | The one command |
| `src/config.py` | all | Members, stamp, paths, twist settings, viva overrides |
| `src/common.py` | all | Stamped tables, summary file, figure stamp |
| `src/instance.py` | A1 | Instance → NumPy grid, vectorised vs loop cost map |
| `src/twists.py` | A2 | Station and tunnel placement, fuel solvability check |
| `src/peas.py` | A2-A4 | PEAS, environment classification, agent type |
| `src/reflex_agent.py` | A4 | Simple reflex agent stuck in a loop |
| `src/problem.py` | B2 | The search problem (state, actions, transitions, goal, plan replay check) |
| `src/search.py` | B1 | BFS, UCS, DLS, IDS, Greedy, A* with nodes, time and memory |
| `src/heuristics.py` | B3 | Our heuristic with proofs, baselines, consistency and admissibility tests |
| `src/heuristic_compare.py` | B3 | Consistency table and comparison with the baselines |
| `src/inadmissible.py` | B4 | Weighted A*, h_sum, Greedy: speed vs cost gap |
| `src/memory_limit.py` | B5 | IDS vs A* under memory limits |
| `src/scenarios.py` | C2 | 20 scenarios seeded from the CMS IDs |
| `src/experiments.py` | C2-C4 | All algorithms, mean ± 95% CI, Wilcoxon test, ablation, route figures |
| `src/twist3.py` | twist 3 | Carrying capacity, OFF vs ON |
| `src/viz.py` | C3 | City map and route panels |
| `src/viva_check.py` | viva | Live parameter change |
| `src/report_builder.py` | C5 | Template + results → IEEE docx/pdf |
| `report/report_template.md` | C5 | Report text with `{{placeholders}}` |
| `report/report.docx`, `report.pdf`, `report.md` | C5 | The generated report |
| `docs/PLAN.md` | | Requirement → file map, design decisions, checklist |
| `docs/viva_notes.md` | viva | Likely questions with answers, split of files between members |
| `docs/twist3_proposal.md` | 3.3 | Third-twist paragraph for approval |

## Key results (instance c7ecfe06)

| Check | Result |
|---|---|
| Optimal plan | cost 570, 118 actions, 0 teleports (UCS and every admissible A*) |
| A* with our heuristic | 14,631 expansions vs UCS 673,822, A* h_manhattan 472,626, A* h_farthest 307,008 |
| Consistency test | h_ours consistent on 1,277,299 edges. Textbook Manhattan is not (+206 on a teleport). |
| B4 | Greedy: 590 (+20) with 4.8× fewer nodes. Weighted A* w=1.5: 574 (+4) with 1.9× fewer nodes. |
| B5 | IDS holds 64 nodes but stops at depth 13 of 118. A* h_ours needs 25,240 nodes. |
| Reflex agent | stuck in a loop after 9 steps, 0/6 delivered |
| Third twist (K=3) | optimal cost 802 (+40.7%), 1 depot return. The capacity part saves 23% of expansions. |

The 20-scenario results (mean ± 95% CI) are in `results/tables/C_scenarios_main.txt` and in the report.
