"""Part B3: test our heuristic and compare it with the baselines on our instance.

1. Exhaustive consistency test (every cell x mask x action x relevant fuel level) for our
   heuristic, its ablated versions and the baselines. Consistent + h(goal)=0 => admissible.
2. Admissibility along the optimal plan (found by UCS, which needs no heuristic).
3. A* with each heuristic vs UCS: path cost, nodes expanded, runtime, peak memory and the
   effective branching factor b*.
Outputs: results/tables/B3_consistency.*, B3_heuristic_comparison.*, figures/B3_heuristics.png
"""
import time
import tracemalloc

import matplotlib.pyplot as plt

from config import STAMP
from common import save_table, update_summary, banner, fmt
from problem import load_problem
from heuristics import Heuristics
from search import astar, ucs, effective_branching_factor, HEADER
from viz import bar_chart, save


def consistency_table(p):
    H = Heuristics(p)
    variants = [
        ("h_ours (fuel + tunnels + MST)", H.h_ours, True),
        ("h_ours without fuel part", Heuristics(p, use_fuel=False).h_ours, False),
        ("h_ours without MST part", Heuristics(p, use_mst=False).h_ours, True),
        ("h_ours without tunnel awareness", Heuristics(p, use_tunnels=False).h_ours, True),
        ("baseline h_manhattan (tunnel-safe)", H.h_manhattan, False),
        ("baseline h_farthest (tunnel-safe)", H.h_farthest, False),
        ("textbook c_min x Manhattan (no tunnels)", H.h_manhattan_plain, False),
    ]
    rows, verdicts = [], {}
    for name, h, fuel_dep in variants:
        t0 = time.perf_counter()
        checks, worst, edge = H.consistency_test(h, fuel_dependent=fuel_dep)
        ok = worst <= 1e-9
        verdicts[name] = ok
        example = "" if ok else f"{edge[0][:3]} --{edge[1]}--> {edge[2][:3]}"
        rows.append((name, f"{checks:,}", f"{worst:+.1f}", "CONSISTENT" if ok else "NOT consistent",
                     example, f"{time.perf_counter() - t0:.1f}"))
    print(save_table("B3_consistency", ["Heuristic", "Edges checked", "Worst h(n)-c-h(n')", "Verdict",
                                        "Worst edge (pos, mask)", "Test time (s)"], rows,
                     "TABLE B3a - exhaustive consistency test on our instance"))
    return rows


def compare(p):
    """UCS + A* with every heuristic. Returns {name: SearchResult} (reused by Part C)."""
    tracemalloc.start()
    t0 = time.perf_counter()
    H = Heuristics(p)                       # Dijkstra/BFS maps + every per-mask table
    build_s = time.perf_counter() - t0
    build_mb = tracemalloc.get_traced_memory()[1] / 2 ** 20
    tracemalloc.stop()
    print(f"Pre-processing (all heuristics, {p.all_delivered + 1} masks): {build_s:.2f} s, {build_mb:.1f} MB "
          f"- done once, before any search, so it is not counted in the search memory below")
    update_summary({"h_build_s": f"{build_s:.2f}", "h_build_mb": f"{build_mb:.1f}"})
    print(HEADER)
    runs = {"UCS": ucs(p)}
    print(runs["UCS"].row())
    for name, h in [("A* h_ours", H.h_ours), ("A* h_manhattan", H.h_manhattan),
                    ("A* h_farthest", H.h_farthest)]:
        runs[name] = astar(p, h, name=name)
        print(runs[name].row())
    for r in runs.values():
        p.verify(r)                         # replay every plan: goal reached, cost correct
    print("All plans replayed from the start state: goal reached, costs confirmed.")
    opt = runs["UCS"]
    rows = []
    hs = {"UCS": H.h_zero, "A* h_ours": H.h_ours, "A* h_manhattan": H.h_manhattan,
          "A* h_farthest": H.h_farthest}
    for name, r in runs.items():
        gap = H.admissibility_on_plan(hs[name], opt.states, opt.cost)
        rows.append((name, fmt(hs[name](p.initial_state()), 0), fmt(r.cost, 0), r.n_actions,
                     f"{r.expanded:,}", f"{r.max_stored:,}", f"{r.runtime_s:.2f}", f"{r.peak_kb / 1024:.1f}",
                     f"{effective_branching_factor(r.expanded, r.n_actions):.4f}",
                     f"{gap:+.0f}", "yes" if gap <= 1e-9 else "NO"))
    print(save_table("B3_heuristic_comparison",
                     ["Search", "h(start)", "Cost", "Actions", "Expanded", "Max stored", "Time (s)",
                      "Peak MB", "b*", "max h-h*", "Admissible"], rows,
                     "TABLE B3b - our heuristic vs baselines on our instance (UCS = h 0)"))
    return runs, H


def figure(runs):
    names = list(runs)
    fig, axes = plt.subplots(1, 3, figsize=(9, 3.2))
    cols = ["#95a5a6", "#c0392b", "#2980b9", "#27ae60"]
    bar_chart(axes[0], names, [runs[n].expanded for n in names], None, "nodes expanded", log=True, colours=cols)
    bar_chart(axes[1], names, [runs[n].runtime_s for n in names], None, "runtime (s)", log=True, colours=cols)
    bar_chart(axes[2], names, [runs[n].peak_kb / 1024 for n in names], None, "peak memory (MB)", log=True,
              colours=cols)
    return save(fig, "B3_heuristics.png", "Our heuristic vs baselines on instance c7ecfe06 (all optimal)")


def main():
    banner("PART B3 - our heuristic: consistency, admissibility and comparison with baselines")
    p = load_problem()
    cons = consistency_table(p)
    runs, H = compare(p)
    figure(runs)
    s0 = p.initial_state()
    ours, ucs_r = runs["A* h_ours"], runs["UCS"]
    best_base = min(("A* h_manhattan", "A* h_farthest"), key=lambda n: runs[n].expanded)
    update_summary({
        "opt_cost": fmt(ucs_r.cost, 0), "opt_actions": ucs_r.n_actions,
        "opt_teleports": ucs_r.actions.count("TELEPORT"),
        "h0_ours": fmt(H.h_ours(s0), 0), "h0_manh": fmt(H.h_manhattan(s0), 0), "h0_far": fmt(H.h_farthest(s0), 0),
        "exp_ours": f"{ours.expanded:,}", "exp_ucs": f"{ucs_r.expanded:,}",
        "exp_manh": f"{runs['A* h_manhattan'].expanded:,}", "exp_far": f"{runs['A* h_farthest'].expanded:,}",
        "t_ours": f"{ours.runtime_s:.2f}", "t_ucs": f"{ucs_r.runtime_s:.2f}",
        "mem_ours": f"{ours.peak_kb / 1024:.1f}", "mem_ucs": f"{ucs_r.peak_kb / 1024:.1f}",
        "ratio_ucs": f"{ucs_r.expanded / ours.expanded:.0f}",
        "ratio_base": f"{runs[best_base].expanded / ours.expanded:.0f}", "best_base": best_base,
        "cons_edges": cons[0][1], "plain_worst": cons[-1][2], "plain_edge": cons[-1][4],
        "notun_worst": cons[3][2], "nofuel_edges": cons[1][1],
    })
    print(STAMP)
    return runs


if __name__ == "__main__":
    main()
