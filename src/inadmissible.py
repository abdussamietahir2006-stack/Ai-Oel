"""Part B4: a faster but INADMISSIBLE heuristic returns a worse plan - and by how much.

Inadmissible heuristics tried (all overestimate somewhere):
    Weighted A*  f = g + w * h_ours   with w = 1.5, 2, 3, 5   (w * h can exceed the true cost)
    A* h_sum     h = sum over undelivered stops of d(pos, j)  (counts shared road many times)
    Greedy       f = h_ours only  (ignores g; same as w -> infinity)
We report the cost gap to the optimal plan on our instance and, over the 20 scenarios, how
often each one returns a worse plan and the mean gap.
"""
import numpy as np
import matplotlib.pyplot as plt

from config import STAMP
from common import save_table, update_summary, banner
from problem import load_problem
from heuristics import Heuristics
from scenarios import all_scenarios
from search import astar, greedy
from viz import plot_routes, save


def h_sum_factory(H):
    cache = {}

    def h_sum(s):                       # sum of distances to EVERY undelivered stop
        mask = s[2]
        if mask not in cache:
            left = H.left(mask)
            cache[mask] = (np.sum([H.d_to[i] for i in left], axis=0) if left
                           else np.zeros(H.p.grid.shape)).tolist()
        return cache[mask][s[0]][s[1]]
    return h_sum


def contenders(p):
    H = Heuristics(p)
    runs = [("A* h_ours (w=1, admissible)", lambda: astar(p, H.h_ours, "A* h_ours", track_memory=False))]
    for w in (1.5, 2, 3, 5):
        runs.append((f"Weighted A* w={w}", lambda w=w: astar(p, lambda s: w * H.h_ours(s), f"wA* w={w}", track_memory=False)))
    h_sum = h_sum_factory(H)
    runs.append(("A* h_sum (inadmissible)", lambda: astar(p, h_sum, "A* h_sum", track_memory=False)))
    runs.append(("Greedy h_ours", lambda: greedy(p, H.h_ours, "Greedy h_ours", track_memory=False)))
    return runs


def main():
    banner("PART B4 - inadmissible heuristics: faster, but worse plans")
    p = load_problem()
    results = {name: run() for name, run in contenders(p)}
    opt = results["A* h_ours (w=1, admissible)"]
    rows = []
    for name, r in results.items():
        gap = r.cost - opt.cost
        rows.append((name, f"{r.cost:.0f}", f"{gap:+.0f}", f"{100 * gap / opt.cost:+.1f}%", f"{r.expanded:,}",
                     f"{opt.expanded / max(r.expanded, 1):.1f}x", f"{r.max_stored:,}", f"{r.runtime_s:.2f}"))
    print(save_table("B4_inadmissible_instance",
                     ["Search", "Cost", "Gap", "Gap %", "Expanded", "Fewer nodes", "Max stored", "Time (s)"],
                     rows, f"TABLE B4a - our instance (optimal cost {opt.cost:.0f})"))

    # the same comparison on the 20 scenarios
    names = list(results)
    gaps = {n: [] for n in names}
    ratio = {n: [] for n in names}
    for sp in all_scenarios():
        runs = {name: run() for name, run in contenders(sp)}
        best = runs[names[0]]
        for n in names:
            gaps[n].append(100 * (runs[n].cost - best.cost) / best.cost)
            ratio[n].append(best.expanded / max(runs[n].expanded, 1))
    rows2 = [(n, f"{sum(g > 1e-9 for g in gaps[n])}/{len(gaps[n])}", f"{np.mean(gaps[n]):.2f}%",
              f"{np.max(gaps[n]):.2f}%", f"{np.mean(ratio[n]):.1f}x") for n in names]
    print(save_table("B4_inadmissible_scenarios",
                     ["Search", "Worse plans", "Mean gap", "Max gap", "Mean node saving"], rows2,
                     "TABLE B4b - 20 random scenarios"))

    # route figure: optimal vs the most extreme inadmissible plans
    show = [opt, results["Weighted A* w=1.5"], results["A* h_sum (inadmissible)"], results["Greedy h_ours"]]
    plot_routes(p, show, "B4_routes.png", "Admissible A* vs inadmissible searches")
    fig, ax = plt.subplots(figsize=(5, 3.4))
    for n, r in results.items():
        ax.scatter(r.expanded, r.cost, s=40)
        ax.annotate(n.replace(" (inadmissible)", "").replace(" (w=1, admissible)", ""),
                    (r.expanded, r.cost), fontsize=6, xytext=(4, 2), textcoords="offset points")
    ax.set_xscale("log")
    ax.set_xlabel("nodes expanded (log)", fontsize=8)
    ax.set_ylabel("plan cost", fontsize=8)
    ax.axhline(opt.cost, ls="--", color="grey", lw=0.8)
    ax.grid(alpha=0.3)
    save(fig, "B4_tradeoff.png", "Speed vs plan quality on our instance")

    w15 = results["Weighted A* w=1.5"]
    w2, hs, gr = results["Weighted A* w=2"], results["A* h_sum (inadmissible)"], results["Greedy h_ours"]
    update_summary({"b4_w15_cost": f"{w15.cost:.0f}", "b4_w15_gap": f"{w15.cost - opt.cost:+.0f}",
                    "b4_w15_exp": f"{w15.expanded:,}",
                    "b4_greedy_ratio": f"{opt.expanded / gr.expanded:.1f}",
                    "b4_w15_ratio": f"{opt.expanded / w15.expanded:.1f}",
                    "b4_sc_w15_worse": rows2[1][1], "b4_sc_w15_gap": rows2[1][2],
                    "b4_sc_w15_save": rows2[1][4], "b4_sc_greedy_save": rows2[-1][4],
                    "b4_w2_cost": f"{w2.cost:.0f}", "b4_w2_gap": f"{w2.cost - opt.cost:+.0f}",
                    "b4_w2_exp": f"{w2.expanded:,}",
                    "b4_hsum_cost": f"{hs.cost:.0f}", "b4_hsum_gap": f"{hs.cost - opt.cost:+.0f}",
                    "b4_hsum_gappct": f"{100 * (hs.cost - opt.cost) / opt.cost:.1f}",
                    "b4_hsum_exp": f"{hs.expanded:,}",
                    "b4_greedy_cost": f"{gr.cost:.0f}", "b4_greedy_gap": f"{gr.cost - opt.cost:+.0f}",
                    "b4_greedy_exp": f"{gr.expanded:,}",
                    "b4_sc_hsum_worse": rows2[names.index("A* h_sum (inadmissible)")][1],
                    "b4_sc_hsum_gap": rows2[names.index("A* h_sum (inadmissible)")][2],
                    "b4_sc_greedy_worse": rows2[-1][1], "b4_sc_greedy_gap": rows2[-1][2]})
    print(STAMP)


if __name__ == "__main__":
    main()
