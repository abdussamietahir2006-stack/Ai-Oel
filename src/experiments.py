"""Part C2-C4: compare every algorithm on our instance and on 20 random scenarios, visualise
routes, and run the ablation study of our heuristic.

Algorithms   BFS, UCS, DLS(L = fewest actions of a plan, found by BFS), IDS, Greedy (h_ours),
             A* with h_manhattan / h_farthest / h_ours.  DLS and IDS get DEPTH_NODE_BUDGET
             expansions each, then give up ("not solved").
Metrics      path cost, nodes expanded, runtime, peak memory (tracemalloc) - mean +/- 95% CI
             over the 20 scenarios (Student t, 19 degrees of freedom). Path cost is averaged
             over solved runs; we also give the cost gap to the optimum in % (paired).
             A Wilcoxon signed-rank test compares the nodes expanded by A* h_ours and the best
             baseline on the same 20 scenarios.
Ablation     A* with h_ours, and with one part removed at a time: MST, fuel part, tunnel
             awareness (the last one can overestimate, so we count worse-than-optimal plans).
Outputs      results/tables/C_*.txt|md, results/scenarios_raw.csv, results/figures/C_*.png
"""
import csv
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy import stats
import matplotlib.pyplot as plt

from config import STAMP, RESULTS, DEPTH_NODE_BUDGET, N_SCENARIOS
from common import save_table, update_summary, banner
from problem import load_problem
from heuristics import Heuristics
from scenarios import make_scenario
from search import bfs, ucs, dls, ids, greedy, astar
from viz import plot_routes, bar_chart, save

MAIN = ["BFS", "UCS", "DLS", "IDS", "Greedy h_ours", "A* h_manhattan", "A* h_farthest", "A* h_ours"]
ABLATION = ["A* h_ours", "- MST part", "- fuel part", "- tunnel awareness"]


def run_main(p, reuse=None):
    """All main algorithms on problem p. `reuse` = results already computed (Part B3)."""
    H = Heuristics(p)
    out = dict(reuse or {})
    out.setdefault("BFS", bfs(p))
    depth = out["BFS"].n_actions                      # fewest actions of any plan
    jobs = {
        "UCS": lambda: ucs(p),
        "DLS": lambda: dls(p, limit=depth, node_limit=DEPTH_NODE_BUDGET),
        "IDS": lambda: ids(p, node_limit=DEPTH_NODE_BUDGET),
        "Greedy h_ours": lambda: greedy(p, H.h_ours, "Greedy h_ours"),
        "A* h_manhattan": lambda: astar(p, H.h_manhattan, "A* h_manhattan"),
        "A* h_farthest": lambda: astar(p, H.h_farthest, "A* h_farthest"),
        "A* h_ours": lambda: astar(p, H.h_ours, "A* h_ours"),
    }
    for name, job in jobs.items():
        if name not in out:
            out[name] = job()
        out[name].algorithm = name if name != "DLS" else f"DLS(L={depth})"
        p.verify(out[name])                          # replay the plan: goal reached, cost correct
    return {n: out[n] for n in MAIN}


def run_ablation(p, full=None):
    out = {"A* h_ours": full or astar(p, Heuristics(p).h_ours)}
    for name, kw in (("- MST part", {"use_mst": False}), ("- fuel part", {"use_fuel": False}),
                     ("- tunnel awareness", {"use_tunnels": False})):
        out[name] = astar(p, Heuristics(p, **kw).h_ours, name)
        p.verify(out[name])
    return out


def mean_ci(values):
    x = np.asarray([v for v in values if v == v], dtype=float)
    if len(x) == 0:
        return float("nan"), float("nan")
    if len(x) == 1:
        return float(x[0]), 0.0
    return float(x.mean()), float(stats.t.ppf(0.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x)))


def pm(values, digits=1):
    m, h = mean_ci(values)
    return "n/a" if m != m else f"{m:,.{digits}f} ± {h:,.{digits}f}"


def summarise(records, names, opt_key="UCS"):
    """records: list of {name: SearchResult} (one per scenario) -> table rows + numbers."""
    rows, nums = [], {}
    for n in names:
        rs = [rec[n] for rec in records]
        solved = [r for r in rs if r.found]
        gaps = [100 * (rec[n].cost - rec[opt_key].cost) / rec[opt_key].cost for rec in records if rec[n].found]
        nums[n] = dict(cost=[r.cost for r in solved], exp=[r.expanded for r in rs],
                       ms=[1000 * r.runtime_s for r in rs], kb=[r.peak_kb for r in rs], gap=gaps)
        rows.append((n, f"{len(solved)}/{len(rs)}", pm(nums[n]["cost"]), pm(gaps, 2),
                     pm(nums[n]["exp"], 0), pm(nums[n]["ms"]), pm(nums[n]["kb"])))
    return rows, nums


HEAD = ["Algorithm", "Solved", "Path cost", "Gap to optimum %", "Nodes expanded", "Runtime (ms)", "Peak memory (KB)"]


def instance_part(p, reuse):
    res = run_main(p, reuse)
    rows = [(r.algorithm, "yes" if r.found else "no", f"{r.cost:.0f}" if r.found else "-",
             f"{100 * (r.cost - res['UCS'].cost) / res['UCS'].cost:+.1f}" if r.found else "-",
             f"{r.expanded:,}", f"{1000 * r.runtime_s:,.0f}", f"{r.peak_kb:,.0f}", r.note) for n, r in res.items()]
    print(save_table("C_instance_all_algorithms",
                     ["Algorithm", "Solved", "Cost", "Gap %", "Expanded", "Runtime (ms)", "Peak KB", "Note"], rows,
                     f"TABLE C1 - every algorithm on our instance {p.info['instance_id']}"))
    plot_routes(p, [res["A* h_ours"], res["BFS"], res["Greedy h_ours"]], "C_routes_instance.png",
                f"Routes on instance {p.info['instance_id']}")
    abl = run_ablation(p, res["A* h_ours"])
    return res, abl


def _scenario_job(i):
    """One scenario, every algorithm and ablation, in ONE worker process (picklable)."""
    p = make_scenario(i)
    rec = run_main(p)
    abl = run_ablation(p, rec["A* h_ours"])
    for r in list(rec.values()) + list(abl.values()):
        r.states = []                                # plans are not needed any more: smaller pickle
    return (p.info["instance_id"], p.n_rows, len(p.stops), p.capacity), rec, abl


def scenario_part():
    """The 20 scenarios run in parallel worker processes, one scenario per process. All the
    algorithms of a scenario run one after the other in the same process, so their runtimes
    are measured under the same conditions."""
    workers = max(1, min(6, (os.cpu_count() or 2) - 2))
    print(f"  running {N_SCENARIOS} scenarios on {workers} worker processes ...")
    records, abl_records = [], []
    raw = RESULTS / "scenarios_raw.csv"
    with open(raw, "w", newline="", encoding="utf-8") as f, ProcessPoolExecutor(workers) as pool:
        f.write(f"# {STAMP}\n")
        w = csv.writer(f)
        w.writerow(["scenario", "instance_id", "grid", "stops", "fuel", "algorithm", "solved", "cost",
                    "optimal_cost", "expanded", "generated", "max_stored", "runtime_ms", "peak_kb"])
        for i, (meta, rec, abl) in enumerate(pool.map(_scenario_job, range(N_SCENARIOS))):
            records.append(rec)
            abl_records.append({**abl, "UCS": rec["UCS"]})
            for n, r in list(rec.items()) + [(k, v) for k, v in abl.items() if k != "A* h_ours"]:
                w.writerow([i, *meta, n, r.found, f"{r.cost:.0f}" if r.found else "", f"{rec['UCS'].cost:.0f}",
                            r.expanded, r.generated, r.max_stored, f"{1000 * r.runtime_s:.2f}", f"{r.peak_kb:.1f}"])
            print(f"  scenario {i:2d} ({meta[0]}, {meta[1]}x{meta[1]}, {meta[2]} stops, fuel {meta[3]}): "
                  f"optimal {rec['UCS'].cost:.0f}; A* h_ours {rec['A* h_ours'].expanded:,} "
                  f"vs UCS {rec['UCS'].expanded:,} nodes")
    return records, abl_records


def figures(nums, abl_nums):
    cols = ["#7f8c8d", "#95a5a6", "#bdc3c7", "#d5dbdb", "#f39c12", "#2980b9", "#5dade2", "#c0392b"]
    fig, axes = plt.subplots(2, 2, figsize=(8.5, 6.2))
    for ax, key, lab, log in ((axes[0, 0], "cost", "path cost (solved)", False),
                              (axes[0, 1], "exp", "nodes expanded", True),
                              (axes[1, 0], "ms", "runtime (ms)", True),
                              (axes[1, 1], "kb", "peak memory (KB)", True)):
        ms = [mean_ci(nums[n][key]) for n in MAIN]
        bar_chart(ax, MAIN, [m for m, _ in ms], [h for _, h in ms], lab, log=log, colours=cols)
    save(fig, "C_scenarios_ci.png", f"{N_SCENARIOS} random scenarios: mean ± 95% CI")

    fig, axes = plt.subplots(1, 2, figsize=(7.5, 3.0))
    ms = [mean_ci(abl_nums[n]["exp"]) for n in ABLATION]
    bar_chart(axes[0], ABLATION, [m for m, _ in ms], [h for _, h in ms], "nodes expanded",
              colours=["#c0392b", "#f5b7b1", "#f5b7b1", "#f5b7b1"])
    ms = [mean_ci(abl_nums[n]["gap"]) for n in ABLATION]
    bar_chart(axes[1], ABLATION, [m for m, _ in ms], [h for _, h in ms], "gap to optimum (%)",
              colours=["#c0392b", "#f5b7b1", "#f5b7b1", "#f5b7b1"])
    save(fig, "C_ablation.png", "Ablation of our heuristic (20 scenarios, mean ± 95% CI)")


def main(reuse=None):
    banner("PART C - all algorithms on our instance and 20 random scenarios, ablation study")
    p = load_problem()
    inst, inst_abl = instance_part(p, reuse)

    records, abl_records = scenario_part()
    rows, nums = summarise(records, MAIN)
    print(save_table("C_scenarios_main", HEAD, rows,
                     f"TABLE C2 - {N_SCENARIOS} random scenarios, mean ± 95% CI (DLS/IDS budget "
                     f"{DEPTH_NODE_BUDGET:,} expansions)"))
    abl_rows, abl_nums = summarise(abl_records, ABLATION)
    worse = {n: sum(1 for g in abl_nums[n]["gap"] if g > 1e-9) for n in ABLATION}
    inst_rows = [(n, f"{r.cost:.0f}", f"{r.expanded:,}") for n, r in inst_abl.items()]
    abl_rows = [r + (f"{worse[r[0]]}/{len(abl_records)}", ir[1], ir[2]) for r, ir in zip(abl_rows, inst_rows)]
    print(save_table("C_ablation", HEAD + ["Worse plans", "Instance cost", "Instance expanded"], abl_rows,
                     "TABLE C3 - ablation: our heuristic with one part removed"))

    # paired test: does h_ours expand fewer nodes than the best baseline?
    ours = np.array(nums["A* h_ours"]["exp"])
    base_name = min(("A* h_manhattan", "A* h_farthest"), key=lambda n: np.mean(nums[n]["exp"]))
    base = np.array(nums[base_name]["exp"])
    p_val = stats.wilcoxon(ours, base, alternative="less").pvalue
    fewer = int((ours < base).sum())
    print(f"Wilcoxon signed-rank (A* h_ours < {base_name}, nodes expanded): p = {p_val:.2e}; "
          f"fewer nodes in {fewer}/{len(ours)} scenarios")
    figures(nums, abl_nums)

    m = lambda n, k, d=0: pm(nums[n][k], d)
    update_summary({
        "sc_exp_ours": m("A* h_ours", "exp"), "sc_exp_ucs": m("UCS", "exp"),
        "sc_exp_manh": m("A* h_manhattan", "exp"), "sc_exp_far": m("A* h_farthest", "exp"),
        "sc_ms_ours": m("A* h_ours", "ms"), "sc_ms_ucs": m("UCS", "ms"),
        "sc_kb_ours": m("A* h_ours", "kb"), "sc_kb_ucs": m("UCS", "kb"),
        "sc_cost_opt": m("UCS", "cost", 1), "sc_gap_bfs": pm(nums["BFS"]["gap"], 2),
        "sc_gap_greedy": pm(nums["Greedy h_ours"]["gap"], 2),
        "sc_solved_dls": rows[MAIN.index("DLS")][1], "sc_solved_ids": rows[MAIN.index("IDS")][1],
        "sc_base": base_name, "sc_p": f"{p_val:.1e}", "sc_fewer": f"{fewer}/{len(ours)}",
        "abl_full": pm(abl_nums["A* h_ours"]["exp"]), "abl_nomst": pm(abl_nums["- MST part"]["exp"]),
        "abl_nofuel": pm(abl_nums["- fuel part"]["exp"]), "abl_notun": pm(abl_nums["- tunnel awareness"]["exp"]),
        "abl_notun_worse": f"{worse['- tunnel awareness']}/{len(abl_records)}",
        "abl_notun_gap": pm(abl_nums["- tunnel awareness"]["gap"], 2),
        "inst_bfs_cost": f"{inst['BFS'].cost:.0f}", "inst_greedy_cost": f"{inst['Greedy h_ours'].cost:.0f}",
        "inst_dls": inst["DLS"].note, "inst_ids": inst["IDS"].note,
        "inst_abl_nomst": f"{inst_abl['- MST part'].expanded:,}",
        "inst_abl_nofuel": f"{inst_abl['- fuel part'].expanded:,}",
        "inst_abl_notun": f"{inst_abl['- tunnel awareness'].expanded:,}",
        "inst_abl_notun_cost": f"{inst_abl['- tunnel awareness'].cost:.0f}",
    })
    print(STAMP)


if __name__ == "__main__":
    main()
