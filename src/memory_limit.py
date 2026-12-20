"""Part B5: IDS vs A* under a memory limit.

"Memory" = the most search nodes held at once (max_stored): for A* the frontier plus the
reached table, for IDS the successor lists along the current path. We also report the real
peak Python memory (tracemalloc) for the short tasks.

(a) Full task under memory limits L: A* (and UCS) give up as soon as their tables exceed L.
(b) IDS on the full task: it needs only O(b*d) memory, so it fits ANY limit above a few
    hundred nodes - but it re-expands the tree at every depth and cannot reach depth 118.
(c) Short tasks (one parcel left, start exactly k actions away): IDS finishes for small k,
    its node count grows exponentially with k while its memory grows linearly.
"""
import matplotlib.pyplot as plt

from config import STAMP
from common import save_table, update_summary, banner
from problem import load_problem
from heuristics import Heuristics
from search import astar, ucs, ids

IDS_BUDGET = 2_000_000          # expansions (time budget) for IDS
LIMITS = (10_000, 25_000, 50_000, 100_000, 250_000, 500_000, 1_000_000)
STOP_FOR_SHORT_TASKS = 2        # the stop index used for part (c)
K_VALUES = (2, 4, 6, 8, 10, 12, 14, 16)
SMALL_LIMIT = 60               # a tight memory limit (nodes) for the short tasks


def part_a(p, H):
    rows = []
    for L in LIMITS:
        row = [f"{L:,}"]
        for name, fn in (("A* h_ours", lambda: astar(p, H.h_ours, mem_limit=L, track_memory=False)),
                         ("A* h_manhattan", lambda: astar(p, H.h_manhattan, mem_limit=L, track_memory=False)),
                         ("UCS", lambda: ucs(p, mem_limit=L, track_memory=False))):
            r = fn()
            row.append(f"cost {r.cost:.0f} (stored {r.max_stored:,})" if r.found else "OUT OF MEMORY")
        rows.append(row)
    print(save_table("B5_memory_limit_full_task", ["Memory limit (nodes)", "A* h_ours", "A* h_manhattan", "UCS"],
                     rows, "TABLE B5a - full task (all parcels) under a memory limit"))
    return rows


def part_b(p):
    r = ids(p, node_limit=IDS_BUDGET, track_memory=False)
    depth = getattr(r, "depth_reached", None)
    print(f"IDS on the full task: found={r.found}; held at most {r.max_stored} nodes; {r.note}; "
          f"{r.expanded:,} expansions in {r.runtime_s:.1f}s")
    return r, depth


def start_k_actions_away(p, H, stop_i, k):
    """A free cell whose fewest-actions distance to stop `stop_i` is exactly k (first in order)."""
    m = H.m_to[stop_i]
    cells = sorted(c for c in p.actions_from if m[c] == k and c not in p.refuel_cells and c not in p.stops)
    return cells[0] if cells else None


def part_c(p, H):
    others = p.all_delivered & ~(1 << STOP_FOR_SHORT_TASKS)
    rows, series = [], {"IDS": [], "A* h_ours": [], "UCS": []}
    for k in K_VALUES:
        cell = start_k_actions_away(p, H, STOP_FOR_SHORT_TASKS, k)
        if cell is None:
            continue
        sub = p.with_start(cell, others)
        Hs = Heuristics(sub)
        for name, fn in (("IDS", lambda: ids(sub, node_limit=IDS_BUDGET)),
                         ("A* h_ours", lambda: astar(sub, Hs.h_ours)),
                         ("UCS", lambda: ucs(sub))):
            r = fn()
            series[name].append((k, r))
            rows.append((k, str(cell), name, "yes" if r.found else "no", f"{r.cost:.0f}" if r.found else "-",
                         f"{r.expanded:,}", f"{r.max_stored:,}", f"{r.peak_kb:,.1f}", f"{r.runtime_s:.3f}",
                         "yes" if r.found and r.max_stored <= SMALL_LIMIT else "no"))
    print(save_table("B5_short_tasks", ["k", "Start", "Search", "Found", "Cost", "Expanded", "Max stored",
                                        "Peak KB", "Time (s)", f"Solves within {SMALL_LIMIT} nodes"], rows,
                     f"TABLE B5b - one parcel left (stop {STOP_FOR_SHORT_TASKS}), start k actions away"))
    return series


def figure(series):
    from viz import save
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.2))
    styles = {"IDS": ("#c0392b", "o"), "A* h_ours": ("#27ae60", "s"), "UCS": ("#7f8c8d", "^")}
    for name, pts in series.items():
        col, mk = styles[name]
        found = [(k, r) for k, r in pts if r.found]
        axes[0].plot([k for k, _ in found], [r.expanded for _, r in found], marker=mk, color=col, label=name)
        axes[1].plot([k for k, _ in found], [r.max_stored for _, r in found], marker=mk, color=col, label=name)
    for ax, lab in zip(axes, ("nodes expanded (time)", "max nodes stored (memory)")):
        ax.set_yscale("log")
        ax.set_xlabel("k = actions to the last stop", fontsize=8)
        ax.set_ylabel(lab, fontsize=8)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
    return save(fig, "B5_ids_vs_astar.png", "IDS: tiny memory, exponential time; A*: the reverse")


def main(full_task_ids=True):
    banner("PART B5 - IDS vs A* under a memory limit")
    p = load_problem()
    H = Heuristics(p)
    rows_a = part_a(p, H)
    if full_task_ids:
        r_ids, depth = part_b(p)
    else:
        print("(quick mode: IDS on the full task skipped)")
        r_ids, depth = None, "-"
    series = part_c(p, H)
    figure(series)

    first_ok = lambda col: next((rows_a[i][0] for i in range(len(rows_a)) if "cost" in rows_a[i][col]), "none")
    ids_pts = [(k, r) for k, r in series["IDS"] if r.found]
    ast_pts = dict(series["A* h_ours"])
    big_k, big = ids_pts[-1] if ids_pts else (None, None)
    update_summary({"b5_small": SMALL_LIMIT, "b5_ours_min_limit": first_ok(1), "b5_manh_min_limit": first_ok(2),
                    "b5_ucs_min_limit": first_ok(3), "b5_ids_stored": r_ids.max_stored if r_ids else "-",
                    "b5_ids_depth": depth, "b5_ids_exp": f"{r_ids.expanded:,}" if r_ids else "-",
                    "b5_ids_time": f"{r_ids.runtime_s:.0f}" if r_ids else "-",
                    "b5_k": big_k, "b5_k_ids_exp": f"{big.expanded:,}" if big else "-",
                    "b5_k_ids_stored": big.max_stored if big else "-",
                    "b5_k_astar_exp": f"{ast_pts[big_k].expanded:,}" if big else "-",
                    "b5_k_astar_stored": f"{ast_pts[big_k].max_stored:,}" if big else "-",
                    "b5_ids_unsolved": ", ".join(str(k) for k, r in series["IDS"] if not r.found) or "none"})
    print(STAMP)


if __name__ == "__main__":
    main()
