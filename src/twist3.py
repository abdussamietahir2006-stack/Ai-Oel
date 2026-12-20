"""Third twist (our proposal): carrying capacity.

Rule: the vehicle carries at most K parcels (config.CARRY_CAPACITY, K = 3). It leaves the depot
loaded with min(K, parcels left); a stop is delivered only if a parcel is on board; entering
the depot reloads (and refuels). The state gains a 5th component `load` (0..K), so the state
space grows by a factor K+1 and plans must include depot return trips.

We compare twist OFF vs ON with UCS (no heuristic, proves optimality), A* with h_ours without
the capacity part, and A* with the capacity part (h_ours + C), and we re-run the exhaustive
consistency test with the twist ON (every load level).
"""
from config import STAMP, CARRY_CAPACITY
from common import save_table, update_summary, banner
from problem import load_problem
from heuristics import Heuristics
from search import astar, ucs
from viz import plot_routes


def depot_returns(p, res):
    return sum(1 for s in res.states[1:] if (s[0], s[1]) == p.depot)


def main(run_ucs=True):
    banner(f"THIRD TWIST - carrying capacity K = {CARRY_CAPACITY}")
    off = load_problem()
    on = load_problem(carry_capacity=CARRY_CAPACITY)
    H_off = Heuristics(off)
    H_cap = Heuristics(on)                       # h_ours + capacity part C
    H_nocap = Heuristics(on, use_cap=False)      # h_ours ignoring capacity (still admissible)
    parts, total = on.state_space_size()
    print(f"State space with the twist: {' x '.join(map(str, parts))} = {total:,}")

    cons = []
    for name, h in (("h_ours (no capacity part)", H_nocap.h_ours), ("h_ours + capacity part", H_cap.h_ours)):
        checks, worst, _ = H_cap.consistency_test(h)
        cons.append((name, f"{checks:,}", f"{worst:+.1f}", "CONSISTENT" if worst <= 1e-9 else "NOT consistent"))
    print(save_table("T3_consistency", ["Heuristic (twist ON)", "Edges checked", "Worst h(n)-c-h(n')", "Verdict"],
                     cons, "TABLE T3a - consistency with the third twist (every load level)"))

    runs = [("OFF", off, "A* h_ours", lambda: astar(off, H_off.h_ours, "A* h_ours", track_memory=False))]
    if run_ucs:
        runs.insert(0, ("OFF", off, "UCS", lambda: ucs(off, track_memory=False)))
        runs.append(("ON", on, "UCS", lambda: ucs(on, track_memory=False)))
    runs += [("ON", on, "A* h_ours (no cap part)", lambda: astar(on, H_nocap.h_ours, "A* no cap", track_memory=False)),
             ("ON", on, "A* h_ours + cap part", lambda: astar(on, H_cap.h_ours, "A* + cap", track_memory=False))]
    rows, res = [], {}
    for tw, prob, name, fn in runs:
        r = fn()
        prob.verify(r)                           # replay: goal reached with the reported cost
        res[(tw, name)] = r
        rows.append((tw, name, f"{r.cost:.0f}", r.n_actions, f"{r.expanded:,}", f"{r.max_stored:,}",
                     f"{r.runtime_s:.2f}", depot_returns(prob, r)))
        print(f"  {tw:<4}{name:<26} cost {r.cost:.0f}, {r.expanded:,} expanded, {r.runtime_s:.1f}s")
    print(save_table("T3_results", ["Twist", "Search", "Cost", "Actions", "Expanded", "Max stored", "Time (s)",
                                    "Depot returns"], rows, f"TABLE T3b - third twist OFF vs ON (K={CARRY_CAPACITY})"))

    best_on = res[("ON", "A* h_ours + cap part")]
    best_off = res[("OFF", "A* h_ours")]
    gaps = [H_cap.admissibility_on_plan(H_cap.h_ours, best_on.states, best_on.cost),
            H_cap.admissibility_on_plan(H_nocap.h_ours, best_on.states, best_on.cost)]
    print(f"Admissibility along the optimal twist-ON plan: max h - h* = {gaps[0]:+.1f} (with cap part), "
          f"{gaps[1]:+.1f} (without)")
    best_off.algorithm, best_on.algorithm = "Twist OFF: A* h_ours", f"Twist ON (K={CARRY_CAPACITY}): A* h_ours + cap"
    plot_routes(on, [best_off, best_on], "T3_routes.png", "Third twist: carrying capacity")
    nocap = res[("ON", "A* h_ours (no cap part)")]
    update_summary({
        "t3_K": CARRY_CAPACITY, "t3_cost_off": f"{best_off.cost:.0f}", "t3_cost_on": f"{best_on.cost:.0f}",
        "t3_increase": f"{100 * (best_on.cost - best_off.cost) / best_off.cost:.1f}",
        "t3_returns": depot_returns(on, best_on), "t3_exp_cap": f"{best_on.expanded:,}",
        "t3_exp_nocap": f"{nocap.expanded:,}",
        "t3_saving": f"{100 * (1 - best_on.expanded / nocap.expanded):.0f}",
        "t3_exp_ucs": f"{res[('ON', 'UCS')].expanded:,}" if run_ucs else "not run",
        "t3_space": f"{total:,}", "t3_cons_edges": cons[1][1],
    })
    print(STAMP)


if __name__ == "__main__":
    main()
