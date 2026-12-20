"""Viva: one live change of an instance parameter, re-solved in well under a minute.

Examples (run from the project folder):
    py -3.14 src/viva_check.py --stop 2 20 20          move stop 2 to cell (20, 20)
    py -3.14 src/viva_check.py --terrain mud 3         mud now costs 3
    py -3.14 src/viva_check.py --fuel 40               40-action tank
    py -3.14 src/viva_check.py --tunnel-cost 2         cheaper teleports
    py -3.14 src/viva_check.py --stations 2            regenerate with 2 charging stations
    py -3.14 src/viva_check.py --carry 2               third twist ON with K = 2
    add --ucs to confirm the optimum with UCS as well
The flags can be combined. Nothing on disk is changed except results/figures/viva_route.png and
results/tables/viva_check.*; the overrides in config.py are applied as well.

What it does: reload the instance with the change, rebuild the twists, run the fuel
solvability check, rebuild our heuristic and re-check its consistency on every edge, solve with
A* h_ours, and compare with the original instance (cost, nodes, time, route figure).
"""
import argparse
import time

from config import STAMP, TERRAINS
from common import save_table, banner
from instance import load_instance
from twists import load_twists, generate_twists, twist_settings, check_solvable
from problem import DeliveryProblem, load_problem
from heuristics import Heuristics
from search import astar, ucs
from viz import plot_routes


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stop", nargs=3, type=int, action="append", metavar=("IDX", "ROW", "COL"))
    ap.add_argument("--terrain", nargs=2, action="append", metavar=("NAME", "COST"))
    ap.add_argument("--fuel", type=int)
    ap.add_argument("--tunnel-cost", type=float)
    ap.add_argument("--stations", type=int)
    ap.add_argument("--carry", type=int, help="third twist: carrying capacity K")
    ap.add_argument("--ucs", action="store_true", help="also run UCS to confirm optimality")
    return ap.parse_args()


def build(args):
    stops = {i: (r, c) for i, r, c in (args.stop or [])}
    terrain = {}
    for name, cost in args.terrain or []:
        if name not in TERRAINS:
            raise SystemExit(f"unknown terrain {name!r}; use one of {TERRAINS}")
        terrain[name] = int(cost)
    try:
        info, grid = load_instance(stops, terrain)
    except ValueError as e:
        _, grid = load_instance()
        free = [(r, c) for r in range(grid.shape[0]) for c in range(grid.shape[1]) if grid[r, c] >= 0]
        hints = {i: sorted(free, key=lambda x: abs(x[0] - r) + abs(x[1] - c))[:3] for i, (r, c) in stops.items()}
        raise SystemExit(f"{e}\nNearest free cells: {hints}")

    extra = {}
    if args.stations is not None:
        extra["n_stations"] = args.stations
    if extra:                                        # positions change -> regenerate
        tw = generate_twists(info, grid, twist_settings(extra))
    else:                                            # keep the saved positions
        tw = load_twists()
        tw["fuel_capacity"] = twist_settings()["fuel_capacity"]
        tw["tunnel_cost"] = twist_settings()["tunnel_cost"]
    if args.fuel is not None:
        tw["fuel_capacity"] = args.fuel
    if args.tunnel_cost is not None:
        tw["tunnel_cost"] = args.tunnel_cost
    special = set(tw["charging_stations"]) | {c for pair in tw["tunnels"] for c in pair}
    clash = [s for s in info["delivery_stops"] if s in special]
    if clash:
        raise SystemExit(f"stop(s) {clash} lie on a charging station or tunnel end - pick another cell")
    return info, grid, tw


def main():
    args = parse()
    banner("VIVA CHECK - live change of an instance parameter")
    t_start = time.perf_counter()
    info, grid, tw = build(args)
    p = DeliveryProblem(info, grid, tw, carry_capacity=args.carry)
    print(f"Changed: stops={args.stop} terrain={args.terrain} fuel={args.fuel} tunnel_cost={args.tunnel_cost} "
          f"stations={args.stations} carry={args.carry}")
    print(f"Now: stops {p.stops}, costs {info['terrain_cost']}, fuel {p.capacity}, "
          f"tunnel cost {p.tunnel_cost:.0f}, stations {p.stations}")

    ok, reached, per_stop = check_solvable(info, grid, tw)
    print(f"Fuel solvability check (sufficient condition): {'SOLVABLE' if ok else 'NOT guaranteed'}")
    if not ok:
        print("  stops without a refuel-stop-refuel round trip:",
              [s for s, (_, f) in per_stop.items() if not f], "- A* will still try (it is complete)")

    H = Heuristics(p)
    checks, worst, _ = H.consistency_test(H.h_ours)
    print(f"Our heuristic on the changed city: {checks:,} edges, worst h(n)-c-h(n') = {worst:+.1f} -> "
          f"{'CONSISTENT' if worst <= 1e-9 else 'NOT consistent'}")
    new = astar(p, H.h_ours, "A* h_ours (changed)", track_memory=False)
    runs = [new]
    if args.ucs:
        runs.append(ucs(p, track_memory=False))

    p0 = load_problem()
    old = astar(p0, Heuristics(p0).h_ours, "A* h_ours (original)", track_memory=False)
    rows = [(r.algorithm, f"{r.cost:.0f}" if r.found else "no plan", r.n_actions if r.found else "-",
             f"{r.expanded:,}", f"{r.runtime_s:.2f}", r.note) for r in [old] + runs]
    print(save_table("viva_check", ["Run", "Cost", "Actions", "Expanded", "Time (s)", "Note"], rows,
                     "VIVA - original vs changed instance"))
    if new.found:
        plot_routes(p, [old, new], "viva_route.png", "Viva change: original vs changed instance")
        print("Route figure: results/figures/viva_route.png")
    print(f"Total time {time.perf_counter() - t_start:.1f} s")
    print(STAMP)


if __name__ == "__main__":
    main()
