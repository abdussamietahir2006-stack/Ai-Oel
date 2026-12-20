"""Part A2: our two assigned twists - placement and a solvability check.

Twist 1 - fuel limit with charging stations (changes the STATE: a fuel component is added)
    * every action (walk or teleport) uses 1 unit of fuel; the tank holds FUEL_CAPACITY units
    * the agent starts full at the depot; entering a station OR the depot refills the tank
    * an action needs fuel >= 1, so with 0 fuel the agent is stranded (dead-end state)
Twist 2 - teleport tunnels (changes the ACTIONS and the COST function)
    * TUNNEL_PAIRS pairs of cells; standing on one end, TELEPORT moves the agent to the other
      end for TUNNEL_COST (and 1 fuel)

Positions come from an RNG seeded with the instance ID, so every laptop gets the same city.
The settings are saved to data/twists_<id>.json.
"""
import json
from collections import deque
from itertools import permutations

import numpy as np

import config
from config import STAMP, BLOCKED, TWIST_FILE
from common import save_table, update_summary, banner

MOVES = ((1, 0), (-1, 0), (0, 1), (0, -1))


def twist_settings(extra=None):
    """config.TWIST_SETTINGS with config.TWIST_OVERRIDES and `extra` applied on top."""
    return {**config.TWIST_SETTINGS, **config.TWIST_OVERRIDES, **(extra or {})}


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def pick_spread_cells(rng, free_cells, how_many, taken, min_gap):
    """Pick `how_many` free cells at least `min_gap` (Manhattan) from each other and from `taken`."""
    chosen = []
    for idx in rng.permutation(len(free_cells)):
        cell = tuple(int(x) for x in free_cells[idx])
        if all(manhattan(cell, t) >= min_gap for t in list(taken) + chosen):
            chosen.append(cell)
            if len(chosen) == how_many:
                return chosen
    raise RuntimeError("could not place the cells - lower the minimum gap")


def generate_twists(info, grid, s=None):
    """Place charging stations and tunnel pairs (seeded with the instance ID)."""
    s = s or twist_settings()
    rng = np.random.default_rng(int(info["instance_id"], 16))
    free = np.argwhere(grid != BLOCKED)
    taken = [tuple(info["start"])] + [tuple(x) for x in info["delivery_stops"]]

    stations = pick_spread_cells(rng, free, s["n_stations"], taken, s["station_min_gap"])
    taken += stations
    tunnels = []
    for _ in range(s["tunnel_pairs"]):
        a = pick_spread_cells(rng, free, 1, taken, 3)[0]
        far = [c for c in free if manhattan(tuple(c), a) >= s["tunnel_min_length"]]
        b = pick_spread_cells(rng, np.array(far), 1, taken + [a], 3)[0]   # far end: a useful tunnel
        tunnels.append([a, b])
        taken += [a, b]
    return {"fuel_capacity": int(s["fuel_capacity"]), "charging_stations": stations,
            "tunnel_cost": float(s["tunnel_cost"]), "tunnels": tunnels}


def load_twists():
    tw = json.loads(TWIST_FILE.read_text(encoding="utf-8"))
    tw["charging_stations"] = [tuple(x) for x in tw["charging_stations"]]
    tw["tunnels"] = [[tuple(a), tuple(b)] for a, b in tw["tunnels"]]
    return tw


def save_twists(tw):
    TWIST_FILE.write_text(json.dumps(tw, indent=2), encoding="utf-8")


def tunnel_partner(tw):
    """{tunnel end: other end}."""
    partner = {}
    for a, b in tw["tunnels"]:
        partner[tuple(a)], partner[tuple(b)] = tuple(b), tuple(a)
    return partner


def move_distances(grid, source, partner):
    """BFS number of ACTIONS (= fuel used) from `source` to every cell, teleports included."""
    dist = np.full(grid.shape, np.inf)
    dist[source] = 0
    q = deque([source])
    while q:
        r, c = q.popleft()
        nbrs = [(r + dr, c + dc) for dr, dc in MOVES]
        if (r, c) in partner:
            nbrs.append(partner[(r, c)])
        for nr, nc in nbrs:
            if (0 <= nr < grid.shape[0] and 0 <= nc < grid.shape[1] and grid[nr, nc] != BLOCKED
                    and dist[nr, nc] == np.inf):
                dist[nr, nc] = dist[r, c] + 1
                q.append((nr, nc))
    return dist


def check_solvable(info, grid, tw):
    """Fuel-aware solvability check (a SUFFICIENT condition).
    1. Refuel points = depot + stations. From the depot, find every refuel point reachable by
       hops of at most FUEL_CAPACITY actions (moves are reversible, so hops work both ways).
    2. Every stop needs a round trip  refuel -> stop -> refuel  within one tank, between
       reachable refuel points.
    If both hold, the agent can always deliver every parcel (one stop per round trip)."""
    cap = tw["fuel_capacity"]
    partner = tunnel_partner(tw)
    refuel = [tuple(info["start"])] + [tuple(s) for s in tw["charging_stations"]]
    d = {p: move_distances(grid, p, partner) for p in refuel}
    reached, q = {refuel[0]}, deque([refuel[0]])
    while q:
        p = q.popleft()
        for other in refuel:
            if other not in reached and d[p][other] <= cap:
                reached.add(other)
                q.append(other)
    per_stop = {}
    for s in info["delivery_stops"]:
        best = min(d[a][s] + d[b][s] for a in reached for b in reached)
        per_stop[tuple(s)] = (best, best <= cap)
    return all(ok for _, ok in per_stop.values()), reached, per_stop


def shortest_tour_moves(info, grid, tw):
    """Fewest actions to visit every stop from the depot, IGNORING fuel (all stop orders)."""
    partner = tunnel_partner(tw)
    pts = [tuple(info["start"])] + [tuple(s) for s in info["delivery_stops"]]
    d = {p: move_distances(grid, p, partner) for p in pts}
    return min(sum(d[a][b] for a, b in zip((pts[0],) + order, order))
               for order in permutations(pts[1:]))


def main(save=True):
    from instance import load_instance
    banner("PART A2 - twist placement and solvability")
    info, grid = load_instance()
    tw = generate_twists(info, grid)
    ok, reached, per_stop = check_solvable(info, grid, tw)
    tour = shortest_tour_moves(info, grid, tw)

    print(f"Fuel capacity {tw['fuel_capacity']} actions; refuel on entering a station or the depot")
    print(f"Charging stations: {tw['charging_stations']}")
    print(f"Tunnel pairs (teleport cost {tw['tunnel_cost']:.0f}): {tw['tunnels']}")
    print(f"Refuel points reachable from the depot: {len(reached)} of {1 + len(tw['charging_stations'])}")
    print(save_table("A2_solvability", ["Stop", "Best refuel-stop-refuel trip (actions)", "Fits in tank"],
                     [(str(s), f"{m:.0f}", "yes" if f else "NO") for s, (m, f) in per_stop.items()],
                     "TABLE A2 - fuel solvability check per stop"))
    print(f"Shortest delivery tour ignoring fuel: {tour:.0f} actions vs tank {tw['fuel_capacity']} "
          f"-> refuelling is {'MANDATORY' if tour > tw['fuel_capacity'] else 'not needed'}")
    print("SOLVABLE" if ok else "NOT SOLVABLE - change fuel_capacity or n_stations")
    if save:
        save_twists(tw)
        print(f"Saved {TWIST_FILE.name}")
    update_summary({"fuel_cap": tw["fuel_capacity"], "n_stations": len(tw["charging_stations"]),
                    "stations": ", ".join(str(s) for s in tw["charging_stations"]),
                    "tunnels": ", ".join(f"{a}-{b}" for a, b in tw["tunnels"]),
                    "tunnel_cost": f"{tw['tunnel_cost']:.0f}", "n_tunnels": len(tw["tunnels"]),
                    "tour_moves": f"{tour:.0f}", "solvable": "SOLVABLE" if ok else "NOT SOLVABLE"})
    print(STAMP)
    return info, grid, tw


if __name__ == "__main__":
    main()
