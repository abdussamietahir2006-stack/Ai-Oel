"""Part C2: 20 random scenarios seeded from our CMS IDs.

Each scenario is generated exactly like oel_instance.make_instance (same RNG, same terrain
probabilities, same obstacle density range, solvability by BFS), only smaller so that every
algorithm can be run 20 times: grid 20-26, 3-5 stops.
    seed_i = SHA-256( "|".join(sorted(CMS_IDS)) + "|scenario<i>" )
Both assigned twists are present in every scenario:
    3 charging stations (min gap 6), 2 tunnel pairs (min length 10),
    tunnel cost = cheapest terrain + 2,
    fuel capacity = ceil(1.2 x the smallest capacity that passes twists.check_solvable),
    so fuel is always a real constraint but every scenario is solvable.
"""
import hashlib
import math

import numpy as np

from config import CMS_IDS, N_SCENARIOS, STAMP
from oel_instance import reachable, TERRAINS
from twists import generate_twists, check_solvable
from problem import DeliveryProblem


def make_city(i):
    key = "|".join(sorted(CMS_IDS)) + f"|scenario{i}"
    h = hashlib.sha256(key.encode()).hexdigest()
    rng = np.random.default_rng(int(h[:16], 16))
    n = int(rng.integers(20, 27))
    costs = sorted(int(x) for x in rng.choice(np.arange(1, 10), 4, replace=False))
    density = float(rng.uniform(0.15, 0.30))
    while True:
        grid = rng.choice(4, size=(n, n), p=[0.4, 0.3, 0.2, 0.1])
        grid[rng.random((n, n)) < density] = -1
        free = np.argwhere(grid >= 0)
        pick = free[rng.choice(len(free), 1 + int(rng.integers(3, 6)), replace=False)]
        start, stops = tuple(map(int, pick[0])), [tuple(map(int, q)) for q in pick[1:]]
        if reachable(grid.tolist(), start, stops):
            break
    info = {"instance_id": h[:8], "grid_size": n, "terrain_cost": dict(zip(TERRAINS, costs)),
            "obstacle_density": round(density, 3), "start": start, "delivery_stops": stops}
    return info, grid.astype(np.int64)


def make_twists(info, grid):
    settings = {"n_stations": 3, "station_min_gap": 6, "tunnel_pairs": 2, "tunnel_min_length": 10,
                "tunnel_cost": min(info["terrain_cost"].values()) + 2, "fuel_capacity": 0}
    tw = generate_twists(info, grid, settings)          # positions do not depend on fuel
    ok = lambda cap: check_solvable(info, grid, {**tw, "fuel_capacity": cap})[0]
    lo, hi = 1, 2 * int((grid >= 0).sum())
    if not ok(hi):
        raise RuntimeError(f"scenario {info['instance_id']} is not solvable at any fuel capacity")
    while lo < hi:                                      # smallest capacity that passes
        mid = (lo + hi) // 2
        lo, hi = (lo, mid) if ok(mid) else (mid + 1, hi)
    tw["fuel_capacity"] = math.ceil(1.2 * lo)
    return tw


def make_scenario(i):
    info, grid = make_city(i)
    return DeliveryProblem(info, grid, make_twists(info, grid))


def all_scenarios(n=N_SCENARIOS):
    return [make_scenario(i) for i in range(n)]


if __name__ == "__main__":
    print(STAMP)
    for i, p in enumerate(all_scenarios()):
        print(f"scenario {i:2d}  id {p.info['instance_id']}  {p.n_rows}x{p.n_cols}  stops {len(p.stops)}  "
              f"fuel {p.capacity}  tunnel cost {p.tunnel_cost:.0f}  costs {p.info['terrain_cost']}")
    print(STAMP)
