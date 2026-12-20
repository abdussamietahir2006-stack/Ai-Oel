"""Part A1: load our instance into a NumPy grid and build the cost map.

The instance is produced by the instructor's oel_instance.make_instance() from our four CMS IDs
(the same IDs always give the same city, ID c7ecfe06). The files are written to data/.

Grid codes: 0 road, 1 grass, 2 mud, 3 ford, -1 blocked.
Cost map:   cost[r, c] = cost of ENTERING cell (r, c); blocked cells cost +inf.

Vectorised version: one fancy-indexing lookup. We append +inf to the terrain-cost table, so
the code -1 (blocked) indexes the LAST entry:  lut = [road, grass, mud, ford, inf];  lut[grid].
Loop version: a Python double loop over every cell. Both must give the identical array.
"""
import json
import timeit

import numpy as np

import config
from config import (STAMP, CMS_IDS, BLOCKED, TERRAINS, INSTANCE_JSON, GRID_FILE,
                    EXPECTED_INSTANCE_ID)
from common import save_table, update_summary, banner
from oel_instance import make_instance


# ----------------------------------------------------------------------------- loading
def generate_instance_files():
    """Run the instructor's generator with our CMS IDs and save the instance to data/."""
    info, grid = make_instance(CMS_IDS)
    if info["instance_id"] != EXPECTED_INSTANCE_ID:
        raise RuntimeError(f"CMS IDs gave instance {info['instance_id']}, expected {EXPECTED_INSTANCE_ID}")
    INSTANCE_JSON.write_text(json.dumps(info, indent=2), encoding="utf-8")
    np.save(GRID_FILE, grid)
    return info, grid


def load_instance(stop_overrides=None, terrain_overrides=None):
    """Return (info, grid). Stops and start become tuples. Viva overrides are applied here,
    so every script sees them: the ones in config.py, plus any passed as arguments."""
    if not INSTANCE_JSON.exists() or not GRID_FILE.exists():
        generate_instance_files()
    info = json.loads(INSTANCE_JSON.read_text(encoding="utf-8"))
    grid = np.load(GRID_FILE).astype(np.int64)
    info["start"] = tuple(info["start"])
    info["delivery_stops"] = [tuple(s) for s in info["delivery_stops"]]

    stops = {**config.STOP_OVERRIDES, **(stop_overrides or {})}
    for idx, cell in stops.items():
        cell = tuple(int(x) for x in cell)
        if not (0 <= cell[0] < grid.shape[0] and 0 <= cell[1] < grid.shape[1]) or grid[cell] == BLOCKED:
            raise ValueError(f"stop override {idx} -> {cell}: the cell is blocked or outside the grid")
        if cell == info["start"] or cell in info["delivery_stops"]:
            raise ValueError(f"stop override {idx} -> {cell}: the cell is already the depot or a stop")
        info["delivery_stops"][int(idx)] = cell
    info["terrain_cost"] = {**info["terrain_cost"], **config.TERRAIN_COST_OVERRIDES,
                            **(terrain_overrides or {})}
    return info, grid


# ----------------------------------------------------------------------------- cost map
def terrain_cost_array(info):
    """[road, grass, mud, ford] costs as a NumPy array indexed by the grid code."""
    return np.array([info["terrain_cost"][t] for t in TERRAINS], dtype=float)


def cost_map_vectorised(grid, costs):
    lut = np.append(costs, np.inf)          # index -1 (blocked) -> last entry = inf
    return lut[grid]


def cost_map_loop(grid, costs):
    n_rows, n_cols = grid.shape
    out = np.empty((n_rows, n_cols))
    for r in range(n_rows):
        for c in range(n_cols):
            code = grid[r, c]
            out[r, c] = np.inf if code == BLOCKED else costs[code]
    return out


def mean_time_ms(fn, *args, repeats):
    return 1000 * timeit.timeit(lambda: fn(*args), number=repeats) / repeats


def benchmark(grid, costs):
    """Time both versions on our grid and on a 10x larger tiled grid (to show scaling)."""
    rows = []
    for label, g, reps in (("our grid", grid, 300), ("tiled 10x10", np.tile(grid, (10, 10)), 5)):
        assert np.array_equal(cost_map_vectorised(g, costs), cost_map_loop(g, costs))
        t_vec = mean_time_ms(cost_map_vectorised, g, costs, repeats=reps * 10)
        t_loop = mean_time_ms(cost_map_loop, g, costs, repeats=reps)
        rows.append((label, f"{g.shape[0]}x{g.shape[1]}", t_vec, t_loop, t_loop / t_vec))
    return rows


def describe(info, grid):
    n = grid.shape[0]
    counts = {t: int((grid == i).sum()) for i, t in enumerate(TERRAINS)}
    blocked = int((grid == BLOCKED).sum())
    return n, counts, blocked


def main():
    banner("PART A1 - instance loading and vectorised cost map")
    info, grid = generate_instance_files()          # always regenerate from the CMS IDs
    info, grid = load_instance()                    # ... then load it (with any overrides)
    n, counts, blocked = describe(info, grid)
    print(f"Instance {info['instance_id']}: {n}x{n} grid, obstacle density {info['obstacle_density']}"
          f" ({blocked} blocked cells)")
    print(f"Terrain costs: {info['terrain_cost']}   cell counts: {counts}")
    print(f"Depot/start: {info['start']}   stops: {info['delivery_stops']}")
    print(f"Assigned twists: {info['twists']}")
    print(f"(Semester project settings: adversary={info['adversary']}, slip={info['slip_probability']}, "
          f"adversary depth={info['adversary_search_depth']})")

    costs = terrain_cost_array(info)
    rows = benchmark(grid, costs)
    print(save_table("A1_cost_map_timing",
                     ["Grid", "Size", "Vectorised (ms)", "Python loop (ms)", "Speed-up"],
                     [(a, b, f"{v:.4f}", f"{l:.3f}", f"{s:.0f}x") for a, b, v, l, s in rows],
                     "TABLE A1 - cost-map construction, identical outputs (assert passed)"))
    update_summary({
        "instance_id": info["instance_id"], "grid_n": n, "density": info["obstacle_density"],
        "n_blocked": blocked, "n_free": int(n * n - blocked), "n_stops": len(info["delivery_stops"]),
        "start": str(info["start"]), "stops": ", ".join(str(s) for s in info["delivery_stops"]),
        "cost_road": info["terrain_cost"]["road"], "cost_grass": info["terrain_cost"]["grass"],
        "cost_mud": info["terrain_cost"]["mud"], "cost_ford": info["terrain_cost"]["ford"],
        "speedup": f"{rows[0][4]:.0f}", "speedup_big": f"{rows[1][4]:.0f}",
        "t_vec": f"{rows[0][2]:.4f}", "t_loop": f"{rows[0][3]:.3f}",
        "adversary": info["adversary"], "slip": info["slip_probability"],
    })
    print(STAMP)


if __name__ == "__main__":
    main()
