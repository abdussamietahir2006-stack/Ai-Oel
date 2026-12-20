"""Part B2: the whole delivery task as ONE search problem.

STATE  = (row, col, delivered_mask, fuel)                 [+ load with the third twist]
    row, col        agent position
    delivered_mask  bit i = 1 once stop i is delivered  (6 stops -> 64 masks)
    fuel            actions left in the tank, 0 .. FUEL_CAPACITY
INITIAL STATE  = (depot_row, depot_col, 0, FUEL_CAPACITY)
GOAL TEST      = delivered_mask == 2^k - 1  (every parcel delivered; the agent need not return)
ACTIONS        each needs fuel >= 1 and uses 1 fuel
    N / S / W / E   into a free neighbour        step cost = terrain cost of the NEW cell
    TELEPORT        only on a tunnel end         step cost = tunnel cost, lands on the other end
TRANSITION side effects (on ENTERING a cell)
    * an undelivered stop is delivered (its bit is set)
    * a charging station or the depot refills the tank to FUEL_CAPACITY

THIRD TWIST (our proposal) - carrying capacity K   (carry_capacity=K, None = off)
    STATE = (row, col, delivered_mask, fuel, load), load = parcels on board (0..K)
    * start loaded with min(K, parcels left); entering a stop delivers only if load > 0
    * entering the depot reloads: load = min(K, parcels left)  (and refuels)
"""
import copy

import numpy as np

from config import STAMP, BLOCKED
from common import update_summary, banner
from instance import load_instance, terrain_cost_array, cost_map_vectorised
from twists import load_twists, tunnel_partner

MOVES = (("N", -1, 0), ("S", 1, 0), ("W", 0, -1), ("E", 0, 1))


class DeliveryProblem:
    def __init__(self, info, grid, tw, carry_capacity=None):
        self.info, self.tw, self.K = info, tw, carry_capacity
        self.grid = grid
        self.n_rows, self.n_cols = grid.shape
        self.cost_map = cost_map_vectorised(grid, terrain_cost_array(info))
        self.depot = tuple(info["start"])
        self.stops = [tuple(s) for s in info["delivery_stops"]]
        self.stop_bit = {s: 1 << i for i, s in enumerate(self.stops)}
        self.all_delivered = (1 << len(self.stops)) - 1
        self.capacity = int(tw["fuel_capacity"])
        self.stations = [tuple(s) for s in tw["charging_stations"]]
        self.refuel_cells = {self.depot, *self.stations}
        self.tunnel_cost = float(tw["tunnel_cost"])
        self.partner = tunnel_partner(tw)
        self.min_step_cost = float(self.cost_map[np.isfinite(self.cost_map)].min())
        self.init_pos, self.init_mask = self.depot, 0      # changed only by with_start()

        # Pre-computed action table: cell -> [(action, next cell, step cost)].
        # The map never changes, so successors() only has to apply the twist rules.
        self.actions_from = {}
        for r, c in np.argwhere(grid != BLOCKED):
            r, c = int(r), int(c)                               # plain ints, not np.int64
            acts = []
            for name, dr, dc in MOVES:
                nr, nc = r + dr, c + dc
                if 0 <= nr < self.n_rows and 0 <= nc < self.n_cols and grid[nr, nc] != BLOCKED:
                    acts.append((name, (nr, nc), float(self.cost_map[nr, nc])))
            if (r, c) in self.partner:
                acts.append(("TELEPORT", self.partner[(r, c)], self.tunnel_cost))
            self.actions_from[(r, c)] = acts

    # ---------------------------------------------------- what every search algorithm uses
    def initial_state(self):
        r, c = self.init_pos
        mask = self.init_mask | self.stop_bit.get(self.init_pos, 0)
        if self.K is None:
            return (r, c, mask, self.capacity)
        return (r, c, mask, self.capacity, min(self.K, self.remaining(mask)))

    def is_goal(self, state):
        return state[2] == self.all_delivered

    def successors(self, state):
        """List of (action, next_state, step_cost)."""
        r, c, mask, fuel = state[0], state[1], state[2], state[3]
        if fuel == 0:
            return []                                           # stranded
        out = []
        if self.K is None:
            for action, cell, cost in self.actions_from[(r, c)]:
                f = self.capacity if cell in self.refuel_cells else fuel - 1
                out.append((action, (cell[0], cell[1], mask | self.stop_bit.get(cell, 0), f), cost))
            return out
        load = state[4]
        for action, cell, cost in self.actions_from[(r, c)]:
            f = self.capacity if cell in self.refuel_cells else fuel - 1
            m, l = mask, load
            bit = self.stop_bit.get(cell, 0)
            if bit and not m & bit and l > 0:                   # deliver only with a parcel aboard
                m |= bit
                l -= 1
            if cell == self.depot:                              # reload at the depot
                l = min(self.K, self.remaining(m))
            out.append((action, (cell[0], cell[1], m, f, l), cost))
        return out

    # ---------------------------------------------------- helpers
    def remaining(self, mask):
        return (self.all_delivered & ~mask).bit_count()

    def with_start(self, cell, delivered_mask):
        """Copy of this problem starting at `cell` with `delivered_mask` already delivered
        (same city and rules; used for the short tasks of Part B5)."""
        p = copy.copy(self)
        p.init_pos, p.init_mask = tuple(cell), delivered_mask
        return p

    def replay(self, actions):
        """Re-run a plan from the initial state; returns (final state, total cost)."""
        s, total = self.initial_state(), 0.0
        for a in actions:
            s, cost = next((s2, c) for act, s2, c in self.successors(s) if act == a)
            total += cost
        return s, total

    def verify(self, res):
        """Independent check of a SearchResult: replay its actions from the initial state and
        confirm it ends in a goal state with exactly the reported cost. Raises if not."""
        if not res.found:
            return
        final, cost = self.replay(res.actions)
        if not self.is_goal(final) or abs(cost - res.cost) > 1e-6:
            raise AssertionError(f"{res.algorithm}: plan check failed (goal={self.is_goal(final)}, "
                                 f"replayed cost {cost} vs reported {res.cost})")

    def state_space_size(self):
        free = len(self.actions_from)
        parts = [free, 2 ** len(self.stops), self.capacity + 1]
        if self.K is not None:
            parts.append(self.K + 1)
        return parts, int(np.prod(parts, dtype=np.int64))


def load_problem(carry_capacity=None, info=None, grid=None, tw=None):
    if info is None:
        info, grid = load_instance()
    return DeliveryProblem(info, grid, tw or load_twists(), carry_capacity)


def main():
    banner("PART B2 - search formulation")
    p = load_problem()
    s0 = p.initial_state()
    parts, total = p.state_space_size()
    print(f"Initial state {s0}  (row, col, delivered_mask, fuel)")
    print(f"Goal: delivered_mask == {p.all_delivered} (binary {p.all_delivered:0{len(p.stops)}b})")
    print(f"State-space bound: {' x '.join(map(str, parts))} = {total:,} states")
    print("Successors of the initial state:")
    for a, s, c in p.successors(s0):
        print(f"  {a:<9} -> {s}  cost {c:.0f}")
    end = next(iter(p.partner))
    print(f"Teleport rule: on tunnel end {end} with fuel 20 ->",
          [x for x in p.successors((end[0], end[1], 0, 20)) if x[0] == "TELEPORT"])
    print(f"Empty tank rule: successors with fuel 0 -> {p.successors((s0[0], s0[1], 0, 0))}")
    p3 = load_problem(carry_capacity=3)
    parts3, total3 = p3.state_space_size()
    print(f"Third twist (K=3): initial state {p3.initial_state()}, bound "
          f"{' x '.join(map(str, parts3))} = {total3:,} states")
    update_summary({"s0": str(s0), "goal_mask": p.all_delivered, "n_masks": parts[1],
                    "n_fuel_levels": parts[2], "space": f"{total:,}", "space3": f"{total3:,}"})
    print(STAMP)


if __name__ == "__main__":
    main()
