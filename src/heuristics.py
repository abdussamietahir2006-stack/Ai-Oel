r"""Part B3: our own heuristic, the baselines, and automatic consistency / admissibility tests.

NOTATION   s = (pos, mask, fuel[, load]),  U = undelivered stops of mask,  R = refuel cells
           (depot + charging stations).  d(x, y) = exact cheapest cost from x to y on the
           RELAXED map: real terrain costs and real tunnels, but no fuel limit (and no capacity).
           m(x, y) = fewest ACTIONS from x to y (BFS, tunnels included) = fuel needed.
           MST(U) = minimum spanning tree of U with edge weight w(i, j) = min(d(i,j), d(j,i)).

OUR HEURISTIC  "Fuel-aware, Tunnel-aware Nearest + MST"   h_ours = max(B, F)
   B(s) = min_{j in U} d(pos, j) + MST(U)                                   (route part)
   F(s) = min_{f in R} [ d(pos, f) + min_{j in U} d(f, j) ] + MST(U)   if fuel < min_{j in U} m(pos, j)
        = 0                                                             otherwise   (fuel part)
   With the third twist (carrying capacity) a third part is added (see h_cap below).
   Every d and m is precomputed once by backward Dijkstra / BFS, and B and F are stored per
   mask as arrays over the grid, so h costs two list look-ups during search.

ADMISSIBLE (never overestimates)
   B: any plan visits U in some order u1..uk. Dropping the fuel limit can only make it cheaper, so
      cost >= d(pos,u1) + d(u1,u2) + ... >= min_j d(pos,j) + (Hamiltonian path over U)
           >= min_j d(pos,j) + MST(U)          (a Hamiltonian path is a spanning tree).
   F: if fuel < m(pos, j) for every j in U, no stop can be reached on the fuel left, so the plan
      must first ENTER some refuel cell f. It costs >= d(pos,f) to get there, and from f the plan
      still visits all of U, which by the B argument costs >= min_j d(f,j) + MST(U).
   The max of two admissible heuristics is admissible.

CONSISTENT  h(n) <= c(n,n') + h(n')   (and h(goal) = 0, so consistency also implies admissibility)
   B, step without delivery: d(n,j) <= c + d(n',j) (triangle inequality of exact distances).
   B, step that delivers stop k (n' = k): B(n) <= d(n,k) + MST(U) <= c + MST(U) and
      MST(U) <= MST(U\k) + min_j w(k,j) <= MST(U\k) + min_j d(k,j) = B(n').
   F, n' not a refuel cell: fuel' = fuel - 1 and m(n,j) <= 1 + m(n',j), so if F is active at n
      it is active at n' too, and d(n,f) <= c + d(n',f) gives F(n) <= c + F(n').
   F, n' is a refuel cell f*: F(n) <= d(n,f*) + min_j d(f*,j) + MST(U) <= c + B(n').
      (No step delivers while F is active: that would need m = 1 > fuel, i.e. fuel 0.)
   max(h1, h2) of consistent heuristics is consistent.
   consistency_test() checks this on EVERY cell x mask x action of the city, and on every fuel
   level that can change the result (h depends on fuel only through "fuel < M(pos)"), so it is
   an exhaustive machine check of the proof on our instance.

WHY IT DIFFERS FROM THE TEXTBOOK
   Textbook grid heuristics (Manhattan, Euclidean) look at one target and ignore terrain,
   tunnels and fuel. Ours uses exact terrain + tunnel distances, a spanning-tree bound over ALL
   remaining stops, and a fuel-feasibility bound that charges the detour to a charging station
   when the tank cannot reach any stop. Plain Manhattan is not even admissible here (tunnels).

BASELINES (made tunnel-safe so they stay admissible; T(x,y) = cheapest-terrain x Manhattan,
           allowing any chain of tunnels)
   h_manhattan : T(pos, nearest undelivered stop)     h_farthest : T(pos, farthest undelivered stop)
   h_manhattan_plain : textbook c_min x Manhattan, NO tunnels (shown to be inconsistent)
THIRD TWIST  h_cap: if load == 0 and parcels remain, the vehicle must enter the depot first:
   C(s) = d(pos, depot) + min_{j in U} d(depot, j) + MST(U).  h = max(B, F, C).
   Admissible by the same argument as F (depot instead of a refuel cell). Consistent: while
   load stays 0 the triangle inequality holds; entering the depot gives C(n) <= c + B(n');
   delivering the last parcel on board at k gives C(n') = d(k,depot) + min_j d(depot,j) + MST(U\k)
   >= min_j d(k,j) + MST(U\k) and B(n) <= c + that (as for B). The test checks every load.
"""
import heapq
from collections import deque

import numpy as np

from config import STAMP, BLOCKED

MOVES = ((1, 0), (-1, 0), (0, 1), (0, -1))
INF = float("inf")


class Heuristics:
    def __init__(self, problem, use_mst=True, use_fuel=True, use_tunnels=True, use_cap=None):
        """Switches are for the ablation study (Part C4):
        use_mst=False      -> B is only the nearest-stop distance
        use_fuel=False     -> no F part
        use_tunnels=False  -> distances ignore teleports (h can then OVERESTIMATE)
        use_cap            -> C part for the third twist (default: on if the problem has K)."""
        self.p = p = problem
        self.use_mst, self.use_fuel, self.use_tunnels = use_mst, use_fuel, use_tunnels
        self.use_cap = (p.K is not None) if use_cap is None else use_cap
        self.k = len(p.stops)
        partner = p.partner if use_tunnels else {}

        # exact relaxed distances TO each stop / refuel cell, and fewest actions to each stop
        self.d_to = [self._backward_dijkstra(s, partner) for s in p.stops]
        self.m_to = [self._bfs_moves(s, partner) for s in p.stops]
        self.refuel = sorted(p.refuel_cells)
        self.d_refuel = [self._backward_dijkstra(f, partner) for f in self.refuel]
        self.d_depot = self._backward_dijkstra(p.depot, partner)
        self.D = np.array([[self.d_to[j][p.stops[i]] for j in range(self.k)] for i in range(self.k)])

        self._mst, self._B, self._F, self._M, self._C = {}, {}, {}, {}, {}
        self._lb, self._near, self._far, self._plain = None, {}, {}, {}
        self.precompute()

    def precompute(self):
        """Build every per-mask table BEFORE any search, so the memory and time measured during
        a search belong to the search alone (the tables are reported separately)."""
        for mask in range(self.p.all_delivered + 1):
            self._tables(mask)
            for cache, kind in ((self._near, "near"), (self._far, "far"), (self._plain, "plain")):
                self._baseline_table(mask, cache, kind)

    # ------------------------------------------------------------------ pre-processing
    def _backward_dijkstra(self, target, partner):
        """Cheapest cost from EVERY cell to `target`. Entering cell v costs cost_map[v] and a
        teleport costs tunnel_cost, so we run Dijkstra backwards from the target."""
        p = self.p
        dist = np.full(p.grid.shape, INF)
        dist[target] = 0.0
        heap = [(0.0, target)]
        while heap:
            d, v = heapq.heappop(heap)
            if d > dist[v]:
                continue
            enter_v = p.cost_map[v]
            for dr, dc in MOVES:
                u = (v[0] + dr, v[1] + dc)
                if 0 <= u[0] < p.n_rows and 0 <= u[1] < p.n_cols and p.grid[u] != BLOCKED \
                        and d + enter_v < dist[u]:
                    dist[u] = d + enter_v
                    heapq.heappush(heap, (dist[u], u))
            if v in partner:                     # someone at partner[v] teleports into v
                u = partner[v]
                if d + p.tunnel_cost < dist[u]:
                    dist[u] = d + p.tunnel_cost
                    heapq.heappush(heap, (dist[u], u))
        return dist

    def _bfs_moves(self, target, partner):
        """Fewest actions from every cell to `target` (moves are symmetric, tunnels both ways)."""
        p = self.p
        dist = np.full(p.grid.shape, INF)
        dist[target] = 0
        q = deque([target])
        while q:
            v = q.popleft()
            nbrs = [(v[0] + dr, v[1] + dc) for dr, dc in MOVES]
            if v in partner:
                nbrs.append(partner[v])
            for u in nbrs:
                if 0 <= u[0] < p.n_rows and 0 <= u[1] < p.n_cols and p.grid[u] != BLOCKED \
                        and dist[u] == INF:
                    dist[u] = dist[v] + 1
                    q.append(u)
        return dist

    def left(self, mask):
        return [i for i in range(self.k) if not mask >> i & 1]

    def mst(self, mask):
        """MST weight over the undelivered stops (Prim), cached per mask."""
        if mask not in self._mst:
            left, total = self.left(mask), 0.0
            if len(left) > 1:
                tree, rest = {left[0]}, set(left[1:])
                while rest:
                    w, j = min((min(self.D[a, b], self.D[b, a]), b) for a in tree for b in rest)
                    total += w
                    tree.add(j)
                    rest.remove(j)
            self._mst[mask] = total
        return self._mst[mask]

    # Per-mask tables (nested Python lists: list[r][c] is faster than numpy scalar indexing)
    def _tables(self, mask):
        if mask not in self._B:
            left = self.left(mask)
            if not left:
                zero = np.zeros(self.p.grid.shape)
                self._B[mask] = self._F[mask] = self._C[mask] = zero.tolist()
                self._M[mask] = np.full(self.p.grid.shape, INF).tolist()
                return
            tree = self.mst(mask) if self.use_mst else 0.0
            B = np.min([self.d_to[i] for i in left], axis=0) + tree
            M = np.min([self.m_to[i] for i in left], axis=0)
            exit_cost = [min(self.d_to[i][f] for i in left) for f in self.refuel]
            F = np.min([self.d_refuel[k] + exit_cost[k] for k in range(len(self.refuel))], axis=0) + tree
            C = self.d_depot + min(self.d_to[i][self.p.depot] for i in left) + tree
            self._B[mask], self._F[mask] = B.tolist(), F.tolist()
            self._M[mask], self._C[mask] = M.tolist(), C.tolist()

    # ------------------------------------------------------------------ OUR heuristic
    def h_ours(self, s):
        mask = s[2]
        if mask not in self._B:
            self._tables(mask)
        r, c = s[0], s[1]
        h = self._B[mask][r][c]
        if self.use_fuel and s[3] < self._M[mask][r][c]:
            f = self._F[mask][r][c]
            if f > h:
                h = f
        if self.use_cap and len(s) > 4 and s[4] == 0 and mask != self.p.all_delivered:
            cv = self._C[mask][r][c]
            if cv > h:
                h = cv
        return h

    def fuel_threshold(self, s):
        """M(pos, mask): F is active when fuel < this (used by the consistency test)."""
        if s[2] not in self._B:
            self._tables(s[2])
        return self._M[s[2]][s[0]][s[1]]

    # ------------------------------------------------------------------ baselines
    def _tunnel_lb_maps(self):
        """For each stop: tunnel-aware lower bound from every cell = c_min x Manhattan, where any
        chain of tunnels may be used (Floyd-Warshall over the tunnel ends)."""
        p, c_min = self.p, self.p.min_step_cost
        R, Cc = np.indices(p.grid.shape)
        ends = list(p.partner)
        man = lambda a, b: c_min * (abs(a[0] - b[0]) + abs(a[1] - b[1]))
        T = {(x, y): man(x, y) for x in ends for y in ends}
        for x, y in p.partner.items():
            T[(x, y)] = min(T[(x, y)], p.tunnel_cost)
        for k in ends:
            for x in ends:
                for y in ends:
                    T[(x, y)] = min(T[(x, y)], T[(x, k)] + T[(k, y)])
        maps = []
        for b in p.stops:
            best = c_min * (np.abs(R - b[0]) + np.abs(Cc - b[1]))
            for x in ends:
                tail = min(T[(x, y)] + man(y, b) for y in ends)
                best = np.minimum(best, c_min * (np.abs(R - x[0]) + np.abs(Cc - x[1])) + tail)
            maps.append(best)
        plain = [c_min * (np.abs(R - b[0]) + np.abs(Cc - b[1])) for b in p.stops]
        return maps, plain

    def _baseline(self, s, cache, kind):
        mask = s[2]
        if mask not in cache:
            self._baseline_table(mask, cache, kind)
        return cache[mask][s[0]][s[1]]

    def _baseline_table(self, mask, cache, kind):
        if mask not in cache:
            if self._lb is None:
                self._lb, self._lb_plain = self._tunnel_lb_maps()
            left = self.left(mask)
            src = self._lb_plain if kind == "plain" else self._lb
            if not left:
                cache[mask] = np.zeros(self.p.grid.shape).tolist()
            elif kind == "far":
                cache[mask] = np.max([src[i] for i in left], axis=0).tolist()
            else:
                cache[mask] = np.min([src[i] for i in left], axis=0).tolist()

    def h_manhattan(self, s):            # baseline 1 (tunnel-safe)
        return self._baseline(s, self._near, "near")

    def h_farthest(self, s):             # baseline 2 (tunnel-safe)
        return self._baseline(s, self._far, "far")

    def h_manhattan_plain(self, s):      # textbook version, ignores tunnels -> inconsistent
        return self._baseline(s, self._plain, "plain")

    def h_zero(self, s):
        return 0.0

    # ------------------------------------------------------------------ tests
    def consistency_test(self, h, fuel_dependent=True):
        """Check h(n) <= c(n,n') + h(n') on EVERY free cell x mask (x load) x action.
        h depends on fuel only through 'fuel < M(n)', so fuel is tested at every value where
        h(n) or h(n') can change: 1, M(n)-1, M(n), M(n'), M(n')+1 and the full tank.
        Returns (edges checked, worst h(n) - c - h(n'), the worst edge)."""
        p, cap = self.p, self.p.capacity
        checks, worst, worst_edge = 0, -INF, None
        loads = [None] if p.K is None else list(range(p.K + 1))
        for mask in range(p.all_delivered + 1):
            for (r, c) in p.actions_from:
                for load in loads:
                    base = (r, c, mask)
                    fuels = {1}
                    if fuel_dependent:
                        fuels |= {cap}
                        probe = base + (1,) + (() if load is None else (load,))
                        M = self.fuel_threshold(probe)
                        cand = [M - 1, M]
                        for _, s2, _ in p.successors(probe):
                            m2 = self.fuel_threshold(s2)
                            cand += [m2, m2 + 1]
                        fuels |= {int(f) for f in cand if f < INF and 1 <= f <= cap}
                    for fuel in fuels:
                        s = base + (fuel,) + (() if load is None else (load,))
                        hs = h(s)
                        if hs == INF:
                            continue                 # cell cut off from a stop: dead state
                        for a, s2, cost in p.successors(s):
                            checks += 1
                            gap = hs - (cost + h(s2))
                            if gap > worst:
                                worst, worst_edge = gap, (s, a, s2)
        return checks, worst, worst_edge

    def admissibility_on_plan(self, h, plan_states, plan_cost):
        """Along an OPTIMAL plan: max over its states of h(s) - (true remaining cost)."""
        remaining, worst = plan_cost, -INF
        for i, s in enumerate(plan_states):
            worst = max(worst, h(s) - remaining)
            if i + 1 < len(plan_states):
                remaining -= next(c for _, s2, c in self.p.successors(s) if s2 == plan_states[i + 1])
        return worst


def all_heuristics(problem):
    """Name -> function, for the comparison tables (our heuristic first)."""
    H = Heuristics(problem)
    return H, {"h_ours": H.h_ours, "h_manhattan": H.h_manhattan, "h_farthest": H.h_farthest}


if __name__ == "__main__":
    from problem import load_problem
    print(STAMP)
    p = load_problem()
    H = Heuristics(p)
    s0 = p.initial_state()
    print(f"h at the start: ours={H.h_ours(s0):.0f}, manhattan={H.h_manhattan(s0):.0f}, "
          f"farthest={H.h_farthest(s0):.0f}, plain={H.h_manhattan_plain(s0):.0f}")
    print(STAMP)
