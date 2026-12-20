"""Part B1: BFS, UCS, DLS, IDS, Greedy best-first and A*, written from scratch.

Only `collections.deque` and `heapq` are used - no search library.
Every algorithm works on any object with initial_state(), is_goal(s) and successors(s)
(successors returns (action, next_state, step_cost) triples), and returns a SearchResult.

Measured for every run
    expanded    nodes whose successors were generated
    generated   successor states produced
    max_stored  most nodes held in memory at once (frontier + reached table; for DLS/IDS the
                successor lists of the current path)  -> the "memory limit" of Part B5
    runtime_s   wall-clock time (perf_counter)
    peak_kb     peak Python memory allocated during the search (tracemalloc), if tracked
Limits (optional)
    node_limit  stop after this many expansions  (a time budget)
    mem_limit   stop once max_stored exceeds this (a memory budget)

Design choices
    BFS     graph search, goal test when a node is GENERATED (finds the fewest-ACTIONS plan)
    UCS/A*  goal test when a node is POPPED (needed for cost-optimality); a `best g` table with
            lazy deletion - a state is pushed again if a cheaper path to it is found, so A* stays
            correct even with an inconsistent (e.g. weighted) heuristic
    A* ties on f are broken toward the larger g (deeper node), which saves expansions
    Greedy  orders by h only, graph search, never re-opens a state
    DLS     depth-first with an explicit stack (no recursion limit), checks cycles on the
            current path only, so its memory is O(b * depth)
    IDS     DLS with limit 0, 1, 2, ... until a plan is found (fewest actions, not cheapest)
"""
import heapq
import time
import tracemalloc
from collections import deque
from dataclasses import dataclass, field


@dataclass
class SearchResult:
    algorithm: str
    found: bool = False
    cost: float = float("nan")
    actions: list = field(default_factory=list)
    states: list = field(default_factory=list)
    expanded: int = 0
    generated: int = 0
    max_stored: int = 0
    runtime_s: float = 0.0
    peak_kb: float = float("nan")
    note: str = ""

    @property
    def n_actions(self):
        return len(self.actions)

    def row(self):
        cost = f"{self.cost:,.0f}" if self.found else "-"
        mem = f"{self.peak_kb:,.0f}" if self.peak_kb == self.peak_kb else "-"
        return (f"{self.algorithm:<28}{cost:>8}{self.n_actions if self.found else '-':>8}"
                f"{self.expanded:>12,}{self.max_stored:>12,}{self.runtime_s:>10.3f}{mem:>11}  {self.note}")


HEADER = (f"{'Algorithm':<28}{'Cost':>8}{'Actions':>8}{'Expanded':>12}{'Max stored':>12}"
          f"{'Time (s)':>10}{'Peak KB':>11}")


class _Stop(Exception):
    """Raised inside a search when a node or memory limit is hit."""


# --------------------------------------------------------------------------- helpers
def _plan(parent, goal):
    """Follow parent pointers back from `goal`: returns (states, actions, cost)."""
    states, actions, cost, s = [goal], [], 0.0, goal
    while parent[s] is not None:
        prev, a, c = parent[s]
        states.append(prev)
        actions.append(a)
        cost += c
        s = prev
    return states[::-1], actions[::-1], cost


def run(search_fn, problem, *args, track_memory=True, **kw):
    """Run one search, timing it and (optionally) measuring peak memory with tracemalloc."""
    started_here = track_memory and not tracemalloc.is_tracing()
    if started_here:
        tracemalloc.start()
    if track_memory:
        tracemalloc.reset_peak()
        base = tracemalloc.get_traced_memory()[0]
    t0 = time.perf_counter()
    res = search_fn(problem, *args, **kw)
    res.runtime_s = time.perf_counter() - t0
    if track_memory:
        res.peak_kb = (tracemalloc.get_traced_memory()[1] - base) / 1024
        if started_here:
            tracemalloc.stop()
    return res


# --------------------------------------------------------------------------- BFS
def _bfs(problem, node_limit=None, mem_limit=None):
    res = SearchResult("BFS")
    s0 = problem.initial_state()
    parent = {s0: None}
    if problem.is_goal(s0):
        res.found, res.states, res.actions, res.cost = True, [s0], [], 0.0
        return res
    frontier = deque([s0])
    try:
        while frontier:
            s = frontier.popleft()
            res.expanded += 1
            if node_limit and res.expanded > node_limit:
                raise _Stop("node limit")
            for a, s2, c in problem.successors(s):
                res.generated += 1
                if s2 not in parent:                    # not reached before
                    parent[s2] = (s, a, c)
                    if problem.is_goal(s2):             # early goal test
                        res.found = True
                        res.states, res.actions, res.cost = _plan(parent, s2)
                        res.max_stored = max(res.max_stored, len(frontier) + len(parent))
                        return res
                    frontier.append(s2)
            res.max_stored = max(res.max_stored, len(frontier) + len(parent))
            if mem_limit and res.max_stored > mem_limit:
                raise _Stop("memory limit")
        res.note = "no solution"
    except _Stop as e:
        res.note = f"stopped: {e}"
    return res


# --------------------------------------------------------------------------- UCS / A*
def _best_first(problem, name, h=None, node_limit=None, mem_limit=None):
    """UCS when h is None (f = g), otherwise A* (f = g + h)."""
    res = SearchResult(name)
    hf = h or (lambda s: 0.0)
    s0 = problem.initial_state()
    g = {s0: 0.0}
    parent = {s0: None}
    tie = 0
    frontier = [(hf(s0), 0.0, tie, s0)]                  # (f, -g, insertion counter, state)
    try:
        while frontier:
            f, neg_g, _, s = heapq.heappop(frontier)
            if -neg_g > g[s]:
                continue                                 # stale entry: a cheaper path was found
            if problem.is_goal(s):
                res.found = True
                res.states, res.actions, res.cost = _plan(parent, s)
                return res
            res.expanded += 1
            if node_limit and res.expanded > node_limit:
                raise _Stop("node limit")
            gs = g[s]
            for a, s2, c in problem.successors(s):
                res.generated += 1
                g2 = gs + c
                if g2 < g.get(s2, float("inf")):
                    g[s2] = g2
                    parent[s2] = (s, a, c)
                    hv = hf(s2)
                    if hv == float("inf"):
                        continue                         # dead state (cut off from a stop)
                    tie += 1
                    # UCS: ties by insertion order; A*: ties toward the larger g
                    heapq.heappush(frontier, (g2 + hv, -g2 if h else 0.0, tie, s2))
            res.max_stored = max(res.max_stored, len(frontier) + len(g))
            if mem_limit and res.max_stored > mem_limit:
                raise _Stop("memory limit")
        res.note = "no solution"
    except _Stop as e:
        res.note = f"stopped: {e}"
    return res


def _ucs(problem, node_limit=None, mem_limit=None):
    return _best_first(problem, "UCS", None, node_limit, mem_limit)


def _astar(problem, h, name="A*", node_limit=None, mem_limit=None):
    return _best_first(problem, name, h, node_limit, mem_limit)


# --------------------------------------------------------------------------- Greedy
def _greedy(problem, h, name="Greedy", node_limit=None, mem_limit=None):
    res = SearchResult(name)
    s0 = problem.initial_state()
    parent = {s0: None}
    tie = 0
    frontier = [(h(s0), tie, s0)]
    try:
        while frontier:
            _, _, s = heapq.heappop(frontier)
            if problem.is_goal(s):
                res.found = True
                res.states, res.actions, res.cost = _plan(parent, s)
                return res
            res.expanded += 1
            if node_limit and res.expanded > node_limit:
                raise _Stop("node limit")
            for a, s2, c in problem.successors(s):
                res.generated += 1
                if s2 not in parent:
                    parent[s2] = (s, a, c)
                    hv = h(s2)
                    if hv < float("inf"):
                        tie += 1
                        heapq.heappush(frontier, (hv, tie, s2))
            res.max_stored = max(res.max_stored, len(frontier) + len(parent))
            if mem_limit and res.max_stored > mem_limit:
                raise _Stop("memory limit")
        res.note = "no solution"
    except _Stop as e:
        res.note = f"stopped: {e}"
    return res


# --------------------------------------------------------------------------- DLS / IDS
CUTOFF, FAILURE, FOUND = "cutoff", "failure", "found"


def _dls_core(problem, limit, res, node_limit):
    """Depth-limited DFS with an explicit stack. Updates `res` counters.
    Returns FOUND (res holds the plan), CUTOFF (the limit was hit somewhere) or FAILURE."""
    s0 = problem.initial_state()
    if problem.is_goal(s0):
        res.found, res.states, res.actions, res.cost = True, [s0], [], 0.0
        return FOUND
    if limit == 0:
        return CUTOFF                   # the root sits at the limit: it is not expanded
    path = [s0]                         # states on the current path
    on_path = {s0}
    steps = []                          # (action, cost) between consecutive path states
    succ = problem.successors(s0)
    res.expanded += 1
    stack = [[succ, 0]]                 # per path node: its successor list and next index
    held = len(succ) + 1
    cutoff = False
    while stack:
        top = stack[-1]
        if top[1] == len(top[0]):       # all children tried: backtrack
            stack.pop()
            held -= len(top[0]) + 1
            on_path.discard(path.pop())
            if steps:
                steps.pop()
            continue
        a, s2, c = top[0][top[1]]
        top[1] += 1
        res.generated += 1
        if s2 in on_path:
            continue                    # cycle on the current path
        if problem.is_goal(s2):
            res.found = True
            res.states = path + [s2]
            res.actions = [x for x, _ in steps] + [a]
            res.cost = sum(y for _, y in steps) + c
            return FOUND
        if len(path) == limit:          # s2 is AT the limit (depth = len(path)): do not expand it
            cutoff = True
            continue
        res.expanded += 1
        if node_limit and res.expanded > node_limit:
            raise _Stop("node limit")
        succ = problem.successors(s2)
        path.append(s2)
        on_path.add(s2)
        steps.append((a, c))
        stack.append([succ, 0])
        held += len(succ) + 1
        res.max_stored = max(res.max_stored, held)
    return CUTOFF if cutoff else FAILURE


def _dls(problem, limit, node_limit=None):
    res = SearchResult(f"DLS(L={limit})")
    try:
        out = _dls_core(problem, limit, res, node_limit)
        if out != FOUND:
            res.note = "cutoff: no plan within the depth limit" if out == CUTOFF else "no solution"
    except _Stop as e:
        res.note = f"stopped: {e}"
    return res


def _ids(problem, max_depth=1000, node_limit=None):
    res = SearchResult("IDS")
    depth = 0
    try:
        for depth in range(max_depth + 1):
            out = _dls_core(problem, depth, res, node_limit)
            if out == FOUND:
                res.note = f"found at depth {depth}"
                return res
            if out == FAILURE:
                res.note = "no solution"
                return res
        res.note = f"max depth {max_depth} reached"
    except _Stop as e:
        res.note = f"stopped: {e} while searching depth {depth}"
    res.depth_reached = depth
    return res


# --------------------------------------------------------------------------- public API
def bfs(problem, node_limit=None, mem_limit=None, track_memory=True):
    return run(_bfs, problem, node_limit, mem_limit, track_memory=track_memory)


def ucs(problem, node_limit=None, mem_limit=None, track_memory=True):
    return run(_ucs, problem, node_limit, mem_limit, track_memory=track_memory)


def astar(problem, h, name="A*", node_limit=None, mem_limit=None, track_memory=True):
    return run(_astar, problem, h, name, node_limit, mem_limit, track_memory=track_memory)


def greedy(problem, h, name="Greedy", node_limit=None, mem_limit=None, track_memory=True):
    return run(_greedy, problem, h, name, node_limit, mem_limit, track_memory=track_memory)


def dls(problem, limit, node_limit=None, track_memory=True):
    return run(_dls, problem, limit, node_limit, track_memory=track_memory)


def ids(problem, max_depth=1000, node_limit=None, track_memory=True):
    return run(_ids, problem, max_depth, node_limit, track_memory=track_memory)


def effective_branching_factor(expanded, depth):
    """b* with  expanded + 1 = 1 + b* + b*^2 + ... + b*^depth  (bisection)."""
    if depth <= 0 or expanded <= 0:
        return float("nan")
    target = expanded + 1

    def total(b):                       # 1 + b + ... + b^depth, stopping early once too big
        s, term = 0.0, 1.0
        for _ in range(depth + 1):
            s += term
            if s > target:
                break
            term *= b
        return s

    lo, hi = 1.0, max(2.0, float(expanded))
    for _ in range(100):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if total(mid) < target else (lo, mid)
    return (lo + hi) / 2
