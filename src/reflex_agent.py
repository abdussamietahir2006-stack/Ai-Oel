"""Part A4: why a simple reflex agent fails on our city.

The simple reflex agent sees only its CURRENT percept:
    * the four neighbouring cells (free or blocked)
    * the dashboard list of parcels still to deliver, with their stop coordinates
and applies one condition-action rule, with no memory and no model:
    "step to the free neighbour that most reduces the Manhattan distance to the nearest
     pending stop (ties: N, S, W, E); if none reduces it, take the first free neighbour"

Because the rule is a fixed function of the percept, the same (position, pending parcels)
always gives the same action. As soon as a pair repeats, the agent is in an endless loop.
It also never looks at its fuel gauge, so it cannot plan a refuelling detour.
"""
import matplotlib.pyplot as plt

from config import STAMP
from common import save_table, update_summary, banner
from problem import load_problem
from viz import draw_city, save

ORDER = (("N", -1, 0), ("S", 1, 0), ("W", 0, -1), ("E", 0, 1))


def reflex_action(p, pos, pending):
    """The condition-action rule. Uses only the current percept."""
    target = min(pending, key=lambda s: abs(s[0] - pos[0]) + abs(s[1] - pos[1]))
    here = abs(target[0] - pos[0]) + abs(target[1] - pos[1])
    free = [(a, (pos[0] + dr, pos[1] + dc)) for a, dr, dc in ORDER
            if (pos[0] + dr, pos[1] + dc) in p.actions_from]
    better = [(abs(target[0] - c[0]) + abs(target[1] - c[1]), a, c) for a, c in free]
    best = min(better)
    if best[0] < here:
        return best[1], best[2]
    return free[0]                                  # no improving move: first free neighbour


def run_reflex(p, max_steps=500):
    s = p.initial_state()
    pos, mask, fuel = (s[0], s[1]), s[2], s[3]
    trail, seen, cost = [pos], {}, 0.0
    for step in range(max_steps):
        pending = [st for st in p.stops if not mask & p.stop_bit[st]]
        if not pending:
            return dict(outcome="delivered everything", steps=step, trail=trail, cost=cost, mask=mask, loop=None)
        if fuel == 0:
            return dict(outcome="stranded: out of fuel", steps=step, trail=trail, cost=cost, mask=mask, loop=None)
        key = (pos, mask)
        if key in seen:                              # same percept again -> same actions forever
            return dict(outcome="stuck in an endless loop", steps=step, trail=trail, cost=cost,
                        mask=mask, loop=trail[seen[key]:])
        seen[key] = len(trail) - 1
        _, nxt = reflex_action(p, pos, pending)
        cost += p.cost_map[nxt]
        fuel = p.capacity if nxt in p.refuel_cells else fuel - 1
        mask |= p.stop_bit.get(nxt, 0)
        pos = nxt
        trail.append(pos)
    return dict(outcome="step limit", steps=max_steps, trail=trail, cost=cost, mask=mask, loop=None)


def main():
    banner("PART A4 - a simple reflex agent on our city")
    p = load_problem()
    r = run_reflex(p)
    delivered = bin(r["mask"]).count("1")
    loop = sorted(set(r["loop"] or []))
    print(f"Outcome: {r['outcome']} after {r['steps']} steps; delivered {delivered}/{len(p.stops)}; "
          f"cost so far {r['cost']:.0f}")
    if loop:
        print(f"Loop cells: {loop}")
    print(save_table("A4_reflex", ["Agent", "Outcome", "Steps", "Delivered", "Cost"],
                     [("Simple reflex", r["outcome"], r["steps"], f"{delivered}/{len(p.stops)}", f"{r['cost']:.0f}")],
                     "TABLE A4b - simple reflex agent"))

    fig, ax = plt.subplots(figsize=(5.2, 5.2))
    draw_city(ax, p)
    ys, xs = zip(*r["trail"])
    ax.plot(xs, ys, color="#c0392b", lw=2.2, zorder=8)
    if loop:
        ax.scatter([c[1] for c in loop], [c[0] for c in loop], s=120, facecolor="none",
                   edgecolor="#c0392b", linewidth=2, zorder=9)
    ax.set_title(f"Simple reflex agent: {r['outcome']}\nafter {r['steps']} steps, "
                 f"{delivered}/{len(p.stops)} delivered", fontsize=9)
    save(fig, "reflex_agent.png")
    update_summary({"reflex_outcome": r["outcome"], "reflex_steps": r["steps"],
                    "reflex_delivered": delivered, "reflex_loop": ", ".join(map(str, loop)) or "none"})
    print(STAMP)


if __name__ == "__main__":
    main()
