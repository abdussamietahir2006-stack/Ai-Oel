"""Figures: the city map and route panels (Part C3). Every figure carries the group stamp.

networkx is NOT used (it is allowed for drawing only, but matplotlib is enough).
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
import numpy as np

from config import FIGURES, STAMP
from common import stamp_figure

# terrain colours: blocked, road, grass, mud, ford
TERRAIN_CMAP = ListedColormap(["#2b2b2b", "#e8e4da", "#b9dc9b", "#c9a77c", "#9cc8e8"])
TUNNEL_COLOURS = ["#8e44ad", "#d35400", "#16a085", "#c0392b"]


def draw_city(ax, p, title=None, show_labels=True):
    """Terrain, depot, numbered stops, charging stations and tunnel pairs of problem `p`."""
    ax.imshow(p.grid + 1, cmap=TERRAIN_CMAP, vmin=0, vmax=4, interpolation="nearest")
    for k, (a, b) in enumerate(p.tw["tunnels"]):
        col = TUNNEL_COLOURS[k % len(TUNNEL_COLOURS)]
        ax.plot([a[1], b[1]], [a[0], b[0]], ls=":", lw=0.8, color=col, alpha=0.6)
        ax.scatter([a[1], b[1]], [a[0], b[0]], marker="D", s=34, color=col, edgecolor="white",
                   linewidth=0.6, zorder=4)
    st = np.array(p.stations)
    ax.scatter(st[:, 1], st[:, 0], marker="^", s=60, color="#f1c40f", edgecolor="black",
               linewidth=0.7, zorder=5)
    ax.scatter([p.depot[1]], [p.depot[0]], marker="*", s=200, color="#e74c3c", edgecolor="black",
               linewidth=0.7, zorder=6)
    for i, s in enumerate(p.stops):
        ax.scatter([s[1]], [s[0]], marker="o", s=110, color="#2980b9", edgecolor="white", zorder=6)
        if show_labels:
            ax.text(s[1], s[0], str(i), ha="center", va="center", color="white", fontsize=7,
                    fontweight="bold", zorder=7)
    ax.set_xticks([])
    ax.set_yticks([])
    if title:
        ax.set_title(title, fontsize=9)


def legend_handles(cost):
    h = [Line2D([], [], marker="s", ls="", color=c, markersize=8, label=f"{n} ({cost[n]})")
         for n, c in zip(["road", "grass", "mud", "ford"], TERRAIN_CMAP.colors[1:])]
    h += [Line2D([], [], marker="s", ls="", color=TERRAIN_CMAP.colors[0], markersize=8, label="blocked"),
          Line2D([], [], marker="*", ls="", color="#e74c3c", markersize=12, label="depot"),
          Line2D([], [], marker="o", ls="", color="#2980b9", markersize=8, label="stop"),
          Line2D([], [], marker="^", ls="", color="#f1c40f", markeredgecolor="black", markersize=8,
                 label="charging station"),
          Line2D([], [], marker="D", ls=":", color="#8e44ad", markersize=6, label="tunnel pair")]
    return h


def save_city_map(p, name):
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    draw_city(ax, p, f"Instance {p.info['instance_id']}: {p.n_rows}x{p.n_cols} grid, "
                     f"{len(p.stops)} stops, fuel {p.capacity}, tunnel cost {p.tunnel_cost:.0f}")
    ax.legend(handles=legend_handles(p.info["terrain_cost"]), loc="upper left",
              bbox_to_anchor=(1.01, 1), fontsize=8, frameon=False)
    stamp_figure(fig)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    path = FIGURES / name
    fig.savefig(path, dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)
    return path


def draw_route(ax, p, res, colour="#c0392b"):
    """Draw a plan: walking segments as a line, teleports dotted, refuel stops as triangles."""
    xs, ys = [res.states[0][1]], [res.states[0][0]]
    for prev, a, s in zip(res.states, res.actions, res.states[1:]):
        if a == "TELEPORT":
            ax.plot(xs, ys, color=colour, lw=1.8, alpha=0.9, zorder=8)
            ax.plot([prev[1], s[1]], [prev[0], s[0]], color=colour, lw=1.2, ls="--", zorder=8)
            xs, ys = [], []
        xs.append(s[1])
        ys.append(s[0])
    ax.plot(xs, ys, color=colour, lw=1.8, alpha=0.9, zorder=8)
    refuels = [s for prev, s in zip(res.states, res.states[1:])
               if (s[0], s[1]) in p.refuel_cells and s[3] == p.capacity and (s[0], s[1]) != (prev[0], prev[1])]
    if refuels:
        ax.scatter([s[1] for s in refuels], [s[0] for s in refuels], s=90, facecolor="none",
                   edgecolor="black", linewidth=1.4, zorder=9)


def plot_routes(p, results, name, suptitle):
    """Side-by-side panels, one per SearchResult."""
    n = len(results)
    fig, axes = plt.subplots(1, n, figsize=(4.0 * n, 4.6))
    axes = np.atleast_1d(axes)
    colours = ["#c0392b", "#1f618d", "#7d3c98", "#117a65"]
    for ax, res, col in zip(axes, results, colours):
        draw_city(ax, p)
        if res.found:
            draw_route(ax, p, res, col)
            n_tel = res.actions.count("TELEPORT")
            ax.set_title(f"{res.algorithm}\ncost {res.cost:.0f}, {res.n_actions} actions, "
                         f"{res.expanded:,} expanded, {n_tel} teleports", fontsize=8)
        else:
            ax.set_title(f"{res.algorithm}\nno plan ({res.note})", fontsize=8)
    fig.suptitle(suptitle + "  (black circles = refuel)", fontsize=10)
    stamp_figure(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    path = FIGURES / name
    fig.savefig(path, dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)
    return path


def bar_chart(ax, labels, means, errs, ylabel, log=False, colours=None):
    x = np.arange(len(labels))
    ax.bar(x, means, yerr=errs, capsize=3, color=colours or "#5d6d7e", edgecolor="black", linewidth=0.5)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=35, ha="right", fontsize=7)
    ax.set_ylabel(ylabel, fontsize=8)
    ax.tick_params(axis="y", labelsize=7)
    if log:
        ax.set_yscale("log")
    ax.grid(axis="y", alpha=0.3)


def save(fig, name, title=None):
    if title:
        fig.suptitle(title, fontsize=10)
    stamp_figure(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 0.95 if title else 1))
    path = FIGURES / name
    fig.savefig(path, dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)
    return path


if __name__ == "__main__":
    from problem import load_problem
    print(STAMP)
    print("saved", save_city_map(load_problem(), "city_map.png"))
    print(STAMP)
