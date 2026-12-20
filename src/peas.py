"""Part A2 + A3 (+ the agent type of A4): PEAS description and environment classification.

The text is filled with the real numbers of our instance, so a live change at the viva
(for example another fuel capacity) shows up in these tables as well.
"""
from config import STAMP, CARRY_CAPACITY
from common import save_table, banner
from problem import load_problem


def peas_rows(p):
    ids = p.info["instance_id"]
    return [
        ("Performance", f"Deliver all {len(p.stops)} parcels at minimum total path cost (terrain + teleport "
                        f"costs); never run out of fuel; plan quickly with few nodes and little memory"),
        ("Environment", f"Instance {ids}: {p.n_rows}x{p.n_cols} grid of road/grass/mud/ford/blocked cells "
                        f"(costs {p.info['terrain_cost']}), depot {p.depot}, {len(p.stops)} stops, "
                        f"{len(p.stations)} charging stations (twist 1), {len(p.tw['tunnels'])} tunnel pairs "
                        f"(twist 2, cost {p.tunnel_cost:.0f})"),
        ("Actuators", "Move N/S/W/E; TELEPORT on a tunnel end; drop parcel on entering a stop; "
                      "refuel on entering a station or the depot"),
        ("Sensors", f"GPS position; fuel gauge (0-{p.capacity}); city map with terrain, stations and tunnels; "
                    f"list of delivered parcels"),
    ]


ENVIRONMENT = [
    ("Observable", "Fully", "The map, the agent's position, its fuel and the delivered set are all known "
                            "(no fog twist), so the state is visible."),
    ("Deterministic", "Deterministic", "Each action has one outcome: no slip and no wind in the OEL task "
                                       "(slip is only used in the semester project)."),
    ("Episodic", "Sequential", "Fuel spent now limits later moves, and the delivery order decides "
                               "the cost of everything after it."),
    ("Static", "Static", "Nothing changes while the agent plans: no traffic, no rival in the OEL task."),
    ("Discrete", "Discrete", "Finite cells, integer fuel levels, five actions, integer costs."),
    ("Agents", "Single", "Only our vehicle acts. The rival 'chaser' is for the semester project only."),
    ("Known", "Known", "The cost and twist rules are given, so the agent can predict every outcome."),
]

AGENT_TYPE = [
    ("Simple reflex", "No", "Acts on the current percept only; it cannot remember which detour it tried, "
                            "so it loops at walls (see reflex_agent.py) and cannot plan refuelling."),
    ("Model-based reflex", "Not enough", "Tracks state (position, fuel, delivered set) but still uses "
                                         "fixed rules, with no look-ahead for the cheapest order."),
    ("Goal-based", "Yes (core)", "Searches for an action sequence that reaches the goal 'all delivered' "
                                 "while respecting fuel."),
    ("Utility-based", "Yes (our choice)", "Among all goal plans it prefers the one with least cost "
                                          "(UCS/A*): utility = - path cost, with fuel as a hard constraint."),
]


def main():
    banner("PART A2/A3 - PEAS, environment classification and agent type")
    p = load_problem()
    print(save_table("A2_peas", ["PEAS", "Description"], peas_rows(p), "TABLE A2 - PEAS description"))
    print(save_table("A3_environment", ["Property", "Our task", "Justification"], ENVIRONMENT,
                     "TABLE A3 - task-environment classification"))
    print(save_table("A4_agent_type", ["Agent type", "Fits?", "Reason"], AGENT_TYPE,
                     "TABLE A4 - which agent type fits"))
    print(f"Third twist (proposal): carrying capacity K={CARRY_CAPACITY}; adds 'load' to the state and "
          f"keeps the environment fully observable, deterministic, static and single-agent.")
    print(STAMP)


if __name__ == "__main__":
    main()
