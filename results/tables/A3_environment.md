| Property | Our task | Justification |
|---|---|---|
| Observable | Fully | The map, the agent's position, its fuel and the delivered set are all known (no fog twist), so the state is visible. |
| Deterministic | Deterministic | Each action has one outcome: no slip and no wind in the OEL task (slip is only used in the semester project). |
| Episodic | Sequential | Fuel spent now limits later moves, and the delivery order decides the cost of everything after it. |
| Static | Static | Nothing changes while the agent plans: no traffic, no rival in the OEL task. |
| Discrete | Discrete | Finite cells, integer fuel levels, five actions, integer costs. |
| Agents | Single | Only our vehicle acts. The rival 'chaser' is for the semester project only. |
| Known | Known | The cost and twist rules are given, so the agent can predict every outcome. |
