| Agent type | Fits? | Reason |
|---|---|---|
| Simple reflex | No | Acts on the current percept only; it cannot remember which detour it tried, so it loops at walls (see reflex_agent.py) and cannot plan refuelling. |
| Model-based reflex | Not enough | Tracks state (position, fuel, delivered set) but still uses fixed rules, with no look-ahead for the cheapest order. |
| Goal-based | Yes (core) | Searches for an action sequence that reaches the goal 'all delivered' while respecting fuel. |
| Utility-based | Yes (our choice) | Among all goal plans it prefers the one with least cost (UCS/A*): utility = - path cost, with fuel as a hard constraint. |
