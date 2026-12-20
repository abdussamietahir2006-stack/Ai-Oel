| Heuristic | Edges checked | Worst h(n)-c-h(n') | Verdict | Worst edge (pos, mask) | Test time (s) |
|---|---|---|---|---|---|
| h_ours (fuel + tunnels + MST) | 1,277,299 | +0.0 | CONSISTENT |  | 2.6 |
| h_ours without fuel part | 221,320 | +0.0 | CONSISTENT |  | 0.4 |
| h_ours without MST part | 1,277,299 | +0.0 | CONSISTENT |  | 2.5 |
| h_ours without tunnel awareness | 1,277,299 | +243.0 | NOT consistent | (36, 38, 31) --TELEPORT--> (14, 5, 31) | 2.6 |
| baseline h_manhattan (tunnel-safe) | 221,824 | +0.0 | CONSISTENT |  | 0.4 |
| baseline h_farthest (tunnel-safe) | 221,824 | +0.0 | CONSISTENT |  | 0.5 |
| textbook c_min x Manhattan (no tunnels) | 221,824 | +206.0 | NOT consistent | (36, 38, 31) --TELEPORT--> (14, 5, 31) | 0.9 |
