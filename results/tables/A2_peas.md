| PEAS | Description |
|---|---|
| Performance | Deliver all 6 parcels at minimum total path cost (terrain + teleport costs); never run out of fuel; plan quickly with few nodes and little memory |
| Environment | Instance c7ecfe06: 39x39 grid of road/grass/mud/ford/blocked cells (costs {'road': 4, 'grass': 5, 'mud': 8, 'ford': 9}), depot (38, 23), 6 stops, 4 charging stations (twist 1), 3 tunnel pairs (twist 2, cost 6) |
| Actuators | Move N/S/W/E; TELEPORT on a tunnel end; drop parcel on entering a stop; refuel on entering a station or the depot |
| Sensors | GPS position; fuel gauge (0-50); city map with terrain, stations and tunnels; list of delivered parcels |
