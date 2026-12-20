# Third twist proposal: carrying capacity

Raja Muhammad Abdussamie Tahir (502890) | Arsal Zaheer (534669) | M Usman (502542) | Naveera Farhan (502364)

*Submitted for instructor approval. Instance c7ecfe06.*

**Carrying capacity with depot reloading.** The delivery vehicle can carry at most K = 3 parcels at a time. It leaves the depot loaded with min(K, parcels still undelivered). Entering a stop delivers that stop's parcel only if a parcel is on board, which reduces the load by one. Entering the depot reloads the vehicle to min(K, parcels still undelivered) and also refuels it. With six stops and K = 3, the agent must make at least one return trip to the depot, and it has to choose which three stops to serve on each trip.

The twist changes the **state space**: it adds a `load` component (0..K), so the state becomes (row, col, delivered_mask, fuel, load) and the bound grows from 3,773,184 to 15,092,736 states. It also changes the **cost function** in practice, because return trips are paid at the normal terrain costs. This makes the search a capacitated routing problem, closer to real parcel delivery, and it interacts with both assigned twists: the depot is also a refuel point, and tunnels can shorten return trips. It needs no new map data, and K can be changed live at the viva (`--carry K`).
