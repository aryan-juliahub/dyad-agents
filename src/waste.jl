# Stub (milestone M2). Planned API; no methods yet.

"""
    Bin(id, link, capacity_kg)

Planned: a waste bin on a link, filled at a per-capita rate by the people
whose current activity is on nearby links, with a fill-level sensor.
Emits `BinEmptied`, `BinOverflow` events (subtypes of [`Event`](@ref)).
"""
function Bin end

"""
    Truck(id, vehicle, depot_link, plant_link, capacity_kg)

Planned: a waste truck agent driving through the [`QSim`](@ref) queues,
emptying bins and unloading at the treatment plant.
"""
function Truck end

"""
    dispatch!(strategy, trucks, bins, network, t)

Planned dispatch strategies: `FixedRounds` (nightly fixed tours) and
`SmartDispatch` (bins above a fill threshold, nearest-neighbour + 2-opt
capacitated VRP heuristic), re-planned every Δt.
"""
function dispatch! end
