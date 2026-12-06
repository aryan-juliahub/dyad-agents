# Stub (milestone M2). Planned API; no methods yet.

"""
    FreightTour(depot_link, stops, vehicle)

Planned: delivery-van tours from depots as ordinary plans with `:delivery`
activities driven by a dedicated vehicle type.
"""
function FreightTour end

"""
    TaxiFleet(vehicles; dispatcher = :nearest_idle)

Planned: ride-hailing; a request (person, origin link, destination link)
is served by the nearest idle vehicle. Events: `TaxiRequest`,
`TaxiPickup`, `TaxiDropoff` (subtypes of [`Event`](@ref)).
"""
function TaxiFleet end

"""
    EmergencyService(stations, incident_rate; rng)

Planned: random incidents served by emergency vehicles that skip link
queues (priority), while still being counted in link volumes.
"""
function EmergencyService end
