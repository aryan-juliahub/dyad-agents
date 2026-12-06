# Stub (milestone M2). Planned API; no methods yet.

"""
    TransitSchedule(stops, lines)

Planned: stops (id, link, x, y), transit lines with routes (ordered stops
and network links) and departures (time, vehicle). Built by hand or from
GTFS with [`read_gtfs`](@ref). Metro runs on dedicated `:rail` links; bus
and tram vehicles share road link queues in the [`QSim`](@ref) with their
vehicle type's `pce`.
"""
function TransitSchedule end

"""
    read_gtfs(dir, network) -> TransitSchedule

Planned: import `stops.txt`, `routes.txt`, `trips.txt`, `stop_times.txt`
from a GTFS folder, snapping stops to the nearest link allowing the mode.
"""
function read_gtfs end

"""
    TransitAgent

Planned: transit vehicles as agents with a passenger capacity
(`VehicleType.capacity`); boarding and alighting at stops, denied boarding
when full. New events (e.g. `TransitDriverStarts`, `VehicleArrivesAtFacility`,
`VehicleDepartsAtFacility`) subtype [`Event`](@ref).
"""
function TransitAgent end
