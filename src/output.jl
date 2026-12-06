# Stub (milestone M1/M4). Planned API; no methods yet. Event CSV writing
# already lives in events.jl (`write_events_csv`).

"""
    kpis(events_or_handlers) -> NamedTuple

Planned: mode split, mean travel time per mode, vehicle-km, truck KPIs.
"""
function kpis end

"""
    PositionSampler(network; every = 60.0)

Planned: event handler that interpolates vehicle positions along links
every `every` seconds for animation (x, y, mode, vehicle).
"""
function PositionSampler end
