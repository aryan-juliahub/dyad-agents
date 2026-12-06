# Stub (milestone M1). Planned API; no methods yet. Add `export` lines here
# when the functions are implemented.

"""
    TravelTimes(network; bin = 900.0, nbins = 120)

Planned: time-dependent link travel times (seconds) in `bin`-second slots,
initialised to free-flow times and updated from a previous iteration's
`LinkEnter`/`LinkLeave` events (it will be an event handler, see
[`subscribe!`](@ref)).
"""
function TravelTimes end

"""
    shortest_path(network, from_link, to_link, departure_time;
                  travel_times = nothing, mode = :car) -> Vector{Int32}

Planned: least-travel-time route as a vector of link ids that starts with
`from_link` and ends with `to_link` (the route convention of [`Leg`](@ref)).
Dijkstra or A* over `network.graph`, using free-flow times when
`travel_times` is `nothing`; only links that allow `mode` are used.
"""
function shortest_path end

"""
    route!(population, network; travel_times = nothing, rng)

Planned: fill the `route` of every network-mode [`Leg`](@ref) in each
person's selected plan that has an empty route (or every leg, for ReRoute).
"""
function route! end
