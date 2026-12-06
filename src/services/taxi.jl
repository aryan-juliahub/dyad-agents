# Taxi and ride-hailing: ride requests, a periodic dispatcher, optional
# rebalancing of idle vehicles, and fleet KPIs.

"""
    RideRequest(id, time, from, to; person = 0, passengers = 1)

A customer asks at `time` for a ride from the end of link `from` to the
end of link `to`. `person` is the population person id (0 for synthetic
requests).
"""
struct RideRequest
    id::Int32
    time::Float64
    from::Int32
    to::Int32
    person::Int32
    passengers::Int
end
RideRequest(id::Integer, time::Real, from::Integer, to::Integer; person::Integer = 0, passengers::Integer = 1) =
    RideRequest(Int32(id), Float64(time), Int32(from), Int32(to), Int32(person), Int(passengers))

"Hourly weights (00–23 h) of urban taxi demand: low at night, peaks in the morning and evening."
const TAXI_HOURLY_PROFILE = [1.2, 0.8, 0.6, 0.5, 0.5, 0.8, 1.8, 3.5, 5.0, 4.5, 4.0, 4.2,
                             4.6, 4.4, 4.2, 4.4, 4.8, 5.4, 5.6, 5.0, 4.0, 3.2, 2.6, 1.8]

"""
    synthetic_ride_requests(zones, n; rng, profile = TAXI_HOURLY_PROFILE, t0 = 0, t1 = 86400,
                            beta = 1/3000, network, min_distance_m = 500) -> Vector{RideRequest}

`n` requests sorted by time. Times follow the hourly `profile` within
`[t0, t1)`. The origin zone is drawn ∝ population + jobs, the destination
zone ∝ (population + jobs) × exp(-beta × distance between zone centroids);
links come from each zone's `leisure_links` pool by weight. Pairs closer
than `min_distance_m` (straight line) are redrawn.
"""
function synthetic_ride_requests(zones::AbstractVector, n::Integer; rng::AbstractRNG, network::Network,
                                 profile = TAXI_HOURLY_PROFILE, t0::Real = 0.0, t1::Real = 86400.0,
                                 beta::Real = 1 / 3000, min_distance_m::Real = 500.0)
    net = network
    D = zone_distances(zones, net)
    mass = [z.population + z.jobs for z in zones]
    ocum = cumsum(mass)
    dcum = [cumsum(mass .* exp.(-beta .* D[i, :])) for i in eachindex(zones)]
    pools = [cumsum(z.leisure_weights) for z in zones]
    times = sort!([_draw_profile_time(rng, profile, Float64(t0), Float64(t1)) for _ in 1:n])
    out = RideRequest[]
    for (k, t) in enumerate(times)
        for attempt in 1:100
            i = _draw_weighted(rng, ocum)
            j = _draw_weighted(rng, dcum[i])
            a = zones[i].leisure_links[_draw_weighted(rng, pools[i])]
            b = zones[j].leisure_links[_draw_weighted(rng, pools[j])]
            (xa, ya), (xb, yb) = _link_xy(net, a), _link_xy(net, b)
            if hypot(xa - xb, ya - yb) >= min_distance_m || attempt == 100
                push!(out, RideRequest(k, t, a, b))
                break
            end
        end
    end
    return out
end

"""
    ride_requests(population; mode = :taxi) -> Vector{RideRequest}

One request per leg of `mode` in the persons' selected plans, at the
leg's departure time (or the end time of the activity before it), sorted
by time. Legs without a known departure time are skipped.

This adapter lets persons' plans drive the fleet while the simulation
still teleports the persons' own `mode` legs; once the simulation can hand
non-network departures to a controller the requests can come from there.
"""
function ride_requests(pop::Population; mode::Symbol = :taxi)
    out = RideRequest[]
    for p in pop.persons
        isempty(p.plans) && continue
        els = selected_plan(p).elements
        for i in 2:2:length(els)-1
            leg = els[i]::Leg
            leg.mode === mode || continue
            from, to = els[i-1]::Activity, els[i+1]::Activity
            t = isfinite(leg.departure_time) ? leg.departure_time : from.end_time
            isfinite(t) || continue
            push!(out, RideRequest(0, t, from.link, to.link; person = p.id))
        end
    end
    sort!(out; by = r -> (r.time, r.person))
    return [RideRequest(k, r.time, r.from, r.to; person = r.person) for (k, r) in enumerate(out)]
end

mutable struct _RideState
    status::Symbol
    vehicle::Int32
    assigned::Float64
    eta::Float64
    pickup::Float64
    dropoff::Float64
end

"""
    TaxiFleet(network, requests; dispatcher = :nearest_idle, interval = 30, max_wait = 900,
              board_s = 60, alight_s = 60, travel_times = nothing, mode = :car,
              rebalance = false, stands = Int32[], stand_weights = ones, rebalance_interval = 600,
              rebalance_min_idle = 600)

Controller of a taxi or ride-hailing fleet serving `requests`
([`RideRequest`](@ref)). Add vehicles with [`add_taxis!`](@ref).

Every `interval` seconds the dispatcher releases the requests made so far
into a FIFO queue, rejects those waiting longer than `max_wait` without a
car, and assigns cars:

- `:nearest_idle`: requests in FIFO order each take the free car with the
  smallest network ETA to the pickup (one backward search per request).
- `:batch`: an ETA matrix of the oldest queued requests (at most twice
  the free cars) × free cars, assigned greedily by smallest ETA first.

Free cars are idle ones and rebalancing ones. A car that finishes a ride
while requests queue takes the oldest one at once. ETAs use link times at
the dispatch time from `travel_times` (free flow when `nothing`); cars
drive with the simulation's router.

With `rebalance = true`, every `rebalance_interval` seconds cars idle for
at least `rebalance_min_idle` move from taxi `stands` (links) with more
idle cars than their share (`stand_weights` blended with the pickups of
the last hour) to the nearest stand short of cars.

Events (`ControllerEvent`): `:ride_assigned` `(request, eta)`,
`:ride_pickup` `(request, wait)`, `:ride_dropoff` `(request,)`,
`:ride_rejected` `(request,)`, `:rebalance` `(to,)`.
"""
mutable struct TaxiFleet <: VehicleController
    net::Network
    requests::Vector{RideRequest}
    rides::Vector{_RideState}
    next::Int
    open::Vector{Int}
    dispatcher::Symbol
    interval::Float64
    max_wait::Float64
    board_s::Float64
    alight_s::Float64
    travel_times::Union{Nothing,TravelTimes}
    mode::Symbol
    tree::ETATree
    vehicles::Vector{Int32}
    vindex::Dict{Int32,Int}
    vstatus::Vector{Symbol}
    vjob::Vector{Int}
    idle_since::Vector{Float64}
    busy_since::Vector{Float64}
    busy_s::Vector{Float64}
    km_empty::Vector{Float64}
    km_loaded::Vector{Float64}
    rebalance::Bool
    stands::Vector{Int32}
    stand_weights::Vector{Float64}
    rebalance_interval::Float64
    rebalance_min_idle::Float64
    next_rebalance::Float64
    stand_target::Vector{Int32}
    t_start::Float64
    fallback::Vector{Tuple{Float64,Int32}}
end

function TaxiFleet(net::Network, requests::AbstractVector{RideRequest}; dispatcher::Symbol = :nearest_idle,
                   interval::Real = 30.0, max_wait::Real = 900.0, board_s::Real = 60.0, alight_s::Real = 60.0,
                   travel_times = nothing, mode::Symbol = :car, rebalance::Bool = false,
                   stands::AbstractVector{<:Integer} = Int32[], stand_weights = ones(length(stands)),
                   rebalance_interval::Real = 600.0, rebalance_min_idle::Real = 600.0)
    dispatcher in (:nearest_idle, :batch) || throw(ArgumentError("dispatcher must be :nearest_idle or :batch"))
    interval > 0 || throw(ArgumentError("interval must be > 0"))
    rebalance && isempty(stands) && throw(ArgumentError("rebalance needs stands"))
    reqs = sort(collect(requests); by = r -> (r.time, r.id))
    rides = [_RideState(:future, 0, NaN, NaN, NaN, NaN) for _ in reqs]
    return TaxiFleet(net, reqs, rides, 1, Int[], dispatcher, Float64(interval), Float64(max_wait),
                     Float64(board_s), Float64(alight_s), travel_times, mode, ETATree(net; mode), Int32[],
                     Dict{Int32,Int}(), Symbol[], Int[], Float64[], Float64[], Float64[], Float64[], Float64[],
                     rebalance, Vector{Int32}(stands), Vector{Float64}(stand_weights), Float64(rebalance_interval),
                     Float64(rebalance_min_idle), -Inf, Int32[], NaN, Tuple{Float64,Int32}[])
end

wants_tick(::TaxiFleet) = true
tick_interval(f::TaxiFleet) = f.interval

"""
    add_taxis!(sim, fleet, start_links; vehicle_type = DEFAULT_CAR, start_time = sim_time(sim)) -> Vector{Int32}

Add one idle car per entry of `start_links` to `fleet` and meter its
empty and occupied vehicle-km.
"""
function add_taxis!(sim::QSim, f::TaxiFleet, start_links::AbstractVector; vehicle_type::VehicleType = DEFAULT_CAR,
                    start_time::Real = sim_time(sim))
    first_add = isempty(f.vehicles)
    new = Int32[]
    for l in start_links
        v = add_dynamic_vehicle!(sim, f, vehicle_type; start_link = l, start_time, mode = f.mode)
        push!(f.vehicles, v)
        f.vindex[v] = length(f.vehicles)
        push!(f.vstatus, :idle)
        push!(f.vjob, 0)
        push!(f.idle_since, Float64(start_time))
        push!(f.busy_since, NaN)
        push!(f.busy_s, 0.0)
        push!(f.km_empty, 0.0)
        push!(f.km_loaded, 0.0)
        push!(f.stand_target, 0)
        push!(new, v)
    end
    if first_add
        subscribe!(sim.bus, _KmMeter(f.net, f))
        f.t_start = Float64(start_time)
    end
    return new
end

function _add_km!(f::TaxiFleet, v::Int32, km)
    k = get(f.vindex, v, 0)
    k == 0 && return nothing
    f.vstatus[k] === :to_dropoff ? (f.km_loaded[k] += km) : (f.km_empty[k] += km)
    return nothing
end

_free(f::TaxiFleet, k) = f.vstatus[k] === :idle || f.vstatus[k] === :rebalancing

function tick!(f::TaxiFleet, sim, t)
    while f.next <= length(f.requests) && f.requests[f.next].time <= t + 1e-9
        if f.rides[f.next].status === :future
            f.rides[f.next].status = :open
            push!(f.open, f.next)
        end
        f.next += 1
    end
    while !isempty(f.fallback) && f.fallback[1][1] <= t + 1e-9
        resume_plan!(sim, popfirst!(f.fallback)[2], t)
    end
    filter!(f.open) do r
        t - f.requests[r].time > f.max_wait + 1e-9 || return true
        f.rides[r].status = :rejected
        emit!(sim, ControllerEvent(t, 0, :ride_rejected, (request = Int(f.requests[r].id),)))
        f.requests[r].person > 0 && _fallback!(f, sim, f.requests[r], t)
        return false
    end
    f.dispatcher === :batch ? _dispatch_batch!(f, sim, t) : _dispatch_nearest!(f, sim, t)
    if f.rebalance && t >= f.next_rebalance - 1e-9
        _rebalance!(f, sim, t)
        f.next_rebalance = t + f.rebalance_interval
    end
    return nothing
end

# Free car with the smallest ETA to request `r`'s pickup (ties: lowest index).
function _nearest_free(f::TaxiFleet, sim, r::Int, t)
    eta_to!(f.tree, f.requests[r].from, t; travel_times = f.travel_times)
    best, bk = Inf, 0
    for k in eachindex(f.vehicles)
        _free(f, k) || continue
        e = eta(f.tree, vehicle_link(sim, f.vehicles[k]))
        e < best && ((best, bk) = (e, k))
    end
    return bk, best
end

function _dispatch_nearest!(f::TaxiFleet, sim, t)
    i = 1
    while i <= length(f.open) && any(k -> _free(f, k), eachindex(f.vehicles))
        r = f.open[i]
        k, e = _nearest_free(f, sim, r, t)
        if k == 0
            i += 1
            continue
        end
        deleteat!(f.open, i)
        _assign!(f, sim, k, r, e, t)
    end
    return nothing
end

function _dispatch_batch!(f::TaxiFleet, sim, t)
    ks = [k for k in eachindex(f.vehicles) if _free(f, k)]
    (isempty(ks) || isempty(f.open)) && return nothing
    rs = f.open[1:min(end, 2 * length(ks))]
    E = Matrix{Float64}(undef, length(rs), length(ks))
    for (i, r) in enumerate(rs)
        eta_to!(f.tree, f.requests[r].from, t; travel_times = f.travel_times)
        for (j, k) in enumerate(ks)
            E[i, j] = eta(f.tree, vehicle_link(sim, f.vehicles[k]))
        end
    end
    taken_r, taken_k = falses(length(rs)), falses(length(ks))
    for _ in 1:min(length(rs), length(ks))
        best, bi, bj = Inf, 0, 0
        for j in eachindex(ks), i in eachindex(rs)
            (taken_r[i] || taken_k[j]) && continue
            E[i, j] < best && ((best, bi, bj) = (E[i, j], i, j))
        end
        bi == 0 && break
        taken_r[bi] = taken_k[bj] = true
        _assign!(f, sim, ks[bj], rs[bi], best, t)
    end
    filter!(r -> f.rides[r].status === :open, f.open)
    return nothing
end

function _assign!(f::TaxiFleet, sim, k::Int, r::Int, e::Float64, t; wake::Bool = true)
    v = f.vehicles[k]
    st = f.rides[r]
    st.status, st.vehicle, st.assigned, st.eta = :assigned, v, t, e
    was = f.vstatus[k]
    f.vstatus[k] = :to_pickup
    f.vjob[k] = r
    f.busy_since[k] = t
    emit!(sim, ControllerEvent(t, v, :ride_assigned, (request = Int(f.requests[r].id), eta = e)))
    if was === :rebalancing && vehicle_state(sim, v) === :driving
        reroute!(sim, v, f.requests[r].from)
    elseif wake
        poke!(sim, v)
    end
    return nothing
end

function on_idle(f::TaxiFleet, sim, v, t)
    k = f.vindex[v]
    s = f.vstatus[k]
    if s === :idle && !isempty(f.open)
        r = popfirst!(f.open)
        _assign!(f, sim, k, r, NaN, t; wake = false)
        s = :to_pickup
    end
    s === :to_pickup && return DriveTo(f.requests[f.vjob[k]].from)
    s === :rebalancing && return DriveTo(f.stand_target[k])
    if s === :at_pickup
        f.vstatus[k] = :boarding
        return Stop(f.board_s; tag = :pickup)
    end
    s === :to_dropoff && return DriveTo(f.requests[f.vjob[k]].to)
    if s === :at_dropoff
        f.vstatus[k] = :alighting
        return Stop(f.alight_s; tag = :dropoff)
    end
    return nothing
end

function on_arrival(f::TaxiFleet, sim, v, link, t)
    k = f.vindex[v]
    s = f.vstatus[k]
    if s === :to_pickup && link == f.requests[f.vjob[k]].from
        f.vstatus[k] = :at_pickup
        r = f.vjob[k]
        f.rides[r].pickup = t
        emit!(sim, ControllerEvent(t, v, :ride_pickup, (request = Int(f.requests[r].id), wait = t - f.requests[r].time)))
    elseif s === :to_dropoff && link == f.requests[f.vjob[k]].to
        f.vstatus[k] = :at_dropoff
    elseif s === :rebalancing
        f.vstatus[k] = :idle
    end
    return nothing
end

function on_stop_end(f::TaxiFleet, sim, v, tag, t)
    k = f.vindex[v]
    r = f.vjob[k]
    if tag === :pickup
        f.rides[r].status = :onboard
        f.vstatus[k] = :to_dropoff
    elseif tag === :dropoff
        f.rides[r].status = :served
        f.rides[r].dropoff = t
        emit!(sim, ControllerEvent(t, v, :ride_dropoff, (request = Int(f.requests[r].id),)))
        f.requests[r].person > 0 && resume_plan!(sim, f.requests[r].person, t)
        f.vstatus[k] = :idle
        f.vjob[k] = 0
        f.busy_s[k] += t - f.busy_since[k]
        f.busy_since[k] = NaN
        f.idle_since[k] = t
    end
    return nothing
end

function _rebalance!(f::TaxiFleet, sim, t)
    ns = length(f.stands)
    sxy = [_link_xy(f.net, s) for s in f.stands]
    nearest(l) = (xy = _link_xy(f.net, l); argmin([hypot(xy[1] - a, xy[2] - b) for (a, b) in sxy]))
    w = f.stand_weights ./ sum(f.stand_weights)
    recent = zeros(ns)
    for (i, r) in enumerate(f.requests)
        i >= f.next && break
        t - r.time <= 3600 && (recent[nearest(r.from)] += 1)
    end
    sum(recent) > 0 && (w = 0.5 .* w .+ 0.5 .* recent ./ sum(recent))
    idle = [k for k in eachindex(f.vehicles) if f.vstatus[k] === :idle && vehicle_state(sim, f.vehicles[k]) === :idle]
    isempty(idle) && return nothing
    at = [nearest(vehicle_link(sim, f.vehicles[k])) for k in idle]
    supply = zeros(Int, ns)
    foreach(s -> supply[s] += 1, at)
    target = w .* length(idle)
    for (k, s) in zip(idle, at)
        supply[s] > target[s] + 1 || continue
        t - f.idle_since[k] >= f.rebalance_min_idle - 1e-9 || continue
        short = [j for j in 1:ns if supply[j] < target[j] - 0.5]
        isempty(short) && break
        (x, y) = sxy[s]
        j = short[argmin([hypot(sxy[j][1] - x, sxy[j][2] - y) for j in short])]
        supply[s] -= 1
        supply[j] += 1
        f.vstatus[k] = :rebalancing
        f.vjob[k] = 0
        v = f.vehicles[k]
        emit!(sim, ControllerEvent(t, v, :rebalance, (to = Int(f.stands[j]),)))
        f.stand_target[k] = f.stands[j]
        poke!(sim, v)
    end
    return nothing
end

"""
    taxi_kpis(fleet; until) -> NamedTuple

Counts `generated` (requests made by `until`), `served`, `rejected`,
`pending` (generated − served − rejected: queued, assigned or on board);
wait times (request to car at pickup, served and picked-up requests) as
`wait_mean_min`, `wait_p50_min`, `wait_p90_min`, `wait_p95_min`,
`within_5min`, `within_10min`; `vehicle_km`, `empty_km_share`
(km driven without a passenger), `occupancy` (share of vehicle-km with a
passenger), and `utilisation` (share of fleet time assigned to a ride,
from the first car's start to `until`).
"""
function taxi_kpis(f::TaxiFleet; until::Real)
    gen = count(r -> r.time <= until, f.requests)
    served = count(s -> s.status === :served, f.rides)
    rejected = count(s -> s.status === :rejected, f.rides)
    waits = [(s.pickup - f.requests[i].time) / 60 for (i, s) in enumerate(f.rides) if !isnan(s.pickup)]
    km = sum(f.km_empty; init = 0.0) + sum(f.km_loaded; init = 0.0)
    busy = sum(f.busy_s; init = 0.0) + sum((until - b for b in f.busy_since if !isnan(b)); init = 0.0)
    horizon = length(f.vehicles) * (until - f.t_start)
    return (vehicles = length(f.vehicles), generated = gen, served = served, rejected = rejected,
            pending = gen - served - rejected, picked_up = length(waits),
            wait_mean_min = _mean(waits), wait_p50_min = _quantile(waits, 0.5), wait_p90_min = _quantile(waits, 0.9),
            wait_p95_min = _quantile(waits, 0.95),
            within_5min = isempty(waits) ? NaN : count(<=(5), waits) / length(waits),
            within_10min = isempty(waits) ? NaN : count(<=(10), waits) / length(waits),
            vehicle_km = km, empty_km_share = km == 0 ? NaN : sum(f.km_empty) / km,
            occupancy = km == 0 ? NaN : sum(f.km_loaded) / km,
            utilisation = horizon <= 0 ? NaN : busy / horizon)
end

"""
    connect_persons!(sim, fleet; mode = :taxi) -> fleet

Make `fleet` serve the persons' legs of the teleported `mode`: at each such
departure a [`RideRequest`](@ref) is queued for the next dispatch, and the
person continues the plan when the car drops them off. A person whose
request is rejected travels on as if teleported, arriving after the beeline
time from the rejection.
"""
function connect_persons!(sim::QSim, f::TaxiFleet; mode::Symbol = :taxi)
    set_departure_handler!(sim, mode, f)
    return f
end

function handle_departure!(f::TaxiFleet, sim::QSim, p, leg_index, t)
    els = selected_plan(sim.population.persons[p]).elements
    from, to = els[leg_index-1]::Activity, els[leg_index+1]::Activity
    push!(f.requests, RideRequest(length(f.requests) + 1, t, from.link, to.link; person = p))
    push!(f.rides, _RideState(:open, 0, NaN, NaN, NaN, NaN))
    push!(f.open, length(f.requests))
    return nothing
end

function _fallback!(f::TaxiFleet, sim, r::RideRequest, t)
    plan = selected_plan(sim.population.persons[r.person])
    i = sim.agents[r.person].elem
    dt = _teleport_time(sim, plan.elements[i], plan.elements[i-1], plan.elements[i+1])
    k = searchsortedlast(f.fallback, (t + dt, r.person))
    insert!(f.fallback, k + 1, (t + dt, r.person))
    return nothing
end

"Status of each request of `fleet` (in `fleet.requests` order, sorted by time): `:future`, `:open`, `:assigned`, `:onboard`, `:served` or `:rejected`."
ride_status(f::TaxiFleet) = [s.status for s in f.rides]
