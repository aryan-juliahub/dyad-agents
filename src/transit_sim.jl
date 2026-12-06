export TransitRouterConfig, TransitRouter, PtSegment, PtRoute, pt_route, planned_arrival, num_rides
export TransitConfig, TransitEngine, transit_vehicles, passenger_counts, vehicle_trips
export TransitStats, boardings, alightings, load_profile, mean_wait, denied_boardings, passenger_km, trips_served

# --- transit router (connection scan) -----------------------------------------

"""
    TransitRouterConfig(; walk_speed = 1.34, beeline_factor = 1.3, access_radius = 800.0,
                        transfer_radius = 300.0, min_transfer = 120.0)

Walking model of the [`TransitRouter`](@ref). Walk time is beeline distance ×
`beeline_factor` / `walk_speed`. Passengers reach stops within
`access_radius` m of the origin and leave from stops within it of the
destination. Changing vehicles takes `min_transfer` s at the same stop, and
`max(min_transfer, walk time)` to another stop within `transfer_radius` m.
"""
Base.@kwdef struct TransitRouterConfig
    walk_speed::Float64 = 1.34
    beeline_factor::Float64 = 1.3
    access_radius::Float64 = 800.0
    transfer_radius::Float64 = 300.0
    min_transfer::Float64 = 120.0
end

"""
    PtSegment

One part of a [`PtRoute`](@ref). `mode` is `:walk` (on foot, also used for
access, egress and transfers), `:teleport` (no transit option; see
[`TransitConfig`](@ref)) or `:ride`. `from_stop`/`to_stop` are stop ids, `0`
for the trip's origin/destination. For rides, `route` is the
[`TransitRoute`](@ref) id and `board`/`alight` the positions in its `stops`.
`departure`/`arrival` are the planned times; a walk lasts `arrival - departure`.
"""
struct PtSegment
    mode::Symbol
    from_stop::Int32
    to_stop::Int32
    route::Int32
    board::Int32
    alight::Int32
    departure::Float64
    arrival::Float64
end
_walkseg(mode, from, to, t0, t1) = PtSegment(mode, from, to, 0, 0, 0, t0, t1)

"A planned transit trip: [`PtSegment`](@ref)s from origin to destination."
struct PtRoute
    segments::Vector{PtSegment}
end
"Planned arrival time at the destination."
planned_arrival(r::PtRoute) = r.segments[end].arrival
"Number of vehicles ridden."
num_rides(r::PtRoute) = count(s -> s.mode === :ride, r.segments)

"""
    TransitRouter(schedule; config = TransitRouterConfig(), lines = nothing)

Earliest-arrival router over the departures of `schedule` (all lines, or
the line ids in `lines`), by the connection scan algorithm: connections
between consecutive stops of every run, sorted by departure, are scanned
once from the query time. Query with [`pt_route`](@ref).
"""
struct TransitRouter
    schedule::TransitSchedule
    config::TransitRouterConfig
    c_dep::Vector{Float64}
    c_arr::Vector{Float64}
    c_from::Vector{Int32}
    c_to::Vector{Int32}
    c_trip::Vector{Int32}
    c_pos::Vector{Int32}
    trip_route::Vector{Int32}
    footpaths::Vector{Vector{Tuple{Int32,Float64}}}
    cell::Float64
    grid::Dict{Tuple{Int,Int},Vector{Int32}}
    S::Vector{Float64}
    J::Vector{Int32}
    E::Vector{Float64}
    T::Vector{Int32}
    touched_stops::Vector{Int32}
    touched_trips::Vector{Int32}
end

function TransitRouter(s::TransitSchedule; config::TransitRouterConfig = TransitRouterConfig(), lines = nothing)
    keep = lines === nothing ? trues(num_lines(s)) : (b = falses(num_lines(s)); b[collect(Int, lines)] .= true; b)
    conns = Tuple{Float64,Float64,Int32,Int32,Int32,Int32}[]
    trip_route = Int32[]
    for r in s.routes
        keep[r.line] || continue
        for d in r.departures
            push!(trip_route, r.id)
            trip = Int32(length(trip_route))
            for k in 1:length(r.stops)-1
                push!(conns, (d.time + r.departure_offsets[k], d.time + r.arrival_offsets[k+1],
                              r.stops[k], r.stops[k+1], trip, Int32(k)))
            end
        end
    end
    sort!(conns; by = c -> (c[1], c[2]))
    cfg = config
    cellsize = max(cfg.access_radius, cfg.transfer_radius, 1.0)
    grid = Dict{Tuple{Int,Int},Vector{Int32}}()
    for st in s.stops
        push!(get!(Vector{Int32}, grid, (floor(Int, st.x / cellsize), floor(Int, st.y / cellsize))), st.id)
    end
    n = num_stops(s)
    r = TransitRouter(s, cfg, getindex.(conns, 1), getindex.(conns, 2), getindex.(conns, 3), getindex.(conns, 4),
                      getindex.(conns, 5), getindex.(conns, 6), trip_route,
                      [Tuple{Int32,Float64}[] for _ in 1:n], cellsize, grid,
                      fill(Inf, n), zeros(Int32, n), fill(Inf, n), zeros(Int32, length(trip_route)), Int32[], Int32[])
    for st in s.stops
        fp = r.footpaths[st.id]
        push!(fp, (st.id, cfg.min_transfer))
        _near_stops(r, st.x, st.y, cfg.transfer_radius) do o, d
            o == st.id || push!(fp, (o, max(cfg.min_transfer, _walk_time(cfg, d))))
        end
    end
    return r
end

_walk_time(cfg::TransitRouterConfig, d) = d * cfg.beeline_factor / cfg.walk_speed

function _near_stops(f, r::TransitRouter, x, y, radius)
    k = ceil(Int, radius / r.cell)
    cx, cy = floor(Int, x / r.cell), floor(Int, y / r.cell)
    stops = r.schedule.stops
    for i in cx-k:cx+k, j in cy-k:cy+k
        for s in get(r.grid, (i, j), Int32[])
            d = hypot(stops[s].x - x, stops[s].y - y)
            d <= radius && f(s, d)
        end
    end
    return nothing
end

"""
    pt_route(router, (x1, y1), (x2, y2), t0) -> PtRoute

Earliest-arrival transit trip from point 1 to point 2 (network CRS) leaving
at `t0`: walk to a stop within the access radius, ride and transfer, walk
from the last stop. Walking the whole way is a candidate too, so the result
is a single walk segment when no transit trip arrives earlier.
"""
function pt_route(r::TransitRouter, p1, p2, t0::Real)
    t0 = Float64(t0)
    cfg = r.config
    (x1, y1), (x2, y2) = p1, p2
    S, J, E, T = r.S, r.J, r.E, r.T
    for s in r.touched_stops
        S[s] = Inf; J[s] = 0; E[s] = Inf
    end
    for tr in r.touched_trips
        T[tr] = 0
    end
    empty!(r.touched_stops)
    empty!(r.touched_trips)
    _near_stops(r, x1, y1, cfg.access_radius) do s, d
        S[s] = t0 + _walk_time(cfg, d)
        push!(r.touched_stops, s)
    end
    _near_stops(r, x2, y2, cfg.access_radius) do s, d
        E[s] = _walk_time(cfg, d)
        push!(r.touched_stops, s)
    end
    best = t0 + _walk_time(cfg, hypot(x2 - x1, y2 - y1))
    best_c = 0
    for i in searchsortedfirst(r.c_dep, t0):length(r.c_dep)
        dep = r.c_dep[i]
        dep >= best && break
        tr = r.c_trip[i]
        if T[tr] == 0
            S[r.c_from[i]] <= dep || continue
            T[tr] = i
            push!(r.touched_trips, tr)
        end
        a, s = r.c_arr[i], r.c_to[i]
        if a + E[s] < best
            best, best_c = a + E[s], i
        end
        for (s2, dt) in r.footpaths[s]
            if a + dt < S[s2]
                S[s2] = a + dt
                J[s2] = i
                push!(r.touched_stops, s2)
            end
        end
    end
    best_c == 0 && return PtRoute([_walkseg(:walk, 0, 0, t0, best)])
    segs = PtSegment[]
    c = best_c
    push!(segs, _walkseg(:walk, r.c_to[c], 0, r.c_arr[c], best))
    while true
        b = T[r.c_trip[c]]
        push!(segs, PtSegment(:ride, r.c_from[b], r.c_to[c], r.trip_route[r.c_trip[c]], r.c_pos[b], r.c_pos[c] + 1,
                              r.c_dep[b], r.c_arr[c]))
        s = r.c_from[b]
        j = J[s]
        if j == 0
            push!(segs, _walkseg(:walk, 0, s, t0, S[s]))
            break
        end
        push!(segs, _walkseg(:walk, r.c_to[j], s, r.c_arr[j], S[s]))
        c = j
    end
    return PtRoute(reverse!(segs))
end

# --- transit engine -----------------------------------------------------------

"""
    TransitConfig(; kwargs...)

Settings of a [`TransitEngine`](@ref).

- `vehicle_types`: transit mode (`:rail`, `:bus`, `:tram`) → [`VehicleType`](@ref);
  `capacity` counts passengers. Defaults: bus 90 passengers / 2.5 PCE,
  tram 60 / 3 PCE, rail (a 6-car Metro train) 800 / 1 PCE.
  `line_vehicle_types` overrides by line external id.
- `capacity_scale`, `pce_scale`: multiply passenger capacity and PCE, e.g.
  the population sample fraction for both.
- `t_board = 2.0`, `t_alight = 1.5`, `min_dwell = 15.0`: a stop lasts
  `max(min_dwell, boarding·t_board + alighting·t_alight)`, counting the
  passengers there on arrival; later ones board at once while the doors
  are open, without lengthening the stop.
- `hold_early = true`: an early vehicle waits for its scheduled departure.
  Vehicles always wait for it at the first stop.
- `start_lead = 60.0`: vehicles reach the first stop this long before departure.
- `blocking = true`, `min_layover = 300.0`: chain runs of a line into one
  vehicle when it can reach the next run's first stop (free-flow deadhead)
  `min_layover` s before it starts; otherwise one vehicle per run.
- `any_route_of_line = true`: passengers board any vehicle of the planned
  line that serves their alighting stop, not only the planned route.
- `walk_only_max = 3000.0`, `fallback_speed = 6.94`: a trip with no transit
  option longer than `walk_only_max` m (beeline) is teleported at
  `fallback_speed` instead of walked.
"""
Base.@kwdef struct TransitConfig
    vehicle_types::Dict{Symbol,VehicleType} = Dict(
        :bus => VehicleType(:bus; capacity = 90, pce = 2.5, length_m = 12.0),
        :tram => VehicleType(:tram; capacity = 60, pce = 3.0, length_m = 18.0),
        :rail => VehicleType(:rail; capacity = 800, pce = 1.0, length_m = 105.0))
    line_vehicle_types::Dict{String,VehicleType} = Dict{String,VehicleType}()
    capacity_scale::Float64 = 1.0
    pce_scale::Float64 = 1.0
    t_board::Float64 = 2.0
    t_alight::Float64 = 1.5
    min_dwell::Float64 = 15.0
    hold_early::Bool = true
    start_lead::Float64 = 60.0
    blocking::Bool = true
    min_layover::Float64 = 300.0
    any_route_of_line::Bool = true
    walk_only_max::Float64 = 3000.0
    fallback_speed::Float64 = 6.94
end

mutable struct _TVehicle
    capacity::Int
    block::Vector{Tuple{Int32,Int32}}
    trip::Int
    k::Int
    phase::Symbol
    t0::Float64
    onboard::Vector{Int32}
    nboard::Int
end

mutable struct _Passenger
    person::Int32
    route::PtRoute
    seg::Int
    state::Symbol
    since::Float64
    stop::Int32
    alight::Int32
    board_route::Int32
    board_pos::Int32
end

"""
    TransitEngine(sim, schedule; config = TransitConfig(), router_config = TransitRouterConfig(),
                  lines = nothing, mode = :pt) -> TransitEngine

Run the transit vehicles of `schedule` (all lines, or the line ids in
`lines`) in `sim` and carry the persons' `mode` legs on them.

Vehicles are dynamic vehicles driven by the engine (one controller for the
fleet; see `docs/controllers.md`). Each serves a block of runs: it drives
each run's links, stops at every stop (alighting, then boarding), and
retires after its last run. Rail runs use `:rail` links; buses and trams
queue with the cars.

A person's `mode` leg is handed to the engine ([`set_departure_handler!`](@ref)):
it is planned with a [`TransitRouter`](@ref) at departure, the person walks
(teleported) to the boarding stop, queues FIFO, boards a vehicle with room,
alights, transfers, walks to the destination and resumes the plan.

Reports `PersonEntersVehicle`/`PersonLeavesVehicle` and
`ControllerEvent`s `:waiting_for_pt`, `:pt_board`, `:pt_alight`,
`:denied_boarding`, `:vehicle_at_stop` (counts at arrival) and
`:vehicle_leaves_stop` (boardings over the whole stop, load at departure); see [`TransitStats`](@ref).
"""
mutable struct TransitEngine <: VehicleController
    schedule::TransitSchedule
    config::TransitConfig
    router::TransitRouter
    vehicles::Dict{Int32,_TVehicle}
    passengers::Vector{_Passenger}
    waiting::Vector{Vector{Int32}}
    at_stop::Vector{Vector{Int32}}
    walks::BinaryMinHeap{Tuple{Float64,Int64,Int32}}
    seq::Int64
    route_dist::Vector{Vector{Float64}}
    n_denied::Int
    n_teleported::Int
end

function TransitEngine(sim::QSim, s::TransitSchedule; config::TransitConfig = TransitConfig(),
                       router_config::TransitRouterConfig = TransitRouterConfig(), lines = nothing, mode::Symbol = :pt)
    net = sim.network
    rdist = map(s.routes) do r
        cum = cumsum([0.0; [net.links[l].length_m for l in r.links[2:end]]])
        Float64[cum[i] for i in r.stop_index]
    end
    e = TransitEngine(s, config, TransitRouter(s; config = router_config, lines), Dict{Int32,_TVehicle}(),
                      _Passenger[], [Int32[] for _ in 1:num_stops(s)], [Int32[] for _ in 1:num_stops(s)],
                      BinaryMinHeap{Tuple{Float64,Int64,Int32}}(), 0, rdist, 0, 0)
    keep = lines === nothing ? (1:num_lines(s)) : collect(Int, lines)
    for lid in keep
        line = s.lines[lid]
        vt0 = get(config.line_vehicle_types, line.name, nothing)
        vt0 === nothing && (vt0 = config.vehicle_types[line.mode])
        vt = VehicleType(vt0.id; capacity = max(1, round(Int, vt0.capacity * config.capacity_scale)),
                         pce = vt0.pce * config.pce_scale, max_speed_mps = vt0.max_speed_mps,
                         length_m = vt0.length_m, priority = vt0.priority)
        netmode = transit_network_mode(line.mode)
        for block in _blocks(sim, s, line, config, netmode)
            r1 = s.routes[block[1][1]]
            t1 = r1.departures[block[1][2]].time + r1.departure_offsets[1] - config.start_lead
            v = add_dynamic_vehicle!(sim, e, vt; start_link = r1.links[1], mode = netmode,
                                     start_time = max(t1, sim_time(sim)))
            e.vehicles[v] = _TVehicle(vt.capacity, block, 0, 0, :next_trip, NaN, Int32[], 0)
        end
    end
    set_departure_handler!(sim, mode, e)
    add_controller!(sim, e)
    return e
end

# Greedy blocking: each run (in start order) joins the feasible vehicle that
# became free last, so idle time between runs is smallest.
function _blocks(sim::QSim, s::TransitSchedule, line::TransitLine, cfg::TransitConfig, netmode::Symbol)
    trips = [(r, Int32(d), s.routes[r].departures[d].time + s.routes[r].departure_offsets[1])
             for r in line.routes for d in eachindex(s.routes[r].departures)]
    sort!(trips; by = x -> (x[3], x[1], x[2]))
    blocks = Vector{Tuple{Int32,Int32}}[]
    free = Float64[]
    endlink = Int32[]
    dh = Dict{Tuple{Int32,Int32},Float64}()
    for (r, d, tstart) in trips
        route = s.routes[r]
        best = 0
        if cfg.blocking
            for b in eachindex(blocks)
                (best != 0 && free[b] <= free[best]) && continue
                t = get!(dh, (endlink[b], route.links[1])) do
                    _deadhead_time(sim, endlink[b], route.links[1], netmode)
                end
                free[b] + cfg.min_layover + t <= tstart - cfg.start_lead && (best = b)
            end
        end
        if best == 0
            push!(blocks, Tuple{Int32,Int32}[])
            push!(free, 0.0)
            push!(endlink, 0)
            best = length(blocks)
        end
        push!(blocks[best], (r, d))
        free[best] = route.departures[d].time + route.arrival_offsets[end]
        endlink[best] = route.links[end]
    end
    return blocks
end

function _deadhead_time(sim::QSim, from::Int32, to::Int32, netmode::Symbol)
    from == to && return 0.0
    p = shortest_path(router(sim), from, to, 0.0; mode = netmode)
    isempty(p) && return Inf
    return route_travel_time(sim.network, p, 0.0)
end

"Ids of the engine's vehicles, in the order they were added."
transit_vehicles(e::TransitEngine) = sort!(collect(keys(e.vehicles)))

"The runs of vehicle `veh` as `(route id, departure index)` pairs."
vehicle_trips(e::TransitEngine, veh::Integer) = e.vehicles[veh].block

"""
    passenger_counts(engine) -> (walking, waiting, riding, arrived)

Transit passengers by where they are now. Persons whose transit leg has not
started yet are not counted.
"""
function passenger_counts(e::TransitEngine)
    c = Dict(:walking => 0, :waiting => 0, :riding => 0, :arrived => 0)
    for p in e.passengers
        c[p.state] += 1
    end
    return (walking = c[:walking], waiting = c[:waiting], riding = c[:riding], arrived = c[:arrived])
end

wants_tick(::TransitEngine) = true

function tick!(e::TransitEngine, sim, t)
    while !isempty(e.walks) && first(e.walks)[1] <= t + 1e-9
        _, _, pid = pop!(e.walks)
        p = e.passengers[pid]
        p.seg += 1
        _advance!(e, sim, pid, t)
    end
    return nothing
end

function handle_departure!(e::TransitEngine, sim::QSim, person::Int32, elem::Integer, t::Float64)
    plan = selected_plan(sim.population.persons[person])
    from, to = plan.elements[elem-1]::Activity, plan.elements[elem+1]::Activity
    p1, p2 = _activity_xy(sim.network, from), _activity_xy(sim.network, to)
    route = pt_route(e.router, p1, p2, t)
    d = hypot(p2[1] - p1[1], p2[2] - p1[2])
    if num_rides(route) == 0 && d > e.config.walk_only_max
        route = PtRoute([_walkseg(:teleport, 0, 0, t, t + d * e.router.config.beeline_factor / e.config.fallback_speed)])
        e.n_teleported += 1
    end
    push!(e.passengers, _Passenger(person, route, 1, :walking, t, 0, 0, 0, 0))
    _advance!(e, sim, Int32(length(e.passengers)), t)
    return nothing
end

function _advance!(e::TransitEngine, sim, pid::Int32, t::Float64)
    p = e.passengers[pid]
    segs = p.route.segments
    while p.seg <= length(segs)
        seg = segs[p.seg]
        if seg.mode === :ride
            p.state = :waiting
            p.stop = seg.from_stop
            p.since = t
            push!(e.waiting[seg.from_stop], pid)
            emit!(sim, ControllerEvent(t, 0, :waiting_for_pt, (person = p.person, stop = seg.from_stop,
                                                               route = seg.route, line = e.schedule.routes[seg.route].line)))
            for v in e.at_stop[seg.from_stop]
                p.state === :waiting || break
                s = e.vehicles[v]
                length(s.onboard) < s.capacity && _board!(e, sim, v, s, e.schedule.routes[s.block[s.trip][1]], t)
            end
            return nothing
        end
        dur = seg.arrival - seg.departure
        if dur > 0
            p.state = :walking
            e.seq += 1
            push!(e.walks, (t + dur, e.seq, pid))
            return nothing
        end
        p.seg += 1
    end
    p.state = :arrived
    resume_plan!(sim, p.person, t)
    return nothing
end

# Position after `k` in `route` where a waiting passenger would alight, or 0
# if this vehicle does not take them there.
function _alight_pos(e::TransitEngine, route::TransitRoute, k::Int, seg::PtSegment)
    if seg.route != route.id
        (e.config.any_route_of_line && e.schedule.routes[seg.route].line == route.line) || return 0
    end
    for j in k+1:length(route.stops)
        route.stops[j] == seg.to_stop && return j
    end
    return 0
end

function _board!(e::TransitEngine, sim, v::Int32, s::_TVehicle, route::TransitRoute, t::Float64)
    stop = route.stops[s.k]
    q = e.waiting[stop]
    isempty(q) && return 0
    nb = 0
    keep = Int32[]
    for pid in q
        p = e.passengers[pid]
        j = _alight_pos(e, route, s.k, p.route.segments[p.seg])
        if j == 0
            push!(keep, pid)
        elseif length(s.onboard) >= s.capacity
            push!(keep, pid)
            e.n_denied += 1
            emit!(sim, ControllerEvent(t, v, :denied_boarding, (person = p.person, stop = stop, route = route.id,
                                                                line = route.line)))
        else
            push!(s.onboard, pid)
            p.state = :riding
            p.alight = j
            p.board_route = route.id
            p.board_pos = s.k
            nb += 1
            s.nboard += 1
            emit!(sim, PersonEntersVehicle(t, p.person, v))
            emit!(sim, ControllerEvent(t, v, :pt_board, (person = p.person, stop = stop, route = route.id,
                                                         line = route.line, pos = s.k, wait = t - p.since)))
        end
    end
    copy!(q, keep)
    return nb
end

function _alight!(e::TransitEngine, sim, v::Int32, s::_TVehicle, route::TransitRoute, t::Float64)
    na = 0
    stop = route.stops[s.k]
    i = 1
    while i <= length(s.onboard)
        pid = s.onboard[i]
        p = e.passengers[pid]
        if p.alight != s.k
            i += 1
            continue
        end
        deleteat!(s.onboard, i)
        na += 1
        dist = e.route_dist[route.id][s.k] - e.route_dist[route.id][p.board_pos]
        emit!(sim, PersonLeavesVehicle(t, p.person, v))
        emit!(sim, ControllerEvent(t, v, :pt_alight, (person = p.person, stop = stop, route = route.id,
                                                      line = route.line, pos = s.k, distance_m = dist)))
        p.seg += 1
        _advance!(e, sim, pid, t)
    end
    return na
end

function _serve_stop!(e::TransitEngine, sim, v::Int32, s::_TVehicle, route::TransitRoute, t::Float64)
    cfg = e.config
    k = s.k
    last = k == length(route.stops)
    na = _alight!(e, sim, v, s, route, t)
    s.nboard = 0
    nb = last ? 0 : _board!(e, sim, v, s, route, t)
    dwell = max(cfg.min_dwell, nb * cfg.t_board + na * cfg.t_alight)
    sched = s.t0 + route.arrival_offsets[k]
    emit!(sim, ControllerEvent(t, v, :vehicle_at_stop, (stop = route.stops[k], route = route.id, line = route.line,
                                                        pos = k, scheduled = sched, delay = t - sched,
                                                        alighted = na, boarded = nb, load = length(s.onboard))))
    if !last && (k == 1 || cfg.hold_early)
        dwell = max(dwell, s.t0 + route.departure_offsets[k] - t)
    end
    s.phase = :dwelling
    last || push!(e.at_stop[route.stops[k]], v)
    return Stop(dwell; tag = :pt_stop)
end

function on_idle(e::TransitEngine, sim, v, t)
    s = e.vehicles[v]
    while true
        if s.phase === :next_trip
            s.trip += 1
            s.trip > length(s.block) && return Retire()
            r, d = s.block[s.trip]
            route = e.schedule.routes[r]
            s.t0 = route.departures[d].time
            s.k = 1
            s.phase = :arriving
            vehicle_link(sim, v) == route.links[1] || return DriveTo(route.links[1])
        elseif s.phase === :arriving
            return _serve_stop!(e, sim, Int32(v), s, e.schedule.routes[s.block[s.trip][1]], t)
        else
            route = e.schedule.routes[s.block[s.trip][1]]
            if s.k == length(route.stops)
                s.phase = :next_trip
                continue
            end
            filter!(!=(v), e.at_stop[route.stops[s.k]])
            emit!(sim, ControllerEvent(t, v, :vehicle_leaves_stop, (stop = route.stops[s.k], route = route.id,
                                                                   line = route.line, pos = s.k, boarded = s.nboard,
                                                                   load = length(s.onboard))))
            a, b = route.stop_index[s.k], route.stop_index[s.k+1]
            s.k += 1
            s.phase = :arriving
            return DriveTo(route.links[b]; route = route.links[a:b])
        end
    end
end

# --- statistics ---------------------------------------------------------------

"""
    TransitStats(schedule)

Event handler counting transit use from a [`TransitEngine`](@ref)'s events:
boardings and alightings by stop, route, line and hour, waits, denied
boardings, passenger-km and the runs served. Subscribe it to `sim.bus`.
Query with [`boardings`](@ref), [`alightings`](@ref), [`load_profile`](@ref),
[`mean_wait`](@ref), [`denied_boardings`](@ref), [`passenger_km`](@ref),
[`trips_served`](@ref).
"""
mutable struct TransitStats
    schedule::TransitSchedule
    board::Dict{Tuple{Int32,Int32,Int32,Int},Int}
    alight::Dict{Tuple{Int32,Int32,Int32,Int},Int}
    board_pos::Dict{Int32,Vector{Int}}
    alight_pos::Dict{Int32,Vector{Int}}
    trips::Dict{Int32,Int}
    wait_sum::Float64
    denied::Dict{Int32,Int}
    pkm::Float64
end
TransitStats(s::TransitSchedule) = TransitStats(s, Dict(), Dict(), Dict(), Dict(), Dict(), 0.0, Dict(), 0.0)

function handle!(st::TransitStats, e::ControllerEvent)
    k = e.kind
    if k === :pt_board || k === :pt_alight
        d = e.data
        key = (d.stop, d.route, d.line, floor(Int, e.time / 3600))
        tab = k === :pt_board ? st.board : st.alight
        tab[key] = get(tab, key, 0) + 1
        pos = get!(() -> zeros(Int, length(st.schedule.routes[d.route].stops)),
                   k === :pt_board ? st.board_pos : st.alight_pos, d.route)
        pos[d.pos] += 1
        if k === :pt_board
            st.wait_sum += d.wait
        else
            st.pkm += d.distance_m / 1000
        end
    elseif k === :denied_boarding
        st.denied[e.data.stop] = get(st.denied, e.data.stop, 0) + 1
    elseif k === :vehicle_at_stop && e.data.pos == 1
        st.trips[e.data.route] = get(st.trips, e.data.route, 0) + 1
    end
    return nothing
end

function reset!(st::TransitStats)
    foreach(empty!, (st.board, st.alight, st.board_pos, st.alight_pos, st.trips, st.denied))
    st.wait_sum = 0.0
    st.pkm = 0.0
    return st
end

_sum_where(tab, stop, route, line, hour) =
    sum((n for ((s, r, l, h), n) in tab if (stop === nothing || s == stop) && (route === nothing || r == route) &&
                                             (line === nothing || l == line) && (hour === nothing || h == hour));
        init = 0)

"""
    boardings(stats; stop = nothing, route = nothing, line = nothing, hour = nothing) -> Int

Boardings, optionally only at stop id `stop`, on route/line id `route`/`line`,
or in hour `hour` (0 = midnight to 1 am). Every vehicle boarded counts, so a
trip with a transfer boards twice.
"""
boardings(st::TransitStats; stop = nothing, route = nothing, line = nothing, hour = nothing) =
    _sum_where(st.board, stop, route, line, hour)

"Alightings, with the same filters as [`boardings`](@ref)."
alightings(st::TransitStats; stop = nothing, route = nothing, line = nothing, hour = nothing) =
    _sum_where(st.alight, stop, route, line, hour)

"""
    load_profile(stats, route) -> Vector{Float64}

Mean number of passengers on board after each stop of `route` (the last
entry is 0), averaged over the runs that served it.
"""
function load_profile(st::TransitStats, route::Integer)
    n = length(st.schedule.routes[route].stops)
    b = get(st.board_pos, route, zeros(Int, n))
    a = get(st.alight_pos, route, zeros(Int, n))
    runs = get(st.trips, route, 0)
    return runs == 0 ? zeros(n) : cumsum(b .- a) ./ runs
end

"Mean wait in seconds from reaching the stop to boarding, over all boardings."
mean_wait(st::TransitStats) = (n = boardings(st); n == 0 ? NaN : st.wait_sum / n)
"Denied boardings (a passenger left behind by a full vehicle), in total or at stop id `stop`."
denied_boardings(st::TransitStats; stop = nothing) =
    stop === nothing ? sum(values(st.denied); init = 0) : get(st.denied, stop, 0)
"Passenger-kilometres ridden, along the vehicles' links."
passenger_km(st::TransitStats) = st.pkm
"Runs that started, in total or of route id `route`."
trips_served(st::TransitStats; route = nothing) =
    route === nothing ? sum(values(st.trips); init = 0) : get(st.trips, route, 0)
