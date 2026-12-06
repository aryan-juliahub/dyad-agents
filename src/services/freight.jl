# Freight: daily shipment demand, tour planning per depot (VRP with time
# windows) and tour execution by delivery vans.

"""
    FreightDemand(id, link, kg; open = 0, close = Inf, service_s = 180, kind = :b2c)

One delivery: `kg` to the receiver at the end of `link`, whose time window
for the start of service is `[open, close]` (seconds since midnight). A van
arriving early waits; one starting service after `close` is late.
"""
struct FreightDemand
    id::Int32
    link::Int32
    kg::Float64
    open::Float64
    close::Float64
    service_s::Float64
    kind::Symbol
end
FreightDemand(id::Integer, link::Integer, kg::Real; open::Real = 0.0, close::Real = Inf,
              service_s::Real = 180.0, kind::Symbol = :b2c) =
    FreightDemand(Int32(id), Int32(link), Float64(kg), Float64(open), Float64(close), Float64(service_s), kind)

"""
    FreightDepot(name, link; vans, payload_kg = 1000, open = 6.5 h, close = 19 h)

A depot at the end of `link` with `vans` delivery vans of `payload_kg`
each. Vans leave at `open` and must be back by `close`.
"""
struct FreightDepot
    name::String
    link::Int32
    vans::Int
    payload_kg::Float64
    open::Float64
    close::Float64
end
FreightDepot(name::AbstractString, link::Integer; vans::Integer, payload_kg::Real = 1000.0,
             open::Real = 6.5 * 3600, close::Real = 19 * 3600) =
    FreightDepot(String(name), Int32(link), Int(vans), Float64(payload_kg), Float64(open), Float64(close))

"""
    FreightTour

A van's planned day from depot `depot` (index into the depot list):
`stops` are indices into the demand vector in visiting order,
`planned_start` the planned start of service at each stop, `planned_return`
the planned return to the depot, `load_kg` the total load and `travel_s`
the planned driving time.
"""
struct FreightTour
    depot::Int
    stops::Vector{Int32}
    planned_start::Vector{Float64}
    planned_return::Float64
    load_kg::Float64
    travel_s::Float64
end

"""
    FREIGHT_VAN

`VehicleType(:freight; pce = 1.5)`: a light delivery van (3.5 t class). Its
payload is set per depot ([`FreightDepot`](@ref)).
"""
const FREIGHT_VAN = VehicleType(:freight; capacity = 2, pce = 1.5, max_speed_mps = 25.0, length_m = 10.0)

"""
    FreightDemandConfig(; kwargs...)

Rates and receiver profiles for [`generate_freight_demand`](@ref).

- `b2b_per_job = 0.06`, `b2c_per_resident = 0.04`: deliveries per day.
- `sample = 1.0`: share of the demand generated (match the population sample).
- `shop_share = 0.6`: share of B2B deliveries to shops (on `shop_links`,
  window `shop_window = (7 h, 11 h)`); the rest go to offices (on
  `work_links`, `office_window = (8 h, 18 h)`). B2C parcels go to
  `home_links` within `b2c_window = (9 h, 20 h)`.
- `b2b_kg_mean = 25`, `b2c_kg_mean = 3`: mean shipment weight
  (exponential, at least `min_kg = 0.5`).
- `b2b_service_s = 300`, `b2c_service_s = 120`: time at the receiver.
"""
Base.@kwdef struct FreightDemandConfig
    b2b_per_job::Float64 = 0.06
    b2c_per_resident::Float64 = 0.04
    sample::Float64 = 1.0
    shop_share::Float64 = 0.6
    shop_window::Tuple{Float64,Float64} = (7 * 3600.0, 11 * 3600.0)
    office_window::Tuple{Float64,Float64} = (8 * 3600.0, 18 * 3600.0)
    b2c_window::Tuple{Float64,Float64} = (9 * 3600.0, 20 * 3600.0)
    b2b_kg_mean::Float64 = 25.0
    b2c_kg_mean::Float64 = 3.0
    min_kg::Float64 = 0.5
    b2b_service_s::Float64 = 300.0
    b2c_service_s::Float64 = 120.0
end

"""
    generate_freight_demand(zones; config = FreightDemandConfig(), rng) -> Vector{FreightDemand}

A day of deliveries. Per [`Zone`](@ref) the number of B2B deliveries is
Poisson with mean `b2b_per_job × jobs × sample`, and of B2C parcels
Poisson with mean `b2c_per_resident × population × sample`. Receivers are
drawn from the zone's link pools by weight (see
[`FreightDemandConfig`](@ref)).
"""
function generate_freight_demand(zones::AbstractVector{Zone}; config::FreightDemandConfig = FreightDemandConfig(),
                                 rng::AbstractRNG)
    c = config
    out = FreightDemand[]
    kg(mean) = max(c.min_kg, -mean * log(1 - rand(rng)))
    for z in zones
        shop, work, home = cumsum(z.shop_weights), cumsum(z.work_weights), cumsum(z.home_weights)
        for _ in 1:poisson_count(rng, c.b2b_per_job * z.jobs * c.sample)
            if rand(rng) < c.shop_share
                l, w, kind = z.shop_links[_draw_weighted(rng, shop)], c.shop_window, :shop
            else
                l, w, kind = z.work_links[_draw_weighted(rng, work)], c.office_window, :office
            end
            push!(out, FreightDemand(length(out) + 1, l, kg(c.b2b_kg_mean); open = w[1], close = w[2],
                                     service_s = c.b2b_service_s, kind))
        end
        for _ in 1:poisson_count(rng, c.b2c_per_resident * z.population * c.sample)
            l = z.home_links[_draw_weighted(rng, home)]
            push!(out, FreightDemand(length(out) + 1, l, kg(c.b2c_kg_mean); open = c.b2c_window[1],
                                     close = c.b2c_window[2], service_s = c.b2c_service_s, kind = :b2c))
        end
    end
    return out
end

# --- VRPTW ----------------------------------------------------------------------

"""
    solve_vrptw(T, kg, open, close, service; capacity, vehicles = typemax(Int),
                depot_open = 0, depot_close = Inf, two_opt = true)
        -> (routes::Vector{Vector{Int}}, unrouted::Vector{Int})

Vehicle routing with time windows on a travel-time matrix `T`, where index
1 is the depot and index `i + 1` is stop `i`. Stop `i` carries `kg[i]`,
must start service within `[open[i], close[i]]` (waiting if early) and
takes `service[i]`. Vehicles hold `capacity`, leave at `depot_open` and
return by `depot_close`.

Sequential cheapest insertion (Solomon's I1 with travel-time cost): each
route is seeded with the unrouted stop farthest from the depot, then grows
by the feasible insertion that adds the least travel time, checked in
O(1) per position with latest-start times. Finished routes are improved by
2-opt moves that keep every window. Stops that fit no vehicle are returned
in `unrouted`.
"""
function solve_vrptw(T::AbstractMatrix{<:Real}, kg::AbstractVector{<:Real}, open::AbstractVector{<:Real},
                     close::AbstractVector{<:Real}, service::AbstractVector{<:Real}; capacity::Real,
                     vehicles::Integer = typemax(Int), depot_open::Real = 0.0, depot_close::Real = Inf,
                     two_opt::Bool = true)
    n = length(kg)
    size(T) == (n + 1, n + 1) || throw(ArgumentError("T must be $(n + 1) × $(n + 1)"))
    P = (T = T, kg = kg, open = open, close = close, service = service, cap = Float64(capacity),
         t0 = Float64(depot_open), t1 = Float64(depot_close))
    free = trues(n)
    for i in 1:n
        (kg[i] <= capacity && _route_feasible(P, [i])) || (free[i] = false)
    end
    unrouted = Int[i for i in 1:n if !free[i]]
    routes = Vector{Int}[]
    b = Float64[]
    latest = Float64[]
    while any(free) && length(routes) < vehicles
        seed = 0
        for i in 1:n
            free[i] || continue
            (seed == 0 || T[1, i+1] > T[1, seed+1]) && (seed = i)
        end
        route = [seed]
        free[seed] = false
        load = Float64(kg[seed])
        while true
            _schedule!(b, latest, P, route)
            best, bu, bp = Inf, 0, 0
            k = length(route)
            for u in 1:n
                (free[u] && load + kg[u] <= capacity) || continue
                for p in 0:k
                    prev = p == 0 ? 1 : route[p] + 1
                    next = p == k ? 1 : route[p+1] + 1
                    dep = p == 0 ? P.t0 : b[p] + service[route[p]]
                    bu_ = max(dep + T[prev, u+1], Float64(open[u]))
                    bu_ <= close[u] + 1e-9 || continue
                    an = bu_ + service[u] + T[u+1, next]
                    if p == k
                        an <= P.t1 + 1e-9 || continue
                    else
                        max(an, Float64(open[route[p+1]])) <= latest[p+1] + 1e-9 || continue
                    end
                    Δ = T[prev, u+1] + T[u+1, next] - T[prev, next]
                    if Δ < best - 1e-9
                        best, bu, bp = Δ, u, p
                    end
                end
            end
            bu == 0 && break
            insert!(route, bp + 1, bu)
            free[bu] = false
            load += kg[bu]
        end
        two_opt && _two_opt!(route, P)
        push!(routes, route)
    end
    append!(unrouted, findall(free))
    sort!(unrouted)
    return routes, unrouted
end

# Service start times `b` and latest feasible service starts `latest` along `route`.
function _schedule!(b, latest, P, route)
    k = length(route)
    resize!(b, k)
    resize!(latest, k)
    t, prev = P.t0, 1
    for p in 1:k
        s = route[p]
        b[p] = max(t + P.T[prev, s+1], Float64(P.open[s]))
        t, prev = b[p] + P.service[s], s + 1
    end
    nxt_latest, nxt = P.t1, 1
    for p in k:-1:1
        s = route[p]
        latest[p] = min(Float64(P.close[s]), nxt_latest - P.T[s+1, nxt] - P.service[s])
        nxt_latest, nxt = latest[p], s + 1
    end
    return nothing
end

function _route_feasible(P, route)
    t, prev = P.t0, 1
    for s in route
        t = max(t + P.T[prev, s+1], Float64(P.open[s]))
        t <= P.close[s] + 1e-9 || return false
        t += P.service[s]
        prev = s + 1
    end
    return t + P.T[prev, 1] <= P.t1 + 1e-9
end

"""
    vrptw_route_time(T, route) -> Float64

Driving time of `route` (stop indices, depot = matrix index 1) from the
depot back to the depot.
"""
function vrptw_route_time(T::AbstractMatrix, route::AbstractVector{<:Integer})
    isempty(route) && return 0.0
    c = Float64(T[1, route[1]+1] + T[route[end]+1, 1])
    for p in 1:length(route)-1
        c += T[route[p]+1, route[p+1]+1]
    end
    return c
end

function _two_opt!(route, P; max_passes::Int = 50)
    k = length(route)
    k < 3 && return route
    cost = vrptw_route_time(P.T, route)
    for _ in 1:max_passes
        improved = false
        for i in 1:k-1, j in i+1:k
            reverse!(route, i, j)
            c = vrptw_route_time(P.T, route)
            if c < cost - 1e-9 && _route_feasible(P, route)
                cost = c
                improved = true
            else
                reverse!(route, i, j)
            end
        end
        improved || break
    end
    return route
end

"""
    assign_depots(network, depots, demands) -> Vector{Int}

Index of the nearest depot (straight line between link ends) for each demand.
"""
function assign_depots(net::Network, depots::AbstractVector{FreightDepot}, demands::AbstractVector{FreightDemand})
    dxy = [_link_xy(net, d.link) for d in depots]
    return map(demands) do q
        x, y = _link_xy(net, q.link)
        argmin([hypot(x - a, y - b) for (a, b) in dxy])
    end
end

"""
    plan_freight_tours(network, depots, demands; travel_times = nothing, mode = :car,
                       two_opt = true) -> (tours::Vector{FreightTour}, unrouted::Vector{Int})

Plan each depot's tours with [`solve_vrptw`](@ref) over the demands
assigned to it by [`assign_depots`](@ref), on network travel times taken
at the depot's opening time (free flow when `travel_times` is `nothing`).
At most `depot.vans` tours per depot; `unrouted` lists demand indices no
van could take.
"""
function plan_freight_tours(net::Network, depots::AbstractVector{FreightDepot}, demands::AbstractVector{FreightDemand};
                            travel_times = nothing, mode::Symbol = :car, two_opt::Bool = true)
    owner = assign_depots(net, depots, demands)
    tours = FreightTour[]
    unrouted = Int[]
    for (k, dep) in enumerate(depots)
        idx = findall(==(k), owner)
        isempty(idx) && continue
        links = unique(vcat(dep.link, Int32[demands[i].link for i in idx]))
        pos = Dict(l => i for (i, l) in enumerate(links))
        M = travel_time_matrix(net, links, dep.open; travel_times, mode)
        m = [pos[dep.link]; [pos[demands[i].link] for i in idx]]
        T = M[m, m]
        qs = demands[idx]
        routes, un = solve_vrptw(T, [q.kg for q in qs], [q.open for q in qs], [q.close for q in qs],
                                 [q.service_s for q in qs]; capacity = dep.payload_kg, vehicles = dep.vans,
                                 depot_open = dep.open, depot_close = dep.close, two_opt)
        append!(unrouted, idx[un])
        P = (T = T, open = [q.open for q in qs], service = [q.service_s for q in qs], close = [q.close for q in qs],
             t0 = dep.open, t1 = dep.close)
        b, latest = Float64[], Float64[]
        for r in routes
            _schedule!(b, latest, P, r)
            back = b[end] + qs[r[end]].service_s + T[r[end]+1, 1]
            push!(tours, FreightTour(k, Int32.(idx[r]), copy(b), back, sum(q.kg for q in qs[r]),
                                     vrptw_route_time(T, r)))
        end
    end
    return tours, sort!(unrouted)
end

# --- execution ------------------------------------------------------------------

"""
    FreightFleet(network, depots, demands, tours; double_parking = false,
                 double_parking_factor = 0.5, mode = :car)

Controller that drives one van per [`FreightTour`](@ref): from the depot
to each stop (`DriveTo`), waiting for the window to open (`Stop` tag
`:wait`), serving (`Stop` tag `:deliver`), and back to the depot, where the
van retires. Add the vans with [`add_freight_vans!`](@ref).

Stops are off the lane. With `double_parking = true` the link a van serves
from has its outflow capacity multiplied by `double_parking_factor` while
any van stands there, as when vans double-park on a street (the capacity
factor `:double_parking`, which stacks with other keyed factors).

Events: `ControllerEvent` `:delivery` with `(demand, late_s)` and
`:depot_return` with `(tour,)`.
"""
mutable struct FreightFleet <: VehicleController
    net::Network
    depots::Vector{FreightDepot}
    demands::Vector{FreightDemand}
    tours::Vector{FreightTour}
    mode::Symbol
    double_parking::Bool
    double_parking_factor::Float64
    vehicles::Vector{Int32}
    vindex::Dict{Int32,Int}
    pos::Vector{Int}
    phase::Vector{Symbol}
    arrival::Vector{Float64}
    service_start::Vector{Float64}
    km::Vector{Float64}
    returned::Vector{Float64}
    blocked::Dict{Int32,Int}
end

function FreightFleet(net::Network, depots::AbstractVector{FreightDepot}, demands::AbstractVector{FreightDemand},
                      tours::AbstractVector{FreightTour}; double_parking::Bool = false,
                      double_parking_factor::Real = 0.5, mode::Symbol = :car)
    0 < double_parking_factor <= 1 || throw(ArgumentError("double_parking_factor must be in (0, 1]"))
    n = length(tours)
    return FreightFleet(net, collect(depots), collect(demands), collect(tours), mode, double_parking,
                        Float64(double_parking_factor), Int32[], Dict{Int32,Int}(), ones(Int, n), fill(:next, n),
                        fill(NaN, length(demands)), fill(NaN, length(demands)), zeros(n), fill(NaN, n),
                        Dict{Int32,Int}())
end

"""
    add_freight_vans!(sim, fleet; vehicle_type = FREIGHT_VAN) -> Vector{Int32}

Add one van per tour of `fleet`, starting at its depot when the depot
opens, and meter its vehicle-km. Returns the vehicle ids (tour order).
"""
function add_freight_vans!(sim::QSim, f::FreightFleet; vehicle_type::VehicleType = FREIGHT_VAN)
    isempty(f.vehicles) || throw(ArgumentError("fleet already has vans"))
    for (k, tour) in enumerate(f.tours)
        dep = f.depots[tour.depot]
        v = add_dynamic_vehicle!(sim, f, vehicle_type; start_link = dep.link,
                                 start_time = max(dep.open, sim_time(sim)), mode = f.mode)
        push!(f.vehicles, v)
        f.vindex[v] = k
    end
    subscribe!(sim.bus, _KmMeter(f.net, f))
    return copy(f.vehicles)
end

_add_km!(f::FreightFleet, v::Int32, km) = (k = get(f.vindex, v, 0); k > 0 && (f.km[k] += km); nothing)

function on_idle(f::FreightFleet, sim, v, t)
    k = f.vindex[v]
    tour = f.tours[k]
    ph = f.phase[k]
    if ph === :arrived
        d = f.demands[tour.stops[f.pos[k]]]
        if t < d.open - 1e-9
            f.phase[k] = :waiting
            return Stop(d.open - t; tag = :wait)
        end
        ph = :ready
    end
    if ph === :ready
        q = tour.stops[f.pos[k]]
        f.service_start[q] = t
        f.phase[k] = :serving
        f.double_parking && _block!(f, sim, vehicle_link(sim, v))
        return Stop(f.demands[q].service_s; tag = :deliver)
    elseif ph === :next
        if f.pos[k] <= length(tour.stops)
            f.phase[k] = :to_stop
            return DriveTo(f.demands[tour.stops[f.pos[k]]].link)
        end
        f.phase[k] = :to_depot
        return DriveTo(f.depots[tour.depot].link)
    elseif ph === :done
        return Retire()
    end
    return nothing
end

function on_arrival(f::FreightFleet, sim, v, link, t)
    k = f.vindex[v]
    if f.phase[k] === :to_stop
        f.phase[k] = :arrived
        f.arrival[f.tours[k].stops[f.pos[k]]] = t
    elseif f.phase[k] === :to_depot
        f.phase[k] = :done
        f.returned[k] = t
        emit!(sim, ControllerEvent(t, v, :depot_return, (tour = k,)))
    end
    return nothing
end

function on_stop_end(f::FreightFleet, sim, v, tag, t)
    k = f.vindex[v]
    if tag === :wait
        f.phase[k] = :ready
    elseif tag === :deliver
        q = f.tours[k].stops[f.pos[k]]
        f.double_parking && _unblock!(f, sim, vehicle_link(sim, v))
        emit!(sim, ControllerEvent(t, v, :delivery, (demand = Int(f.demands[q].id),
                                                     late_s = max(0.0, f.service_start[q] - f.demands[q].close))))
        f.pos[k] += 1
        f.phase[k] = :next
    end
    return nothing
end

function _block!(f::FreightFleet, sim, l::Int32)
    n = get(f.blocked, l, 0) + 1
    f.blocked[l] = n
    n == 1 && push_capacity_factor!(sim, l, :double_parking, f.double_parking_factor)
    return nothing
end

function _unblock!(f::FreightFleet, sim, l::Int32)
    n = f.blocked[l] - 1
    if n == 0
        delete!(f.blocked, l)
        pop_capacity_factor!(sim, l, :double_parking)
    else
        f.blocked[l] = n
    end
    return nothing
end

"""
    freight_kpis(fleet) -> NamedTuple

`vans`, `stops_planned`, `delivered`, `on_time`, `late`, `on_time_rate`
(of delivered), `mean_late_min` (over late ones), `vehicle_km`,
`km_per_van`, `stops_per_van`, `returned` (vans back at the depot) and
`mean_tour_h` (depot open to return, returned vans).
"""
function freight_kpis(f::FreightFleet)
    planned = reduce(vcat, (t.stops for t in f.tours); init = Int32[])
    delivered = [q for q in planned if !isnan(f.service_start[q])]
    lateness = [f.service_start[q] - f.demands[q].close for q in delivered]
    late = count(>(1e-9), lateness)
    nv = length(f.tours)
    back = findall(!isnan, f.returned)
    return (vans = nv, stops_planned = length(planned), delivered = length(delivered),
            on_time = length(delivered) - late, late = late,
            on_time_rate = isempty(delivered) ? NaN : (length(delivered) - late) / length(delivered),
            mean_late_min = late == 0 ? 0.0 : sum(x for x in lateness if x > 1e-9) / late / 60,
            vehicle_km = sum(f.km; init = 0.0), km_per_van = nv == 0 ? NaN : sum(f.km) / nv,
            stops_per_van = nv == 0 ? NaN : length(planned) / nv, returned = length(back),
            mean_tour_h = isempty(back) ? NaN :
                          _mean([f.returned[k] - f.depots[f.tours[k].depot].open for k in back]) / 3600)
end
