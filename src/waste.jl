export WASTE_FRACTIONS, BinSensor, Bin, Truck, Sector, waste_truck_type
export WasteGeneration, PresenceGeneration, ProfileGeneration, DEFAULT_ACTIVITY_WEIGHTS
export generate!, calibrate!, presence_rate, profile_kg
export WasteStrategy, FixedRounds, ThresholdDispatch, PredictiveDispatch, dispatch!
export WasteSystem, add_waste_system!, forecast_fill, fill_fraction, bin_reading
export WasteStats, waste_summary, parish_summary, write_waste_csv
export nearest_neighbour_tour, two_opt!, savings_routes, path_cost, fixed_rounds, travel_matrix

"Waste fractions a [`Bin`](@ref) or [`Truck`](@ref) can hold."
const WASTE_FRACTIONS = (:mixed, :paper, :plastic, :glass, :organic)

# --- bins and sensors ---------------------------------------------------------

"""
    BinSensor(; period = 900, noise = 0.03, step = 0.05, fail_rate = 0, prior_rate = 0)

Fill-level sensor of a [`Bin`](@ref). Every `period` seconds it reports the
fill fraction plus Gaussian noise of standard deviation `noise`, rounded to
multiples of `step` and clamped to `[0, 1]`. It fails for good (until the
bin is next serviced) at `fail_rate` failures per second. `period = Inf`
means no sensor.

The dispatcher only sees these reports. It forecasts fill as the last
reading plus `rate × elapsed`. `rate` starts at `prior_rate` (fraction per
second). Once the readings since the last service span `min_window`
seconds, it is their least-squares slope, blended with `prior_rate` by
weight `span / 86400` (capped at 1) when `prior_rate > 0`, so a few hours
of a daily cycle don't dominate. At each service the truck weighs the
bin, and `prior_rate` becomes the fill fraction over the time since the
previous service.
"""
mutable struct BinSensor
    period::Float64
    noise::Float64
    step::Float64
    fail_rate::Float64
    min_window::Float64
    prior_rate::Float64
    failed::Bool
    next_report::Float64
    reading::Float64
    t_reading::Float64
    rate::Float64
    cycle_time::Float64
    sums::NTuple{5,Float64}
end
BinSensor(; period::Real = 900.0, noise::Real = 0.03, step::Real = 0.05, fail_rate::Real = 0.0,
          min_window::Real = 3 * 3600.0, prior_rate::Real = 0.0, offset::Real = 0.0) =
    BinSensor(period, noise, step, fail_rate, min_window, prior_rate, false, offset, NaN, NaN, prior_rate, NaN,
              (0.0, 0.0, 0.0, 0.0, 0.0))

# Readings of the current cycle as sums (n, Σx, Σr, Σx², Σxr), x = time since the cycle start.
function _add_reading!(s::BinSensor, t::Float64, r::Float64)
    isnan(s.cycle_time) && (s.cycle_time = t)
    x = t - s.cycle_time
    n, sx, sr, sxx, sxr = s.sums
    s.sums = (n + 1, sx + x, sr + r, sxx + x * x, sxr + x * r)
    n, sx, sr, sxx, sxr = s.sums
    if x >= s.min_window && n >= 2
        den = n * sxx - sx * sx
        if den > 0
            slope = max(0.0, (n * sxr - sx * sr) / den)
            w = s.prior_rate > 0 ? min(1.0, x / 86400) : 1.0
            s.rate = w * slope + (1 - w) * s.prior_rate
        end
    end
    return nothing
end

"""
    Bin(name, link; fraction = :mixed, capacity_l = 1100, density = 0.12, capacity_kg,
        fill = 0, parish = "", x = NaN, y = NaN, sensor = BinSensor())

A waste container at the end of `link` (id). Capacity is `capacity_l`
litres of waste at `density` kg/L unless `capacity_kg` is given; `fill` is
in kg. Waste that arrives when the bin is full is counted in `overflow_kg`
(litter around it) and never collected. `x, y` default to the link midpoint.
"""
mutable struct Bin
    id::Int32
    name::String
    link::Int32
    fraction::Symbol
    capacity_l::Float64
    capacity_kg::Float64
    fill::Float64
    overflow_kg::Float64
    overflowing::Bool
    overflow_since::Float64
    overflow_s::Float64
    parish::String
    x::Float64
    y::Float64
    sensor::BinSensor
    last_service::Float64
    received::Float64
end

function Bin(name::AbstractString, link::Integer; fraction::Symbol = :mixed, capacity_l::Real = 1100.0,
             density::Real = 0.12, capacity_kg::Real = capacity_l * density, fill::Real = 0.0,
             parish::AbstractString = "", x::Real = NaN, y::Real = NaN, sensor::BinSensor = BinSensor())
    fraction in WASTE_FRACTIONS || throw(ArgumentError("unknown fraction $(repr(fraction)); known: $WASTE_FRACTIONS"))
    capacity_kg > 0 || throw(ArgumentError("bin $name: capacity must be > 0"))
    0 <= fill <= capacity_kg || throw(ArgumentError("bin $name: fill must be in [0, capacity]"))
    return Bin(0, String(name), Int32(link), fraction, capacity_l, capacity_kg, fill, 0.0, false, NaN, 0.0,
               String(parish), x, y, sensor, NaN, 0.0)
end

"Fill of `bin` as a fraction of its capacity (true state, not the sensor's)."
fill_fraction(b::Bin) = b.fill / b.capacity_kg

"Last sensor (or crew) report of `bin`: `(fraction, time)`, `(NaN, NaN)` before the first."
bin_reading(b::Bin) = (b.sensor.reading, b.sensor.t_reading)

"""
    forecast_fill(bin, t) -> Float64

Fill fraction of `bin` at time `t` as the dispatcher predicts it from the
sensor reports (see [`BinSensor`](@ref)). Without any report it is
`prior_rate × (t - last_service)` (0 if the bin was never serviced).
"""
function forecast_fill(b::Bin, t::Real)
    s = b.sensor
    if isnan(s.reading)
        return isnan(b.last_service) ? 0.0 : s.prior_rate * max(0.0, t - b.last_service)
    end
    return s.reading + s.rate * max(0.0, t - s.t_reading)
end

function _sensor_report!(b::Bin, t::Float64, rng::AbstractRNG)
    s = b.sensor
    s.next_report = t + s.period
    s.failed && return false
    if s.fail_rate > 0 && rand(rng) < -expm1(-s.fail_rate * s.period)
        s.failed = true
        return false
    end
    x = fill_fraction(b) + (s.noise > 0 ? s.noise * randn(rng) : 0.0)
    r = s.step > 0 ? round(x / s.step) * s.step : x
    r = clamp(r, 0.0, 1.0)
    _add_reading!(s, t, r)
    s.reading, s.t_reading = r, t
    return true
end

function _sensor_serviced!(b::Bin, t::Float64, frac::Float64)
    s = b.sensor
    if !isnan(s.cycle_time) && t - s.cycle_time >= s.min_window
        s.prior_rate = frac / (t - s.cycle_time)
    end
    s.rate = s.prior_rate
    s.failed = false
    s.reading, s.t_reading = fill_fraction(b), t
    s.cycle_time = t
    s.sums = (0.0, 0.0, 0.0, 0.0, 0.0)
    _add_reading!(s, t, s.reading)
    return nothing
end

# --- trucks -------------------------------------------------------------------

"""
    waste_truck_type(; pce = 2.5, max_speed_mps = 22.2) -> VehicleType

Vehicle type `:truck` for refuse collection vehicles. In a population
sample of fraction `f` with capacities scaled by `f`, pass `pce = 2.5f` so
that one simulated truck weighs on traffic like one real truck.
"""
waste_truck_type(; pce::Real = 2.5, max_speed_mps::Real = 22.2) =
    VehicleType(:truck; capacity = 3, pce, max_speed_mps, length_m = 10.0)

"""
    Truck(name; depot, unload, fraction = :mixed, capacity_kg = 10_000, service_s = 45,
          unload_s = 900, unload_extra_m = 0, shifts = [(21h, 29h)], max_shift_s = 8h,
          full_fraction = 0.95, vehicle_type = waste_truck_type())

A refuse collection vehicle. `capacity_kg` is the compacted payload (a
22 m³ rear loader at about 450 kg/m³ carries about 10 t). It starts parked
at the end of link `depot`, collects bins of `fraction` (taking `service_s`
seconds per bin), and empties at link `unload`, where it stands
`unload_s` seconds; for a plant off the network, put the transfer drive in
`unload_s` and its length (both ways) in `unload_extra_m`. It heads to
unload once `full_fraction` of the capacity is used.

`shifts` are daily windows `(start, end)` in seconds since midnight (`end`
may pass 86400); a shift lasts at most `max_shift_s`. Outside its shifts a
truck is parked at the depot.
"""
mutable struct Truck
    id::Int32
    name::String
    vehicle::Int32
    vehicle_type::VehicleType
    fraction::Symbol
    capacity_kg::Float64
    depot::Int32
    unload::Int32
    service_s::Float64
    unload_s::Float64
    unload_extra_m::Float64
    shifts::Vector{Tuple{Float64,Float64}}
    max_shift_s::Float64
    full_fraction::Float64
    load::Float64
    doing::Symbol
    target::Int32
    route::Vector{Int32}
    on_shift::Bool
    ending::Bool
    shift_end::Float64
    next_start::Float64
    out::Bool
    out_since::Float64
    sector::Int
    wait_since::Float64
    flush::Bool
end

function Truck(name::AbstractString; depot::Integer, unload::Integer, fraction::Symbol = :mixed,
               capacity_kg::Real = 10_000.0, service_s::Real = 45.0, unload_s::Real = 900.0,
               unload_extra_m::Real = 0.0, shifts = [(21 * 3600.0, 29 * 3600.0)], max_shift_s::Real = 8 * 3600.0,
               full_fraction::Real = 0.95, vehicle_type::VehicleType = waste_truck_type())
    fraction in WASTE_FRACTIONS || throw(ArgumentError("unknown fraction $(repr(fraction))"))
    capacity_kg > 0 || throw(ArgumentError("truck $name: capacity must be > 0"))
    0 < full_fraction <= 1 || throw(ArgumentError("full_fraction must be in (0, 1]"))
    sh = Tuple{Float64,Float64}[(Float64(a), Float64(b)) for (a, b) in shifts]
    all(((a, b),) -> b > a, sh) || throw(ArgumentError("truck $name: every shift must end after it starts"))
    return Truck(0, String(name), 0, vehicle_type, fraction, capacity_kg, Int32(depot), Int32(unload), service_s,
                 unload_s, unload_extra_m, sh, max_shift_s, full_fraction, 0.0, :parked, 0, Int32[], false, false,
                 NaN, NaN, false, NaN, 0, NaN, false)
end

"""
    Sector(name, bins, trucks)

A collection area: bin and truck indices (into the [`WasteSystem`](@ref)'s
vectors) planned together. Trucks only collect bins of their sector.
"""
struct Sector
    name::String
    bins::Vector{Int32}
    trucks::Vector{Int32}
end
Sector(name::AbstractString, bins, trucks) = Sector(String(name), Vector{Int32}(bins), Vector{Int32}(trucks))

# Earliest window start >= t (or containing nothing earlier than t).
function _next_shift_start(tr::Truck, t::Float64)
    best = Inf
    d0 = floor(t / 86400) - 1
    for d in d0:d0+2, (a, _) in tr.shifts
        s = d * 86400 + a
        s >= t - 1e-9 && (best = min(best, s))
    end
    return best
end

function _shift_end_for(tr::Truck, start::Float64)
    sod = mod(start, 86400.0)
    for (a, b) in tr.shifts
        abs(mod(a, 86400.0) - sod) < 1e-6 && return start + min(b - a, tr.max_shift_s)
    end
    return start + tr.max_shift_s
end

# --- waste generation -----------------------------------------------------------

"Supertype of the models that decide how much waste each link produces over time."
abstract type WasteGeneration end

"""
Relative waste output per person-second at an activity, by activity type.
Homes produce the most; the absolute rate comes from [`calibrate!`](@ref).
"""
const DEFAULT_ACTIVITY_WEIGHTS = Dict(:home => 1.0, :work => 0.3, :school => 0.2, :shop => 0.4,
                                      :leisure => 0.3, :errand => 0.3)

"""
    PresenceGeneration(network, population; weights = DEFAULT_ACTIVITY_WEIGHTS, rate = 0,
                       scale = 1, links = nothing, start_time = 0)

Waste driven by who is where. An event handler (subscribe it to the
simulation's bus; [`add_waste_system!`](@ref) does) that keeps, per link,
the persons at activities there, weighted by `weights[type]` (types not
listed weigh 0). A link produces `rate × scale × Σ weights` kg/s. `scale`
is the number of real persons per simulated person (`1 / sample`). Only
links where `links[l]` is true produce waste (default: all).

Persons start at the first activity of their selected plan. Set `rate`
with [`calibrate!`](@ref).
"""
mutable struct PresenceGeneration <: WasteGeneration
    weights::Dict{Symbol,Float64}
    rate::Float64
    scale::Float64
    counted::BitVector
    W::Vector{Float64}
    acc::Vector{Float64}
    last::Vector{Float64}
    active::Vector{Int32}
    is_active::BitVector
    link_ws::Vector{Float64}
    n_type::Dict{Symbol,Float64}
    ps_type::Dict{Symbol,Float64}
    t_type::Float64
    t_flush::Float64
end

function PresenceGeneration(net::Network, pop::Population; weights = DEFAULT_ACTIVITY_WEIGHTS, rate::Real = 0.0,
                            scale::Real = 1.0, links = nothing, start_time::Real = 0.0)
    n = num_links(net)
    counted = links === nothing ? trues(n) : BitVector(links)
    length(counted) == n || throw(ArgumentError("links must have one entry per network link"))
    t0 = Float64(start_time)
    g = PresenceGeneration(Dict{Symbol,Float64}(weights), rate, scale, counted, zeros(n), zeros(n), fill(t0, n),
                           Int32[], falses(n), zeros(n), Dict{Symbol,Float64}(), Dict{Symbol,Float64}(), t0, t0)
    for p in pop.persons
        isempty(p.plans) && continue
        a = selected_plan(p).elements[1]
        a isa Activity && _presence!(g, a.link, a.type, 1.0, t0)
    end
    return g
end

function _presence!(g::PresenceGeneration, l::Int32, type::Symbol, sign::Float64, t::Float64)
    g.counted[l] || return nothing
    _type_integrate!(g, t)
    g.n_type[type] = get(g.n_type, type, 0.0) + sign
    w = get(g.weights, type, 0.0)
    w == 0 && return nothing
    @inbounds begin
        g.acc[l] += g.W[l] * (t - g.last[l])
        g.last[l] = t
        g.W[l] = max(0.0, g.W[l] + sign * w)
        if !g.is_active[l]
            g.is_active[l] = true
            push!(g.active, l)
        end
    end
    return nothing
end

function _type_integrate!(g::PresenceGeneration, t::Float64)
    dt = t - g.t_type
    if dt > 0
        for (k, n) in g.n_type
            g.ps_type[k] = get(g.ps_type, k, 0.0) + n * dt
        end
        g.t_type = t
    end
    return nothing
end

handle!(g::PresenceGeneration, e::ActivityStart) = _presence!(g, e.link, e.acttype, 1.0, e.time)
handle!(g::PresenceGeneration, e::ActivityEnd) = _presence!(g, e.link, e.acttype, -1.0, e.time)

"""
    generate!(f, generation, t)

Report the waste produced since the previous call (or the start) up to
time `t` as calls `f(link, kg)`, one per producing link.
"""
function generate!(f, g::PresenceGeneration, t::Real)
    t = Float64(t)
    _type_integrate!(g, t)
    k = g.rate * g.scale
    i = 1
    @inbounds while i <= length(g.active)
        l = g.active[i]
        ws = g.acc[l] + g.W[l] * (t - g.last[l])
        g.acc[l] = 0.0
        g.last[l] = t
        g.link_ws[l] += ws
        ws > 0 && k > 0 && f(l, k * ws)
        if g.W[l] == 0
            g.is_active[l] = false
            g.active[i] = g.active[end]
            pop!(g.active)
        else
            i += 1
        end
    end
    g.t_flush = t
    return nothing
end

"""
    presence_rate(weights, person_seconds, kg_per_day; scale = 1) -> Float64

The kg per weighted person-second that makes persons spending
`person_seconds[type]` seconds a day at each activity type (summed over the
simulated persons) produce `kg_per_day` in total, with each simulated
person standing for `scale` real ones.
"""
function presence_rate(weights, person_seconds, kg_per_day::Real; scale::Real = 1.0)
    ws = sum((get(weights, k, 0.0) * v for (k, v) in person_seconds); init = 0.0)
    ws > 0 || throw(ArgumentError("no weighted presence to calibrate against"))
    return kg_per_day / (scale * ws)
end

"""
    calibrate!(generation::PresenceGeneration, kg_per_day; person_seconds = generation.ps_type) -> generation

Set the rate so that a day with `person_seconds` (by activity type, on
counted links; default: what the generation has recorded so far, which
should span exactly one day) produces `kg_per_day`.
"""
function calibrate!(g::PresenceGeneration, kg_per_day::Real; person_seconds = g.ps_type)
    g.rate = presence_rate(g.weights, person_seconds, kg_per_day; scale = g.scale)
    return g
end

"""
    profile_kg(population, kg_per_capita_day, t0, t1; amplitude = 0.5, t_peak = 72000) -> Float64

Waste of `population` residents between `t0` and `t1` under dyad-city's
diurnal profile `m(t) = P·kg/86400·(1 + a·cos(2π(t - t_peak)/86400))`,
integrated exactly. Over any whole day it is `P·kg`.
"""
function profile_kg(P::Real, kg::Real, t0::Real, t1::Real; amplitude::Real = 0.5, t_peak::Real = 20 * 3600.0)
    ω = 2π / 86400
    return P * kg / 86400 * ((t1 - t0) + amplitude / ω * (sin(ω * (t1 - t_peak)) - sin(ω * (t0 - t_peak))))
end

"""
    ProfileGeneration(links, population; kg_per_capita_day = 1.42766, amplitude = 0.5,
                      t_peak = 72000, start_time = 0)

Waste without persons: link `links[i]` has `population[i]` residents who
produce waste along [`profile_kg`](@ref) (peak at 20:00).
"""
mutable struct ProfileGeneration <: WasteGeneration
    links::Vector{Int32}
    population::Vector{Float64}
    kg_per_capita_day::Float64
    amplitude::Float64
    t_peak::Float64
    last::Float64
end
function ProfileGeneration(links, population; kg_per_capita_day::Real = 1.42766, amplitude::Real = 0.5,
                           t_peak::Real = 20 * 3600.0, start_time::Real = 0.0)
    length(links) == length(population) || throw(ArgumentError("links and population differ in length"))
    return ProfileGeneration(Vector{Int32}(links), Vector{Float64}(population), kg_per_capita_day, amplitude, t_peak,
                             start_time)
end

function generate!(f, g::ProfileGeneration, t::Real)
    t = Float64(t)
    t > g.last || return nothing
    unit = profile_kg(1.0, g.kg_per_capita_day, g.last, t; amplitude = g.amplitude, t_peak = g.t_peak)
    for (l, p) in zip(g.links, g.population)
        p > 0 && f(l, p * unit)
    end
    g.last = t
    return nothing
end

# --- travel times ---------------------------------------------------------------

# Time from leaving the end of link `src` at `t0` to reaching the end of
# each link in `targets`; Inf when unreachable. One Dijkstra, stopped once
# every target's upstream node is settled.
function _travel_from(r::Router, src::Int32, targets::AbstractVector{Int32}, t0::Float64, tt, mode::Symbol)
    links = r.net.links
    ff = r.freeflow
    out = fill(Inf, length(targets))
    stamp = _next_stamp!(r)
    arr, seen, done = r.arr, r.seen, r.done
    want = Set{Int32}()
    for b in targets
        b == src || push!(want, links[b].from)
    end
    remaining = length(want)
    empty!(r.heap_key)
    empty!(r.heap_node)
    source = links[src].to
    @inbounds arr[source] = t0
    @inbounds seen[source] = stamp
    _heap_push!(r, t0, source)
    mask = _mask(r, mode)
    while remaining > 0 && !isempty(r.heap_key)
        u = _heap_pop!(r)
        @inbounds done[u] == stamp && continue
        @inbounds done[u] = stamp
        u in want && (remaining -= 1)
        @inbounds tu = arr[u]
        @inbounds for j in r.out_ptr[u]:(r.out_ptr[u+1]-1)
            l = r.out_link[j]
            mask[l] || continue
            v = r.link_to[l]
            done[v] == stamp && continue
            tv = tu + link_travel_time(tt, ff, l, tu)
            if seen[v] != stamp || tv < arr[v]
                seen[v] = stamp
                arr[v] = tv
                _heap_push!(r, tv, v)
            end
        end
    end
    @inbounds for (i, b) in enumerate(targets)
        if b == src
            out[i] = 0.0
        else
            n = links[b].from
            done[n] == stamp && (out[i] = arr[n] - t0 + link_travel_time(tt, ff, b, arr[n]))
        end
    end
    return out
end

# Time from each node to the end of link `dst`, with link times frozen at `t`.
function _travel_to(r::Router, dst::Int32, t::Float64, tt, mode::Symbol)
    net = r.net
    nn = num_nodes(net)
    d = fill(Inf, nn)
    target = net.links[dst].from
    d[target] = link_travel_time(tt, r.freeflow, dst, t)
    heap = BinaryMinHeap{Tuple{Float64,Int32}}()
    push!(heap, (d[target], target))
    mask = _mask(r, mode)
    while !isempty(heap)
        du, u = pop!(heap)
        du > d[u] && continue
        for l in net.in_links[u]
            mask[l] || continue
            v = net.links[l].from
            dv = du + link_travel_time(tt, r.freeflow, l, t)
            if dv < d[v]
                d[v] = dv
                push!(heap, (dv, v))
            end
        end
    end
    return d
end

"""
    travel_matrix(router, links, t; travel_times = nothing, mode = :car) -> Matrix{Float64}

`M[i, j]` = time from the end of `links[i]` to the end of `links[j]`
leaving at `t` (0 on the diagonal and between equal links). One
one-to-many search per row.
"""
function travel_matrix(r::Router, links::AbstractVector{<:Integer}, t::Real; travel_times = nothing, mode::Symbol = :car)
    L = Vector{Int32}(links)
    n = length(L)
    M = zeros(n, n)
    uniq = unique(L)
    pos = Dict(l => i for (i, l) in enumerate(uniq))
    rows = Dict{Int32,Vector{Float64}}()
    for l in uniq
        rows[l] = _travel_from(r, l, uniq, Float64(t), travel_times, mode)
    end
    for i in 1:n, j in 1:n
        M[i, j] = rows[L[i]][pos[L[j]]]
    end
    return M
end

# --- routing heuristics ---------------------------------------------------------

"""
    path_cost(D, seq) -> Float64

Sum of `D[seq[k], seq[k+1]]` along the sequence of indices `seq`.
"""
path_cost(D::AbstractMatrix, seq::AbstractVector{<:Integer}) =
    sum((D[seq[k], seq[k+1]] for k in 1:length(seq)-1); init = 0.0)

"""
    nearest_neighbour_tour(D, start, nodes) -> Vector{Int}

Order `nodes` (indices into the cost matrix `D`) by repeatedly going to the
cheapest unvisited one, starting from `start` (not included in the result).
"""
function nearest_neighbour_tour(D::AbstractMatrix, start::Integer, nodes::AbstractVector{<:Integer})
    left = collect(Int, nodes)
    order = Int[]
    cur = Int(start)
    while !isempty(left)
        k = argmin(i -> D[cur, left[i]], eachindex(left))
        cur = left[k]
        push!(order, cur)
        deleteat!(left, k)
    end
    return order
end

"""
    two_opt!(seq, D; max_passes = 50) -> seq

Improve the path `seq` (indices into `D`) by 2-opt moves that reverse an
inner segment; `seq[1]` and `seq[end]` stay fixed (repeat the depot at both
ends for a closed tour). Costs may be asymmetric. Stops when no move
improves or after `max_passes` passes.
"""
function two_opt!(seq::AbstractVector{<:Integer}, D::AbstractMatrix; max_passes::Integer = 50)
    n = length(seq)
    n < 4 && return seq
    fwd = zeros(n)
    bwd = zeros(n)
    for _ in 1:max_passes
        # fwd[k] = cost of seq[1..k] forwards; bwd[k] = same edges driven backwards.
        for k in 2:n
            fwd[k] = fwd[k-1] + D[seq[k-1], seq[k]]
            bwd[k] = bwd[k-1] + D[seq[k], seq[k-1]]
        end
        improved = false
        best = -1e-9
        bi = bj = 0
        @inbounds for i in 2:n-2, j in i+1:n-1
            a, b, c, d = seq[i-1], seq[i], seq[j], seq[j+1]
            old = D[a, b] + (fwd[j] - fwd[i]) + D[c, d]
            new = D[a, c] + (bwd[j] - bwd[i]) + D[b, d]
            Δ = new - old
            if Δ < best
                best, bi, bj = Δ, i, j
            end
        end
        if bi > 0
            reverse!(seq, bi, bj)
            improved = true
        end
        improved || break
    end
    return seq
end

"""
    savings_routes(D, demand, capacity; start, finish = start, max_cost = Inf,
                   service = zeros) -> Vector{Vector{Int}}

Clarke–Wright savings for the capacitated routing problem on the cost
matrix `D`. Every customer `i` (indices with `demand[i] > 0` other than
`start`/`finish`) ends up on one route `start → … → finish` whose demand is
at most `capacity` and whose cost plus `service` times is at most
`max_cost`. Asymmetric costs are fine. Customers whose demand alone exceeds
`capacity` get a route of their own.
"""
function savings_routes(D::AbstractMatrix, demand::AbstractVector, capacity::Real; start::Integer,
                        finish::Integer = start, max_cost::Real = Inf, service = zeros(length(demand)))
    custs = [i for i in eachindex(demand) if demand[i] > 0 && i != start && i != finish]
    route_of = Dict{Int,Int}()
    routes = Dict{Int,Vector{Int}}()
    load = Dict{Int,Float64}()
    cost = Dict{Int,Float64}()
    for (k, i) in enumerate(custs)
        routes[k] = [i]
        route_of[i] = k
        load[k] = demand[i]
        cost[k] = D[start, i] + service[i] + D[i, finish]
    end
    sav = Tuple{Float64,Int,Int}[]
    for i in custs, j in custs
        i == j && continue
        s = D[i, finish] + D[start, j] - D[i, j]
        s > 0 && push!(sav, (s, i, j))
    end
    sort!(sav; by = x -> (-x[1], x[2], x[3]))
    for (s, i, j) in sav
        ri, rj = route_of[i], route_of[j]
        ri == rj && continue
        last(routes[ri]) == i && first(routes[rj]) == j || continue
        load[ri] + load[rj] <= capacity + 1e-9 || continue
        c = cost[ri] + cost[rj] - s
        c <= max_cost + 1e-9 || continue
        append!(routes[ri], routes[rj])
        for x in routes[rj]
            route_of[x] = ri
        end
        load[ri] += load[rj]
        cost[ri] = c
        delete!(routes, rj)
    end
    return [routes[k] for k in sort!(collect(keys(routes)))]
end

# --- strategies -------------------------------------------------------------------

"""
Supertype of collection strategies: [`FixedRounds`](@ref),
[`ThresholdDispatch`](@ref), [`PredictiveDispatch`](@ref).

A strategy may define `dispatch_interval(s)` (seconds between
[`dispatch!`](@ref) calls, `Inf` for none), `shift_started!(s, sys, sim,
trucks, t)` and `truck_free!(s, sys, sim, truck, t)` (an on-shift truck has
an empty route). Trucks pop bins from `truck.route` in order.
"""
abstract type WasteStrategy end

"""
    dispatch!(strategy, sys, sim, t)

Periodic planning call of a [`WasteStrategy`](@ref), every
`dispatch_interval(strategy)` seconds.
"""
dispatch!(::WasteStrategy, sys, sim, t) = nothing
dispatch_interval(::WasteStrategy) = Inf
shift_started!(::WasteStrategy, sys, sim, trucks, t) = nothing
truck_free!(::WasteStrategy, sys, sim, truck, t) = nothing

"""
    FixedRounds(; rounds = Dict{Int,Vector{Int}}())

The status quo: every shift, each truck visits its fixed ordered list of
bins whatever their fill. `rounds[truck] = bins` (indices); when empty they
are built at the first shift start with [`fixed_rounds`](@ref).
"""
mutable struct FixedRounds <: WasteStrategy
    rounds::Dict{Int32,Vector{Int32}}
end
FixedRounds(; rounds = Dict{Int32,Vector{Int32}}()) =
    FixedRounds(Dict{Int32,Vector{Int32}}(Int32(k) => Vector{Int32}(v) for (k, v) in rounds))

function shift_started!(s::FixedRounds, sys, sim, trucks, t)
    isempty(s.rounds) && merge!(s.rounds, fixed_rounds(sys, sim; t))
    for tr in trucks
        tr.route = copy(get(s.rounds, tr.id, Int32[]))
    end
    return nothing
end

"""
Strategies that read the sensors and route trucks to the bins that need it,
re-planning every `interval` seconds.
"""
abstract type DispatchStrategy <: WasteStrategy end
dispatch_interval(s::DispatchStrategy) = s.interval

"""
    ThresholdDispatch(; threshold = 0.75, lookahead = 7200, interval = 600, min_revisit = 4h)

Smart collection: every `interval` seconds, bins whose forecast fill
([`forecast_fill`](@ref)) `lookahead` seconds ahead reaches `threshold` are
routed. At a shift start, trucks at the depot share them by Clarke–Wright
savings; afterwards new bins go into the cheapest feasible place of an
existing route, or form a new trip (cheapest insertion) for a free truck.
Routes are 2-opt'ed and respect truck capacity and shift end on the
network travel times.
"""
Base.@kwdef mutable struct ThresholdDispatch <: DispatchStrategy
    threshold::Float64 = 0.75
    lookahead::Float64 = 2 * 3600.0
    interval::Float64 = 600.0
    min_revisit::Float64 = 4 * 3600.0
end

"""
    PredictiveDispatch(; overflow_level = 0.95, margin = 4h, opportunistic = 0.5,
                       max_detour_s = 120, interval = 600, min_revisit = 4h)

Collect a bin only if the forecast says it would reach `overflow_level`
before the next shift could empty it (the next shift start of its sector
plus `margin`). Bins at least `opportunistic` full are added when the
detour is at most `max_detour_s`. Routing as in [`ThresholdDispatch`](@ref).
"""
Base.@kwdef mutable struct PredictiveDispatch <: DispatchStrategy
    overflow_level::Float64 = 0.95
    margin::Float64 = 4 * 3600.0
    opportunistic::Float64 = 0.5
    max_detour_s::Float64 = 120.0
    interval::Float64 = 600.0
    min_revisit::Float64 = 4 * 3600.0
end

# --- the system -------------------------------------------------------------------

struct _Grid
    cell::Float64
    cells::Dict{Tuple{Int,Int},Vector{Int32}}
    by_link::Dict{Int32,Vector{Int32}}
    imin::Int
    imax::Int
    jmin::Int
    jmax::Int
end

struct _Plan
    links::Vector{Int32}
    D::Matrix{Float64}
    binpos::Dict{Int32,Int}
    linkpos::Dict{Int32,Int}
end

"""
    WasteSystem(network, bins, trucks; generation, strategy = FixedRounds(), sectors = nothing,
                shares = Dict(:mixed => 1.0), k_nearest = 3, update_interval = 60,
                sample_interval = 900, rng = StableRNG(0), mode = :car, plan_period = 86400,
                plan_bucket = 3600, slack = 0, max_wait = 1800)

Bins, trucks and the strategy that runs them, as one
[`VehicleController`](@ref). Register it with [`add_waste_system!`](@ref).

Every `update_interval` seconds the system takes the waste produced on
each link ([`generate!`](@ref)), splits it by fraction (`shares`) and
drops it into the least full of the bins of that fraction on that link
and its `k_nearest` others (straight-line distance from the link
midpoint); sensors report; shifts
open and close; the strategy plans. Every `sample_interval` seconds it
emits a `:waste_sample` [`ControllerEvent`](@ref) with the mass balance.

`sectors` default to one per fraction (all its bins and trucks). Planning
uses network travel times from `router(sim)` and `travel_times(sim)`,
slowed to the trucks' speed cap and the simulation tick. The
travel time matrices between a sector's bins are computed at first use in
each `plan_bucket`-second slot of the `plan_period` (a day) and reused for
the rest of that slot on every day. Trucks plan to be back at the depot
`slack` seconds before their shift ends. Under a dispatch strategy, a
partly loaded truck with no work waits up to `max_wait` seconds where it
is, then returns to the depot with its load; it unloads when full or at
the end of its shift, so it makes no half-empty trips to the plant.
While `unload_open[]` is `false` (e.g. the plant's bunker is full), a
truck reaching the plant is refused (`:unload_refused`, kg) and waits
`refused_wait_s` seconds there before it tries again.

Events (`ControllerEvent` kinds, `data` fields): `:bin_emptied` (bin, kg,
fill, partial), `:bin_overflow_start` (bin), `:bin_overflow_end` (bin,
seconds), `:truck_full` (kg), `:truck_unload` (kg, extra_m),
`:truck_out`, `:truck_in` (seconds), `:shift_start`, `:shift_end` (late),
`:round_cut` (bins_left), `:waste_sample` (initial, generated, in_bins,
overflowed, in_trucks, delivered, overflowing, trucks_out). Mass is
conserved: `initial + generated = in_bins + overflowed + in_trucks +
delivered`, where `initial` is what the bins held at construction.
"""
mutable struct WasteSystem{G<:WasteGeneration,S<:WasteStrategy,R<:AbstractRNG} <: VehicleController
    network::Network
    bins::Vector{Bin}
    trucks::Vector{Truck}
    sectors::Vector{Sector}
    generation::G
    strategy::S
    shares::Vector{Pair{Symbol,Float64}}
    k_nearest::Int
    update_interval::Float64
    sample_interval::Float64
    rng::R
    mode::Symbol
    plan_period::Float64
    plan_bucket::Float64
    slack::Float64
    max_wait::Float64
    started::Bool
    t_last::Float64
    next_sample::Float64
    next_dispatch::Float64
    initial::Float64
    generated::Float64
    delivered::Float64
    near::Dict{Symbol,Dict{Int32,Vector{Int32}}}
    grids::Dict{Symbol,_Grid}
    bin_truck::Vector{Int32}
    veh_truck::Dict{Int32,Int32}
    plans::Dict{Tuple{Int,Int},_Plan}
    to_link::Dict{Tuple{Int32,Int},Vector{Float64}}
    bus::EventBus
    plan_tt::Union{Nothing,TravelTimes}
    unload_open::Base.RefValue{Bool}
    refused_wait_s::Float64
end

function WasteSystem(net::Network, bins::Vector{Bin}, trucks::Vector{Truck}; generation::WasteGeneration,
                     strategy::WasteStrategy = FixedRounds(), sectors = nothing, shares = Dict(:mixed => 1.0),
                     k_nearest::Integer = 3, update_interval::Real = 60.0, sample_interval::Real = 900.0,
                     rng::AbstractRNG = StableRNG(0), mode::Symbol = :car, plan_period::Real = 86400.0,
                     plan_bucket::Real = 3600.0, slack::Real = 0.0, max_wait::Real = 1800.0,
                     unload_open::Base.RefValue{Bool} = Ref(true), refused_wait_s::Real = 600.0)
    update_interval > 0 || throw(ArgumentError("update_interval must be > 0"))
    for (i, b) in enumerate(bins)
        b.id = i
        1 <= b.link <= num_links(net) || throw(ArgumentError("bin $(b.name): no link $(b.link)"))
        if isnan(b.x) || isnan(b.y)
            l = net.links[b.link]
            b.x = (net.nodes[l.from].x + net.nodes[l.to].x) / 2
            b.y = (net.nodes[l.from].y + net.nodes[l.to].y) / 2
        end
    end
    for (i, tr) in enumerate(trucks)
        tr.id = i
    end
    sh = Pair{Symbol,Float64}[Symbol(k) => Float64(v) for (k, v) in shares if v > 0]
    sort!(sh; by = first)
    for (f, _) in sh
        any(b -> b.fraction == f, bins) || throw(ArgumentError("share for $(repr(f)) but no bins of that fraction"))
    end
    if sectors === nothing
        fr = unique([b.fraction for b in bins])
        sectors = [Sector(String(f), findall(b -> b.fraction == f, bins), findall(t -> t.fraction == f, trucks))
                   for f in fr]
    end
    sectors = Vector{Sector}(sectors)
    sob = zeros(Int32, length(bins))
    for (k, s) in enumerate(sectors)
        for b in s.bins
            sob[b] == 0 || throw(ArgumentError("bin $b is in two sectors"))
            sob[b] = k
        end
        for i in s.trucks
            trucks[i].sector == 0 || throw(ArgumentError("truck $i is in two sectors"))
            trucks[i].sector = k
            all(b -> bins[b].fraction == trucks[i].fraction, s.bins) ||
                throw(ArgumentError("sector $(s.name): truck $(trucks[i].name) cannot collect all its fractions"))
        end
    end
    all(t -> t.sector != 0, trucks) || throw(ArgumentError("every truck needs a sector"))
    return WasteSystem(net, bins, trucks, sectors, generation, strategy, sh, Int(k_nearest), Float64(update_interval),
                       Float64(sample_interval), rng, mode, Float64(plan_period), Float64(plan_bucket), Float64(slack), Float64(max_wait), false, NaN, NaN, NaN,
                       sum(b -> b.fill, bins; init = 0.0), 0.0, 0.0,
                       Dict{Symbol,Dict{Int32,Vector{Int32}}}(), Dict{Symbol,_Grid}(), zeros(Int32, length(bins)),
                       Dict{Int32,Int32}(), Dict{Tuple{Int,Int},_Plan}(), Dict{Tuple{Int32,Int},Vector{Float64}}(),
                       EventBus(), nothing, unload_open, Float64(refused_wait_s))
end

Base.show(io::IO, s::WasteSystem) = print(io, "WasteSystem(", length(s.bins), " bins, ", length(s.trucks), " trucks, ",
                                          nameof(typeof(s.strategy)), ")")

wants_tick(::WasteSystem) = true
tick_interval(s::WasteSystem) = s.update_interval

"""
    add_waste_system!(sim, sys) -> sys

Register `sys`: its trucks become dynamic vehicles parked at their depots,
a [`PresenceGeneration`](@ref) is subscribed to `sim.bus`, and `sys` ticks
every `update_interval` seconds from now.
"""
function add_waste_system!(sim::QSim, sys::WasteSystem)
    sys.generation isa PresenceGeneration && subscribe!(sim.bus, sys.generation)
    sys.bus = sim.bus
    sys.plan_tt = _truck_times(sys, sim)
    t = sim_time(sim)
    for tr in sys.trucks
        tr.vehicle = add_dynamic_vehicle!(sim, sys, tr.vehicle_type; start_link = tr.depot, start_time = t,
                                          mode = sys.mode)
        sys.veh_truck[tr.vehicle] = tr.id
        tr.next_start = _next_shift_start(tr, t)
    end
    for b in sys.bins
        b.sensor.next_report = max(b.sensor.next_report, t)
    end
    add_controller!(sim, sys)
    return sys
end

# Waste produced up to `t`, dropped into bins.
function _advance!(sys::WasteSystem, t::Float64)
    t > sys.t_last || return nothing
    generate!(sys.generation, t) do l, kg
        for (f, share) in sys.shares
            _deposit!(sys, l, f, kg * share, t)
        end
    end
    sys.t_last = t
    return nothing
end

function _deposit!(sys::WasteSystem, l::Int32, f::Symbol, kg::Float64, t::Float64)
    kg > 0 || return nothing
    sys.generated += kg
    near = _bins_near(sys, l, f)
    while kg > 0
        best = near[1]
        bf = Inf
        for b in near
            bin = sys.bins[b]
            x = bin.fill / bin.capacity_kg
            x < bf && ((best, bf) = (b, x))
        end
        bin = sys.bins[best]
        room = bin.capacity_kg - bin.fill
        if room > 1e-12
            x = min(room, kg)
            bin.fill += x
            bin.received += x
            kg -= x
        else
            bin.overflow_kg += kg
            bin.received += kg
            kg = 0.0
            if !bin.overflowing
                bin.overflowing = true
                bin.overflow_since = t
                emit!(sys.bus, ControllerEvent(t, 0, :bin_overflow_start, (bin = best,)))
            end
        end
    end
    return nothing
end

function _grid(sys::WasteSystem, f::Symbol)
    get!(sys.grids, f) do
        cell = 250.0
        cells = Dict{Tuple{Int,Int},Vector{Int32}}()
        by_link = Dict{Int32,Vector{Int32}}()
        for b in sys.bins
            b.fraction == f || continue
            push!(get!(Vector{Int32}, cells, (floor(Int, b.x / cell), floor(Int, b.y / cell))), b.id)
            push!(get!(Vector{Int32}, by_link, b.link), b.id)
        end
        ks = collect(keys(cells))
        _Grid(cell, cells, by_link, minimum(first, ks), maximum(first, ks), minimum(last, ks), maximum(last, ks))
    end
end

function _bins_near(sys::WasteSystem, l::Int32, f::Symbol)
    cache = get!(() -> Dict{Int32,Vector{Int32}}(), sys.near, f)
    get!(cache, l) do
        g = _grid(sys, f)
        net = sys.network
        lk = net.links[l]
        x = (net.nodes[lk.from].x + net.nodes[lk.to].x) / 2
        y = (net.nodes[lk.from].y + net.nodes[lk.to].y) / 2
        i0, j0 = floor(Int, x / g.cell), floor(Int, y / g.cell)
        found = Tuple{Float64,Int32}[]
        k = sys.k_nearest
        rmax = max(abs(i0 - g.imin), abs(i0 - g.imax), abs(j0 - g.jmin), abs(j0 - g.jmax))
        for r in 0:rmax
            for i in i0-r:i0+r, j in j0-r:j0+r
                max(abs(i - i0), abs(j - j0)) == r || continue
                for b in get(g.cells, (i, j), Int32[])
                    push!(found, (hypot(sys.bins[b].x - x, sys.bins[b].y - y), b))
                end
            end
            if length(found) >= k
                sort!(found)
                found[k][1] <= r * g.cell && break
            end
        end
        sort!(found)
        near = Int32[b for (_, b) in found[1:min(k, length(found))]]
        union!(near, get(g.by_link, l, Int32[]))
    end
end

function _sample!(sys::WasteSystem, t::Float64)
    in_bins = sum(b.fill for b in sys.bins; init = 0.0)
    over = sum(b.overflow_kg for b in sys.bins; init = 0.0)
    in_trucks = sum(tr.load for tr in sys.trucks; init = 0.0)
    emit!(sys.bus, ControllerEvent(t, 0, :waste_sample,
        (initial = sys.initial, generated = sys.generated, in_bins = in_bins, overflowed = over, in_trucks = in_trucks,
         delivered = sys.delivered, overflowing = count(b -> b.overflowing, sys.bins),
         trucks_out = count(tr -> tr.out, sys.trucks))))
    return nothing
end

function tick!(sys::WasteSystem, sim, t)
    t = Float64(t)
    if !sys.started
        sys.started = true
        sys.t_last = t
        sys.next_sample = t
        sys.next_dispatch = t
    end
    _advance!(sys, t)
    for b in sys.bins
        t >= b.sensor.next_report - 1e-9 && _sensor_report!(b, t, sys.rng)
    end
    started = Truck[]
    for tr in sys.trucks
        if !tr.on_shift && t >= tr.next_start - 1e-9
            tr.on_shift = true
            tr.ending = false
            tr.shift_end = _shift_end_for(tr, tr.next_start)
            tr.next_start = _next_shift_start(tr, tr.next_start + 1.0)
            emit!(sim.bus, ControllerEvent(t, tr.vehicle, :shift_start, (shift_end = tr.shift_end,)))
            push!(started, tr)
        elseif tr.on_shift && !tr.ending && t >= tr.shift_end - 1e-9
            tr.ending = true
            _release_route!(sys, tr)
            tr.doing === :parked && _end_shift!(sys, sim, tr, t)
        end
    end
    isempty(started) || shift_started!(sys.strategy, sys, sim, started, t)
    if t >= sys.next_dispatch - 1e-9
        dispatch!(sys.strategy, sys, sim, t)
        sys.next_dispatch = t + dispatch_interval(sys.strategy)
    end
    if t >= sys.next_sample - 1e-9
        _sample!(sys, t)
        sys.next_sample += sys.sample_interval
    end
    _poke_trucks!(sys, sim, t)
    return nothing
end

function _poke_trucks!(sys::WasteSystem, sim, t::Float64)
    for tr in sys.trucks
        tr.on_shift || continue
        if (tr.doing === :waiting || (tr.doing === :parked && tr.load > 1e-9)) && !tr.ending
            if t + _tail(sys, sim, tr, vehicle_link(sim, tr.vehicle), t) + sys.slack + sys.update_interval >= tr.shift_end
                tr.ending = true
            elseif tr.doing === :waiting && t - tr.wait_since >= sys.max_wait
                tr.flush = true
            end
        end
        (tr.doing === :parked && (!isempty(tr.route) || tr.ending) ||
         tr.doing === :waiting && (!isempty(tr.route) || tr.ending || tr.flush)) && poke!(sim, tr.vehicle)
    end
end

function _release_route!(sys::WasteSystem, tr::Truck)
    for b in tr.route
        sys.bin_truck[b] == tr.id && (sys.bin_truck[b] = 0)
    end
    empty!(tr.route)
    return nothing
end

function _end_shift!(sys::WasteSystem, sim, tr::Truck, t::Float64)
    tr.on_shift || return nothing
    tr.on_shift = false
    tr.ending = false
    emit!(sim.bus, ControllerEvent(t, tr.vehicle, :shift_end, (late = t > tr.shift_end + 1.0,)))
    return nothing
end

# --- truck behaviour ----------------------------------------------------------------

function on_idle(sys::WasteSystem, sim, veh, t)
    tr = sys.trucks[sys.veh_truck[veh]]
    if tr.doing === :to_bin
        tr.doing = :collect
        return Stop(tr.service_s; tag = :collect)
    elseif tr.doing === :to_unload
        if !sys.unload_open[]
            emit!(sim.bus, ControllerEvent(t, tr.vehicle, :unload_refused, (kg = tr.load,)))
            return Stop(sys.refused_wait_s; tag = :refused)
        end
        tr.doing = :unload
        return Stop(tr.unload_s; tag = :unload)
    end
    tr.doing === :to_depot && (tr.doing = :idle)
    return _next_action!(sys, sim, tr, Float64(t))
end

function on_stop_end(sys::WasteSystem, sim, veh, tag, t)
    tr = sys.trucks[sys.veh_truck[veh]]
    t = Float64(t)
    if tag === :collect
        _collect!(sys, sim, tr, t)
    elseif tag === :unload
        sys.delivered += tr.load
        emit!(sim.bus, ControllerEvent(t, tr.vehicle, :truck_unload, (kg = tr.load, extra_m = tr.unload_extra_m)))
        tr.load = 0.0
        tr.doing = :idle
    end
    return nothing
end

function _collect!(sys::WasteSystem, sim, tr::Truck, t::Float64)
    _advance!(sys, t)
    b = tr.target
    bin = sys.bins[b]
    frac = fill_fraction(bin)
    kg = min(bin.fill, tr.capacity_kg - tr.load)
    bin.fill -= kg
    tr.load += kg
    partial = bin.fill > 1e-9
    bin.last_service = t
    _sensor_serviced!(bin, t, frac)
    if bin.overflowing && bin.fill < bin.capacity_kg
        bin.overflowing = false
        bin.overflow_s += t - bin.overflow_since
        emit!(sim.bus, ControllerEvent(t, 0, :bin_overflow_end, (bin = Int(b), seconds = t - bin.overflow_since)))
    end
    sys.bin_truck[b] == tr.id && (sys.bin_truck[b] = 0)
    emit!(sim.bus, ControllerEvent(t, tr.vehicle, :bin_emptied, (bin = Int(b), kg = kg, fill = frac, partial = partial)))
    tr.target = 0
    tr.doing = :idle
    if partial
        pushfirst!(tr.route, b)
        sys.bin_truck[b] = tr.id
    end
    return nothing
end

function _leave!(sys::WasteSystem, sim, tr::Truck, t::Float64)
    if !tr.out
        tr.out = true
        tr.out_since = t
        emit!(sim.bus, ControllerEvent(t, tr.vehicle, :truck_out, NamedTuple()))
    end
    return nothing
end

function _go!(sys::WasteSystem, sim, tr::Truck, doing::Symbol, link::Int32, t::Float64)
    tr.doing = doing
    vehicle_link(sim, tr.vehicle) == link || _leave!(sys, sim, tr, t)
    return DriveTo(link)
end

function _park!(sys::WasteSystem, sim, tr::Truck, t::Float64)
    tr.doing = :parked
    if tr.out
        tr.out = false
        emit!(sim.bus, ControllerEvent(t, tr.vehicle, :truck_in, (seconds = t - tr.out_since,)))
    end
    (tr.ending || !tr.on_shift) && _end_shift!(sys, sim, tr, t)
    return Park()
end

function _next_action!(sys::WasteSystem, sim, tr::Truck, t::Float64)
    full = tr.full_fraction * tr.capacity_kg
    if tr.on_shift && !tr.ending
        if tr.load >= full - 1e-9
            emit!(sim.bus, ControllerEvent(t, tr.vehicle, :truck_full, (kg = tr.load,)))
            return _go!(sys, sim, tr, :to_unload, tr.unload, t)
        end
        isempty(tr.route) && truck_free!(sys.strategy, sys, sim, tr, t)
        if !isempty(tr.route)
            b = tr.route[1]
            bin = sys.bins[b]
            cur = vehicle_link(sim, tr.vehicle)
            done_at = t + _tt(sys, sim, cur, bin.link, t) + tr.service_s + _tail(sys, sim, tr, bin.link, t)
            if done_at + sys.slack <= tr.shift_end
                popfirst!(tr.route)
                tr.flush = false
                tr.target = b
                sys.bin_truck[b] = tr.id
                return _go!(sys, sim, tr, :to_bin, bin.link, t)
            end
            emit!(sim.bus, ControllerEvent(t, tr.vehicle, :round_cut, (bins_left = length(tr.route),)))
            tr.ending = true
            _release_route!(sys, tr)
        elseif sys.strategy isa DispatchStrategy && tr.load > 1e-9
            # Partly loaded with nothing to do: wait for more work here, then at the depot,
            # and unload only when full or at the end of the shift.
            if !tr.flush
                tr.doing === :waiting || (tr.wait_since = t)
                tr.doing = :waiting
                return Wait()
            end
            vehicle_link(sim, tr.vehicle) == tr.depot && return _park!(sys, sim, tr, t)
            return _go!(sys, sim, tr, :to_depot, tr.depot, t)
        end
    end
    tr.load > 1e-9 && return _go!(sys, sim, tr, :to_unload, tr.unload, t)
    vehicle_link(sim, tr.vehicle) == tr.depot && return _park!(sys, sim, tr, t)
    return _go!(sys, sim, tr, :to_depot, tr.depot, t)
end

# --- travel time helpers --------------------------------------------------------------

function _key(sys::WasteSystem, sim, t::Float64)
    tp = sys.plan_period > 0 ? mod(t, sys.plan_period) : t
    return floor(Int, tp / sys.plan_bucket)
end

function _tt(sys::WasteSystem, sim, a::Int32, b::Int32, t::Float64)
    a == b && return 0.0
    r = router(sim)
    _, tarr = _route(r, a, b, t, sys.plan_tt, sys.mode, true)
    return tarr - t
end

# Time from the end of link `a` to the end of link `dst`, with times frozen at the slot of `t`.
function _tt_to(sys::WasteSystem, sim, a::Int32, dst::Int32, t::Float64)
    a == dst && return 0.0
    k = _key(sys, sim, t)
    d = get!(sys.to_link, (dst, k)) do
        _travel_to(router(sim), dst, t, sys.plan_tt, sys.mode)
    end
    return d[sys.network.links[a].to]
end

# Link times as a truck drives them: no faster than its speed cap, at least one tick.
function _truck_times(sys::WasteSystem, sim)
    net = sys.network
    vmax = minimum((tr.vehicle_type.max_speed_mps for tr in sys.trucks); init = Inf)
    tick = sim.config.tick
    slow = Float64[max(tick, l.length_m / min(l.freespeed_mps, vmax)) for l in net.links]
    base = travel_times(sim)
    base === nothing && return TravelTimes(900.0, permutedims(slow), Float64[freeflow_time(l) for l in net.links])
    return TravelTimes(base.bin, max.(base.times, permutedims(slow)), base.freeflow)
end

# From the end of link `l`: drive to unload, unload, drive to the depot.
_tail(sys::WasteSystem, sim, tr::Truck, l::Int32, t::Float64) =
    _tt_to(sys, sim, l, tr.unload, t) + tr.unload_s + _tt_to(sys, sim, tr.unload, tr.depot, t)

function _sector_plan(sys::WasteSystem, sim, k::Int, t::Float64)
    key = (k, _key(sys, sim, t))
    get!(sys.plans, key) do
        sec = sys.sectors[k]
        links = Int32[sys.bins[b].link for b in sec.bins]
        binpos = Dict{Int32,Int}(b => i for (i, b) in enumerate(sec.bins))
        linkpos = Dict{Int32,Int}()
        for i in sec.trucks, l in (sys.trucks[i].depot, sys.trucks[i].unload)
            haskey(linkpos, l) && continue
            push!(links, l)
            linkpos[l] = length(links)
        end
        _Plan(links, travel_matrix(router(sim), links, t; travel_times = sys.plan_tt, mode = sys.mode),
              binpos, linkpos)
    end
end

"""
    fixed_rounds(sys, sim; t = sim_time(sim)) -> Dict{Int32,Vector{Int32}}

Fixed collection rounds per truck. For each sector: a nearest-neighbour
tour of all its bins from the depot, improved by 2-opt on network travel
times at `t`, cut into one contiguous piece per truck with about equal
work (travel, service, and unload trips for the expected daily kg).
"""
function fixed_rounds(sys::WasteSystem, sim; t::Real = sim_time(sim))
    t = Float64(t)
    rounds = Dict{Int32,Vector{Int32}}()
    for (k, sec) in enumerate(sys.sectors)
        isempty(sec.trucks) && continue
        isempty(sec.bins) && (foreach(i -> rounds[i] = Int32[], sec.trucks); continue)
        P = _sector_plan(sys, sim, k, t)
        tr1 = sys.trucks[sec.trucks[1]]
        dep, unl = P.linkpos[tr1.depot], P.linkpos[tr1.unload]
        nb = length(sec.bins)
        seq = vcat(dep, nearest_neighbour_tour(P.D, dep, 1:nb), unl)
        two_opt!(seq, P.D)
        order = seq[2:end-1]
        w = zeros(nb)
        prev = dep
        for (i, p) in enumerate(order)
            b = sys.bins[sec.bins[p]]
            daily = b.sensor.prior_rate * 86400 * b.capacity_kg
            w[i] = P.D[prev, p] + tr1.service_s + daily / tr1.capacity_kg * (2 * P.D[p, unl] + tr1.unload_s)
            prev = p
        end
        cum = cumsum(w)
        n = length(sec.trucks)
        cuts = [0; [searchsortedfirst(cum, cum[end] * j / n) for j in 1:n-1]; nb]
        for (j, i) in enumerate(sec.trucks)
            rounds[i] = Int32[sec.bins[p] for p in order[cuts[j]+1:cuts[j+1]]]
        end
    end
    return rounds
end

# --- dispatch ---------------------------------------------------------------------------

function _selected(s::ThresholdDispatch, sys, sec, b, t, deadline)
    return forecast_fill(sys.bins[b], t + s.lookahead) >= s.threshold
end
_selected(s::PredictiveDispatch, sys, sec, b, t, deadline) =
    forecast_fill(sys.bins[b], deadline) >= s.overflow_level

function _deadline(s::DispatchStrategy, sys, sec, t)
    ns = minimum((sys.trucks[i].next_start for i in sec.trucks); init = Inf)
    return ns + (s isa PredictiveDispatch ? s.margin : 0.0)
end

_demand(sys, b, t) = min(1.0, forecast_fill(sys.bins[b], t)) * sys.bins[b].capacity_kg

_resting(s::DispatchStrategy, b::Bin, t) = !isnan(b.last_service) && t - b.last_service < s.min_revisit

function _candidates(s::DispatchStrategy, sys, sec, t)
    dl = _deadline(s, sys, sec, t)
    c = Int32[b for b in sec.bins if sys.bin_truck[b] == 0 && !_resting(s, sys.bins[b], t) &&
              _selected(s, sys, sec, b, t, dl)]
    sort!(c; by = b -> (-forecast_fill(sys.bins[b], t), b))
    return c
end

# Where and when a truck can take new stops, and the kg it already carries or is about to.
function _truck_origin(sys::WasteSystem, sim, tr::Truck, t::Float64)
    if tr.target != 0
        return sys.bins[tr.target].link, tr.load + _demand(sys, tr.target, t), tr.service_s
    elseif tr.doing === :to_unload || tr.doing === :unload
        return tr.unload, 0.0, tr.unload_s
    end
    return vehicle_link(sim, tr.vehicle), tr.load, 0.0
end

# A truck's planned stops (plan points). Trucks unload whenever full, so a route may span
# several loads; each load past the first costs `cycle` (to the plant, unload, and back).
mutable struct _Route
    truck::Truck
    c0::Vector{Float64}   # origin -> plan point
    cu::Vector{Float64}   # plan point -> unload
    cycle::Float64
    load0::Float64
    per_load::Float64
    avail::Float64        # time budget for origin -> stops -> unload
    pts::Vector{Int}
    load::Float64
    touched::Bool
end

function _route_for(sys::WasteSystem, sim, P::_Plan, tr::Truck, t::Float64)
    o, load0, busy = _truck_origin(sys, sim, tr, t)
    c0 = _travel_from(router(sim), o, P.links, t, sys.plan_tt, sys.mode)
    unl, dep = P.linkpos[tr.unload], P.linkpos[tr.depot]
    cu = P.D[:, unl]
    nb = length(P.binpos)
    cycle = tr.unload_s + (nb == 0 ? 0.0 : sum(P.D[q, unl] + P.D[unl, q] for q in 1:nb) / nb)
    avail = tr.shift_end - t - busy - tr.unload_s - P.D[unl, dep] - sys.slack
    sec = sys.sectors[tr.sector]
    pts = Int[P.binpos[b] for b in tr.route]
    load = sum((_demand(sys, sec.bins[q], t) for q in pts); init = 0.0)
    return _Route(tr, c0, cu, cycle, load0, tr.full_fraction * tr.capacity_kg, avail, pts, load, false)
end

_extra_loads(R::_Route, load) = max(0, ceil(Int, (R.load0 + load) / R.per_load - 1e-9) - 1)

function _route_time(R::_Route, P::_Plan)
    isempty(R.pts) && return 0.0
    c = R.c0[R.pts[1]] + R.cu[R.pts[end]] + R.truck.service_s * length(R.pts) + _extra_loads(R, R.load) * R.cycle
    for k in 1:length(R.pts)-1
        c += P.D[R.pts[k], R.pts[k+1]]
    end
    return c
end

# Cheapest feasible position for plan point `p` in `R` (route time `cur`, plus `extra`
# for an added unload): (Δtime, position) or (Inf, 0).
function _best_insertion(R::_Route, P::_Plan, p::Int, cur::Float64, extra::Float64)
    best, pos = Inf, 0
    pts = R.pts
    n = length(pts)
    for k in 0:n
        into = k == 0 ? R.c0[p] : P.D[pts[k], p]
        from = k == n ? R.cu[p] : P.D[p, pts[k+1]]
        old = n == 0 ? 0.0 : k == 0 ? R.c0[pts[1]] : k == n ? R.cu[pts[n]] : P.D[pts[k], pts[k+1]]
        Δ = into + from + R.truck.service_s - old + extra
        Δ < best && cur + Δ <= R.avail + 1e-9 && ((best, pos) = (Δ, k))
    end
    return best, pos
end

function _two_opt_route!(R::_Route, P::_Plan)
    length(R.pts) < 3 && return R
    n = length(R.pts)
    M = zeros(n + 2, n + 2)
    for i in 1:n
        M[1, i+1] = R.c0[R.pts[i]]
        M[i+1, n+2] = R.cu[R.pts[i]]
        for j in 1:n
            M[i+1, j+1] = P.D[R.pts[i], R.pts[j]]
        end
    end
    seq = collect(1:n+2)
    two_opt!(seq, M)
    R.pts = R.pts[seq[2:end-1] .- 1]
    return R
end

function _commit!(sys::WasteSystem, sec::Sector, R::_Route)
    tr = R.truck
    _release_route!(sys, tr)
    tr.route = Int32[sec.bins[p] for p in R.pts]
    for b in tr.route
        sys.bin_truck[b] = tr.id
    end
    return nothing
end

# Cheapest insertion: repeatedly insert the candidate whose cheapest feasible place, over
# all routes, adds the least time, until none fits (or the detour exceeds `max_detour`).
function _insert!(routes::Vector{_Route}, P::_Plan, sys, cands, t; max_detour = Inf, used = Set{Int32}())
    isempty(routes) && return used
    times = [_route_time(R, P) for R in routes]
    left = Int32[b for b in cands if !(b in used)]
    dem = Dict(b => _demand(sys, b, t) for b in left)
    best = Dict{Int32,Tuple{Float64,Int,Int}}()
    function best_in(b, ri)
        R = routes[ri]
        extra = (_extra_loads(R, R.load + dem[b]) - _extra_loads(R, R.load)) * R.cycle
        Δ, pos = _best_insertion(R, P, P.binpos[b], times[ri], extra)
        return (Δ, ri, pos)
    end
    function best_all(b)
        bb = (Inf, 0, 0)
        for ri in eachindex(routes)
            c = best_in(b, ri)
            c[1] < bb[1] && (bb = c)
        end
        return bb
    end
    for b in left
        best[b] = best_all(b)
    end
    while !isempty(left)
        k = argmin(i -> (best[left[i]][1], i), eachindex(left))
        b = left[k]
        Δ, ri, pos = best[b]
        (isfinite(Δ) && Δ <= max_detour) || break
        R = routes[ri]
        insert!(R.pts, pos + 1, P.binpos[b])
        R.load += dem[b]
        R.touched = true
        times[ri] = _route_time(R, P)
        push!(used, b)
        deleteat!(left, k)
        for c in left
            cur = best[c]
            if cur[2] == ri
                best[c] = best_all(c)
            else
                n = best_in(c, ri)
                n[1] < cur[1] && (best[c] = n)
            end
        end
    end
    return used
end

# Trucks waiting together share the candidates: Clarke–Wright trips of one load each,
# 2-opt'ed, then handed out most urgent first to the truck with the least work that
# still has time for it.
function _share_by_savings!(Rs::Vector{_Route}, P::_Plan, sys, cands, t, used)
    R1 = Rs[1]
    n = length(cands)
    pts = [P.binpos[b] for b in cands]
    M = zeros(n + 2, n + 2)
    for i in 1:n
        M[1, i+1] = R1.c0[pts[i]]
        M[i+1, n+2] = R1.cu[pts[i]]
        for j in 1:n
            M[i+1, j+1] = P.D[pts[i], pts[j]]
        end
    end
    dem = [0.0; [_demand(sys, b, t) for b in cands]; 0.0]
    svc = R1.truck.service_s
    trips = savings_routes(M, dem, R1.per_load - R1.load0; start = 1, finish = n + 2, max_cost = R1.avail,
                           service = [0.0; fill(svc, n); 0.0])
    for tp in trips
        seq = [1; tp; n + 2]
        two_opt!(seq, M)
        tp .= seq[2:end-1]
    end
    urg(tp) = maximum(forecast_fill(sys.bins[cands[i-1]], t) for i in tp)
    sort!(trips; by = tp -> (-urg(tp), -sum(dem[tp])))
    times = zeros(length(Rs))
    for tp in trips
        order = sortperm(times)
        for ri in order
            R = Rs[ri]
            old_pts, old_load = copy(R.pts), R.load
            append!(R.pts, pts[tp .- 1])
            R.load += sum(dem[tp])
            tnew = _route_time(R, P)
            if tnew <= R.avail + 1e-9
                times[ri] = tnew
                foreach(i -> push!(used, cands[i-1]), tp)
                break
            end
            R.pts, R.load = old_pts, old_load
        end
    end
    return used
end

function _plan_sector!(s::DispatchStrategy, sys::WasteSystem, sim, k::Int, t::Float64; fresh::Bool = false)
    sec = sys.sectors[k]
    trucks = [sys.trucks[i] for i in sec.trucks if sys.trucks[i].on_shift && !sys.trucks[i].ending]
    isempty(trucks) && return nothing
    cands = _candidates(s, sys, sec, t)
    isempty(cands) && return nothing
    P = _sector_plan(sys, sim, k, t)
    free = [tr for tr in trucks if isempty(tr.route) && tr.target == 0 && tr.doing in (:parked, :idle, :waiting)]
    used = Set{Int32}()
    groups = Dict{Int32,Vector{Truck}}()
    for tr in free
        push!(get!(Vector{Truck}, groups, vehicle_link(sim, tr.vehicle)), tr)
    end
    routes = _Route[]
    for (_, grp) in sort!(collect(groups); by = first)
        Rs = [_route_for(sys, sim, P, tr, t) for tr in grp]
        length(Rs) >= 2 && _share_by_savings!(Rs, P, sys, cands, t, used)
        append!(routes, Rs)
    end
    append!(routes, [_route_for(sys, sim, P, tr, t) for tr in trucks if !(tr in free)])
    if fresh
        _insert!(routes, P, sys, cands, t; used)
    else
        # Mid-shift, a truck back at the depot only goes out again for bins that would
        # overflow before the next shift; the rest go to trucks still out.
        out = [R for R in routes if R.truck.doing !== :parked]
        _insert!(out, P, sys, cands, t; used)
        ns = _deadline(ThresholdDispatch(), sys, sec, t)
        urgent = Int32[b for b in cands if !(b in used) && forecast_fill(sys.bins[b], ns) >= 1.0]
        _insert!(routes, P, sys, urgent, t; used)
    end
    if s isa PredictiveDispatch
        opp = Int32[b for b in sec.bins if sys.bin_truck[b] == 0 && !(b in used) && !_resting(s, sys.bins[b], t) &&
                    forecast_fill(sys.bins[b], t) >= s.opportunistic]
        sort!(opp; by = b -> (-forecast_fill(sys.bins[b], t), b))
        _insert!([R for R in routes if !isempty(R.pts)], P, sys, opp, t; max_detour = s.max_detour_s, used)
    end
    for R in routes
        R.touched && R.load0 + R.load <= R.per_load && _two_opt_route!(R, P)
        _commit!(sys, sec, R)
    end
    return nothing
end

function dispatch!(s::DispatchStrategy, sys::WasteSystem, sim, t)
    for k in eachindex(sys.sectors)
        _plan_sector!(s, sys, sim, k, Float64(t))
    end
    return nothing
end

shift_started!(s::DispatchStrategy, sys::WasteSystem, sim, trucks, t) =
    foreach(k -> _plan_sector!(s, sys, sim, k, Float64(t); fresh = true), unique(tr.sector for tr in trucks))

truck_free!(s::DispatchStrategy, sys::WasteSystem, sim, tr::Truck, t) = _plan_sector!(s, sys, sim, tr.sector, Float64(t))

# --- statistics -------------------------------------------------------------------------

"""
    WasteStats(sys; co2_kg_per_km = 1.3)

Event handler that turns the [`WasteSystem`](@ref)'s events into KPIs.
Subscribe it to `sim.bus` after [`add_waste_system!`](@ref). Truck
kilometres come from the trucks' `LinkEnter` events (plus `extra_m` of each
unload); CO₂ is `co2_kg_per_km` per truck-km (a diesel refuse truck burns
about 50 L/100 km at 2.65 kg CO₂/L). `series` holds one row per
`:waste_sample`. See [`waste_summary`](@ref), [`parish_summary`](@ref).
"""
mutable struct WasteStats{W<:WasteSystem}
    sys::W
    co2_kg_per_km::Float64
    is_truck::BitVector
    link_km::Vector{Float64}
    km::Float64
    truck_s::Float64
    trips_out::Int
    bins_serviced::Int
    partial::Int
    kg_collected::Float64
    fill_sum::Float64
    unloads::Int
    kg_unloaded::Float64
    truck_full::Int
    shifts::Int
    late_shifts::Int
    rounds_cut::Int
    bins_cut::Int
    overflow_starts::Int
    overflow_s::Float64
    parish_serviced::Dict{String,Int}
    parish_kg::Dict{String,Float64}
    parish_overflow_s::Dict{String,Float64}
    series::Vector{NamedTuple}
end

function WasteStats(sys::WasteSystem; co2_kg_per_km::Real = 1.3)
    all(tr -> tr.vehicle != 0, sys.trucks) || throw(ArgumentError("call add_waste_system! before WasteStats"))
    nv = maximum((tr.vehicle for tr in sys.trucks); init = 0)
    is_truck = falses(nv)
    for tr in sys.trucks
        is_truck[tr.vehicle] = true
    end
    return WasteStats(sys, Float64(co2_kg_per_km), is_truck, Float64[l.length_m / 1000 for l in sys.network.links],
                      0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0, 0.0, 0, 0, 0, 0, 0, 0, 0.0, Dict{String,Int}(),
                      Dict{String,Float64}(), Dict{String,Float64}(), NamedTuple[])
end

function handle!(s::WasteStats, e::LinkEnter)
    v = e.vehicle
    v <= length(s.is_truck) && @inbounds(s.is_truck[v]) && (s.km += @inbounds s.link_km[e.link])
    return nothing
end

function handle!(s::WasteStats, e::ControllerEvent)
    k = e.kind
    d = e.data
    if k === :bin_emptied
        p = s.sys.bins[d.bin].parish
        s.bins_serviced += 1
        s.partial += d.partial
        s.kg_collected += d.kg
        s.fill_sum += d.fill
        s.parish_serviced[p] = get(s.parish_serviced, p, 0) + 1
        s.parish_kg[p] = get(s.parish_kg, p, 0.0) + d.kg
    elseif k === :bin_overflow_start
        s.overflow_starts += 1
    elseif k === :bin_overflow_end
        p = s.sys.bins[d.bin].parish
        s.overflow_s += d.seconds
        s.parish_overflow_s[p] = get(s.parish_overflow_s, p, 0.0) + d.seconds
    elseif k === :truck_unload
        s.unloads += 1
        s.kg_unloaded += d.kg
        s.km += d.extra_m / 1000
    elseif k === :truck_full
        s.truck_full += 1
    elseif k === :truck_out
        s.trips_out += 1
    elseif k === :truck_in
        s.truck_s += d.seconds
    elseif k === :shift_start
        s.shifts += 1
    elseif k === :shift_end
        s.late_shifts += d.late
    elseif k === :round_cut
        s.rounds_cut += 1
        s.bins_cut += d.bins_left
    elseif k === :waste_sample
        push!(s.series, merge((time = e.time,), d, (truck_km = s.km,)))
    end
    return nothing
end

_open_overflow_s(b::Bin, t) = b.overflowing ? t - b.overflow_since : 0.0

"""
    waste_summary(stats, t_end) -> NamedTuple

KPIs up to `t_end` (bins still overflowing and trucks still out count up to
`t_end`): `truck_km`, `truck_hours`, `co2_kg`, `bins_serviced`,
`mean_fill_at_service`, `overflow_bin_hours`, `overflow_kg`,
`kg_generated`, `kg_collected`, `kg_delivered`, `kg_in_bins`,
`kg_in_trucks`, `unloads`, `truck_full`, `shifts`, `late_shifts`,
`rounds_cut`, `bins_cut`, `kg_per_km`.
"""
function waste_summary(s::WasteStats, t_end::Real)
    sys = s.sys
    over_h = (s.overflow_s + sum(b -> _open_overflow_s(b, t_end), sys.bins; init = 0.0)) / 3600
    truck_h = (s.truck_s + sum(tr -> tr.out ? t_end - tr.out_since : 0.0, sys.trucks; init = 0.0)) / 3600
    return (truck_km = s.km, truck_hours = truck_h, co2_kg = s.km * s.co2_kg_per_km, bins_serviced = s.bins_serviced,
            mean_fill_at_service = s.bins_serviced == 0 ? NaN : s.fill_sum / s.bins_serviced,
            overflow_bin_hours = over_h, overflow_kg = sum(b -> b.overflow_kg, sys.bins; init = 0.0),
            overflow_events = s.overflow_starts, kg_generated = sys.generated, kg_collected = s.kg_collected,
            kg_delivered = sys.delivered, kg_in_bins = sum(b -> b.fill, sys.bins; init = 0.0),
            kg_in_trucks = sum(tr -> tr.load, sys.trucks; init = 0.0), unloads = s.unloads, truck_full = s.truck_full,
            shifts = s.shifts, late_shifts = s.late_shifts, rounds_cut = s.rounds_cut, bins_cut = s.bins_cut,
            kg_per_km = s.km == 0 ? NaN : s.kg_collected / s.km)
end

"""
    parish_summary(stats, t_end) -> Vector{NamedTuple}

Per parish (bins' `parish`): bins, kg received, kg collected, services,
overflow bin-hours and kg overflowed up to `t_end`.
"""
function parish_summary(s::WasteStats, t_end::Real)
    sys = s.sys
    ps = sort!(unique(b.parish for b in sys.bins))
    return map(ps) do p
        bs = [b for b in sys.bins if b.parish == p]
        (parish = p, bins = length(bs), kg_received = sum(b -> b.received, bs; init = 0.0),
         kg_collected = get(s.parish_kg, p, 0.0), services = get(s.parish_serviced, p, 0),
         overflow_bin_hours = (get(s.parish_overflow_s, p, 0.0) + sum(b -> _open_overflow_s(b, t_end), bs; init = 0.0)) / 3600,
         overflow_kg = sum(b -> b.overflow_kg, bs; init = 0.0))
    end
end

"""
    write_waste_csv(dir, stats, t_end; prefix = "waste") -> Vector{String}

Write `<prefix>_summary.csv` (one row of [`waste_summary`](@ref)),
`<prefix>_parishes.csv` and `<prefix>_series.csv` (the 15-minute samples)
to `dir`, returning the paths.
"""
function write_waste_csv(dir::AbstractString, s::WasteStats, t_end::Real; prefix::AbstractString = "waste")
    mkpath(dir)
    paths = [joinpath(dir, "$(prefix)_$(x).csv") for x in ("summary", "parishes", "series")]
    CSV.write(paths[1], [waste_summary(s, t_end)])
    CSV.write(paths[2], parish_summary(s, t_end))
    CSV.write(paths[3], [r for r in s.series])
    return paths
end
