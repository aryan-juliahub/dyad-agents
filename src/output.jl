export PositionSampler, FAMILIES, family_code, positions, read_positions, write_positions
export bin_fill_table, write_bin_fill, kpis

"""
Families of the things a [`PositionSampler`](@ref) records; a record's
`family` field is the index into this tuple.

Persons' cars are `:car`; persons on teleported legs are `:pt_rider`
(`:pt` legs), `:walk`, `:bike`, `:ride` or `:other`. Dynamic vehicles are
named by their controller: transit vehicles `:metro` (rail), `:bus`,
`:tram`; waste `:truck`; `:taxi` (both taxi and ride-hailing fleets);
`:freight` vans; emergency `:ambulance` and `:fire` engines.
"""
const FAMILIES = (:car, :pt_rider, :metro, :bus, :tram, :truck, :taxi, :freight, :ambulance, :fire,
                  :walk, :bike, :ride, :other)

"Index of `family` in [`FAMILIES`](@ref)."
family_code(f::Symbol) = UInt8(something(findfirst(==(f), FAMILIES), length(FAMILIES)))

const _MOVING, _STOPPED, _IDLE = 0x00, 0x01, 0x02

mutable struct _Walker
    t0::Float64
    x1::Float64
    y1::Float64
    x2::Float64
    y2::Float64
    dur::Float64
    family::UInt8
    vehicle::Int32
end

"""
    PositionSampler(sim; every = 60.0, from = sim_time(sim), until = Inf,
                    path = nothing, bin_every = 900.0)

Records, every `every` seconds of simulated time in `[from, until]`, the
position of every vehicle and travelling person of `sim`. It subscribes to
`sim.bus` (to follow teleported persons) and ticks as a controller, so
create it before [`run!`](@ref) and after the controllers it should see.

Positions, in network coordinates:

- a vehicle in a link's lane is `f` of the way from the link's from-node to
  its to-node, `f = min(elapsed / free-flow time, 1 - PCE ahead / storage)`:
  free flow until it reaches the back of the queue in front of it;
- a vehicle waiting to depart from a link, or a dynamic vehicle stopped,
  idle or parked, stands at the link's to-node;
- a person on a teleported leg moves on the straight line between the two
  activities by elapsed fraction of the leg's teleport time (clamped at the
  end); while in a transit vehicle they are at the vehicle.

Each record has `t`, `id` (vehicle id, or `-person` for persons on foot or
riding), `x`, `y`, `family` (index into [`FAMILIES`](@ref)), `state` and
`status` (`0` moving, `1` stopped, `2` idle or parked). `state` depends on
the family: transit vehicles and waste trucks carry their load as a
fraction × 255, taxis `0` free / `1` to pickup / `2` with passenger,
emergency units `1` on a call, `:pt_rider` `1` while riding.

Bin fill of every [`WasteSystem`](@ref) in `sim` is recorded every
`bin_every` seconds (percent, `UInt8`), as of the system's last update.

With `path`, records are streamed to a gzip file (see
[`write_positions`](@ref)) and memory holds one sample at a time; call
`close(sampler)` after the run. Without `path`, read them with
[`positions`](@ref).
"""
mutable struct PositionSampler <: VehicleController
    sim::QSim
    every::Float64
    from::Float64
    until::Float64
    bin_every::Float64
    next_bins::Float64
    walkers::Dict{Int32,_Walker}
    t::Vector{Float32}
    id::Vector{Int32}
    x::Vector{Float32}
    y::Vector{Float32}
    family::Vector{UInt8}
    state::Vector{UInt8}
    status::Vector{UInt8}
    sample_times::Vector{Float64}
    io::Union{Nothing,IO}
    bin_times::Vector{Float64}
    bin_fill::Vector{Vector{UInt8}}
    vxy::Dict{Int32,Tuple{Float32,Float32}}
end

function PositionSampler(sim::QSim; every::Real = 60.0, from::Real = sim_time(sim), until::Real = Inf,
                         path::Union{Nothing,AbstractString} = nothing, bin_every::Real = 900.0)
    every > 0 || throw(ArgumentError("every must be > 0"))
    io = nothing
    if path !== nothing
        io = CodecZlib.GzipCompressorStream(open(path, "w"))
        write(io, _POS_MAGIC)
    end
    s = PositionSampler(sim, Float64(every), Float64(from), Float64(until), Float64(bin_every), Float64(from),
                        Dict{Int32,_Walker}(), Float32[], Int32[], Float32[], Float32[], UInt8[], UInt8[], UInt8[],
                        Float64[], io, Float64[], Vector{UInt8}[], Dict{Int32,Tuple{Float32,Float32}}())
    subscribe!(sim.bus, s)
    add_controller!(sim, s)
    return s
end

Base.show(io::IO, s::PositionSampler) =
    print(io, "PositionSampler(every ", s.every, " s, ", length(s.sample_times), " samples)")

wants_tick(::PositionSampler) = true
tick_interval(s::PositionSampler) = s.every

function handle!(s::PositionSampler, e::PersonDeparture)
    sim = s.sim
    e.mode in sim.config.network_modes && return nothing
    plan = selected_plan(sim.population.persons[e.person])
    i = sim.agents[e.person].elem
    leg, from, to = plan.elements[i]::Leg, plan.elements[i-1]::Activity, plan.elements[i+1]::Activity
    (x1, y1), (x2, y2) = _activity_xy(sim.network, from), _activity_xy(sim.network, to)
    fam = e.mode === :pt ? :pt_rider : e.mode in (:walk, :bike, :ride) ? e.mode : :other
    s.walkers[e.person] = _Walker(e.time, x1, y1, x2, y2, _teleport_time(sim, leg, from, to), family_code(fam), 0)
    return nothing
end
handle!(s::PositionSampler, e::PersonArrival) = (delete!(s.walkers, e.person); nothing)
handle!(s::PositionSampler, e::PersonStuck) = (delete!(s.walkers, e.person); nothing)
function handle!(s::PositionSampler, e::PersonEntersVehicle)
    w = get(s.walkers, e.person, nothing)
    w === nothing || (w.vehicle = e.vehicle)
    return nothing
end
function handle!(s::PositionSampler, e::PersonLeavesVehicle)
    w = get(s.walkers, e.person, nothing)
    w === nothing || (w.vehicle = 0)
    return nothing
end

function tick!(s::PositionSampler, sim, t)
    s.from - 1e-9 <= t <= s.until + 1e-9 || return nothing
    _sample!(s, sim, Float64(t))
    if t >= s.next_bins - 1e-9
        _sample_bins!(s, sim, Float64(t))
        s.next_bins = t + s.bin_every
    end
    return nothing
end

_inner(c::VehicleController) = c
_inner(c::Every) = _inner(c.inner)

_load255(x) = round(UInt8, 255 * clamp(x, 0.0, 1.0))

function _dyn_tags(sim::QSim, d::DynVehicle)
    c = _inner(d.controller)
    v = d.vehicle
    if c isa TransitEngine
        tv = c.vehicles[v]
        fam = d.mode === :rail ? :metro : d.mode === :tram ? :tram : :bus
        return family_code(fam), _load255(length(tv.onboard) / max(tv.capacity, 1))
    elseif c isa WasteSystem
        tr = c.trucks[c.veh_truck[v]]
        return family_code(:truck), _load255(tr.load / tr.capacity_kg)
    elseif c isa TaxiFleet
        st = c.vstatus[c.vindex[v]]
        code = st in (:to_dropoff, :at_dropoff, :alighting, :boarding) ? 0x02 :
               st in (:to_pickup, :at_pickup) ? 0x01 : 0x00
        return family_code(:taxi), code
    elseif c isa FreightFleet
        return family_code(:freight), 0x00
    elseif c isa EmergencyService
        k = c.uindex[v]
        fam = c.ukind[k] === :ambulance ? :ambulance : :fire
        return family_code(fam), UInt8(c.ustatus[k] in (:to_scene, :on_scene, :at_scene, :to_ed))
    end
    return family_code(:other), 0x00
end

function _link_point(net::Network, l::Integer, f::Float64)
    lk = net.links[l]
    a, b = net.nodes[lk.from], net.nodes[lk.to]
    return (Float32(a.x + f * (b.x - a.x)), Float32(a.y + f * (b.y - a.y)))
end

function _record!(s::PositionSampler, t, id, xy, fam, state, status)
    push!(s.t, t)
    push!(s.id, id)
    push!(s.x, xy[1])
    push!(s.y, xy[2])
    push!(s.family, fam)
    push!(s.state, state)
    push!(s.status, status)
    return nothing
end

function _vehicle_tags(sim::QSim, v::Int32)
    veh = sim.vehicles[v]
    veh.dyn == 0 && return family_code(veh.mode === :car ? :car : :other), 0x00
    return _dyn_tags(sim, sim.dyn[veh.dyn])
end

function _sample!(s::PositionSampler, sim::QSim, t::Float64)
    net, tick = sim.network, sim.config.tick
    vxy = s.vxy
    empty!(vxy)
    t32 = Float32(t)
    for l in sim.active
        q = sim.queues[l]
        ahead = 0.0
        for v in q.lane
            veh = sim.vehicles[v]
            fft = max(tick, q.length_m / min(q.freespeed, veh.max_speed))
            f = min((t - (veh.exit_time - fft)) / fft, 1 - ahead / q.storage)
            xy = _link_point(net, l, clamp(f, 0.0, 1.0))
            vxy[v] = xy
            _record!(s, t32, v, xy, _vehicle_tags(sim, v)..., _MOVING)
            ahead += veh.pce
        end
        for v in q.fast
            veh = sim.vehicles[v]
            fft = max(tick, q.length_m / min(q.freespeed, veh.max_speed))
            xy = _link_point(net, l, clamp((t - (veh.exit_time - fft)) / fft, 0.0, 1.0))
            vxy[v] = xy
            _record!(s, t32, v, xy, _vehicle_tags(sim, v)..., _MOVING)
        end
        for v in q.waiting
            xy = _link_point(net, l, 1.0)
            vxy[v] = xy
            _record!(s, t32, v, xy, _vehicle_tags(sim, v)..., _MOVING)
        end
    end
    for d in sim.dyn
        (d.state === :driving || d.state === :retired) && continue
        xy = _link_point(net, d.link, 1.0)
        vxy[d.vehicle] = xy
        _record!(s, t32, d.vehicle, xy, _dyn_tags(sim, d)..., d.state === :stopped ? _STOPPED : _IDLE)
    end
    for (p, w) in s.walkers
        if w.vehicle != 0 && haskey(vxy, w.vehicle)
            _record!(s, t32, -p, vxy[w.vehicle], w.family, 0x01, _MOVING)
        else
            f = w.dur > 0 ? clamp((t - w.t0) / w.dur, 0.0, 1.0) : 1.0
            xy = (Float32(w.x1 + f * (w.x2 - w.x1)), Float32(w.y1 + f * (w.y2 - w.y1)))
            _record!(s, t32, -p, xy, w.family, 0x00, _MOVING)
        end
    end
    push!(s.sample_times, t)
    s.io === nothing || _flush_sample!(s, t)
    return nothing
end

function _sample_bins!(s::PositionSampler, sim::QSim, t::Float64)
    systems = unique!([c for c in (_inner(tk.controller) for tk in sim.tickers) if c isa WasteSystem])
    isempty(systems) && return nothing
    fill = UInt8[]
    for sys in systems
        append!(fill, (round(UInt8, 100 * clamp(fill_fraction(b), 0.0, 1.0)) for b in sys.bins))
    end
    push!(s.bin_times, t)
    push!(s.bin_fill, fill)
    return nothing
end

# --- file format ---------------------------------------------------------------
#
# gzip stream: magic, then per sample `t::Float64, n::Int32` and the n
# records as columns id::Int32, x::Float32, y::Float32, family, state, status (UInt8).

const _POS_MAGIC = b"DYADPOS1"

function _write_block(io::IO, t::Float64, id, x, y, fam, state, status)
    write(io, t, Int32(length(id)))
    foreach(c -> write(io, c), (id, x, y, fam, state, status))
    return nothing
end

function _flush_sample!(s::PositionSampler, t::Float64)
    _write_block(s.io, t, s.id, s.x, s.y, s.family, s.state, s.status)
    foreach(empty!, (s.t, s.id, s.x, s.y, s.family, s.state, s.status))
    return nothing
end

Base.close(s::PositionSampler) = (s.io === nothing || (close(s.io); s.io = nothing); s)

"""
    positions(sampler) -> NamedTuple of columns

The records held in memory (all of them when the sampler has no `path`):
`t, id, x, y, family, state, status`; see [`PositionSampler`](@ref).
"""
positions(s::PositionSampler) = (t = s.t, id = s.id, x = s.x, y = s.y, family = s.family, state = s.state,
                                 status = s.status)

"""
    write_positions(path, sampler)

Write the in-memory records of `sampler` as a gzip file readable with
[`read_positions`](@ref).
"""
function write_positions(path::AbstractString, s::PositionSampler)
    io = CodecZlib.GzipCompressorStream(open(path, "w"))
    try
        write(io, _POS_MAGIC)
        for (t, r) in zip(s.sample_times, _sample_ranges(s.t, s.sample_times))
            _write_block(io, t, view(s.id, r), view(s.x, r), view(s.y, r), view(s.family, r), view(s.state, r),
                         view(s.status, r))
        end
    finally
        close(io)
    end
    return path
end

function _sample_ranges(tcol, times)
    out = UnitRange{Int}[]
    i = 1
    for t in times
        j = i
        while j <= length(tcol) && tcol[j] == Float32(t)
            j += 1
        end
        push!(out, i:j-1)
        i = j
    end
    return out
end

"""
    read_positions(path) -> NamedTuple of columns

Read a file written by a [`PositionSampler`](@ref) with `path` or by
[`write_positions`](@ref): columns `t, id, x, y, family, state, status`.
"""
function read_positions(path::AbstractString)
    io = CodecZlib.GzipDecompressorStream(open(path))
    cols = (t = Float32[], id = Int32[], x = Float32[], y = Float32[], family = UInt8[], state = UInt8[],
            status = UInt8[])
    try
        read(io, length(_POS_MAGIC)) == _POS_MAGIC || error("$path is not a positions file")
        while !eof(io)
            t = read(io, Float64)
            n = Int(read(io, Int32))
            append!(cols.t, fill(Float32(t), n))
            for (c, T) in ((cols.id, Int32), (cols.x, Float32), (cols.y, Float32), (cols.family, UInt8),
                           (cols.state, UInt8), (cols.status, UInt8))
                v = Vector{T}(undef, n)
                read!(io, v)
                append!(c, v)
            end
        end
    finally
        close(io)
    end
    return cols
end

"""
    bin_fill_table(sampler) -> (times, fill)

Bin fill samples: `fill[i, k]` is bin `i`'s fill in percent at `times[k]`
(bins of all waste systems, in system then bin order).
"""
bin_fill_table(s::PositionSampler) =
    (s.bin_times, isempty(s.bin_fill) ? zeros(UInt8, 0, 0) : reduce(hcat, s.bin_fill))

"""
    write_bin_fill(path, sampler, bins)

Write bin fill as CSV (gzip if `path` ends in `.gz`): one row per bin with
`bin, x, y` from `bins` (a vector of [`Bin`](@ref)) and a column `t<seconds>`
per sample holding the fill in percent.
"""
function write_bin_fill(path::AbstractString, s::PositionSampler, bins::AbstractVector{Bin})
    times, F = bin_fill_table(s)
    io = endswith(path, ".gz") ? CodecZlib.GzipCompressorStream(open(path, "w")) : open(path, "w")
    try
        println(io, join(["bin", "x", "y", ("t$(round(Int, t))" for t in times)...], ','))
        for (i, b) in enumerate(bins)
            println(io, join([_csvescape(b.name), round(b.x; digits = 1), round(b.y; digits = 1),
                              (Int(F[i, k]) for k in eachindex(times))...], ','))
        end
    finally
        close(io)
    end
    return path
end

# --- KPIs -----------------------------------------------------------------------

"""
    kpis(sim, items...; until = sim_time(sim)) -> NamedTuple

Summary of a run across the domains present in `items`: handlers
([`TripCounter`](@ref), [`TransitStats`](@ref), [`WasteStats`](@ref),
[`LinkVolumeCounter`](@ref), [`PositionSampler`](@ref)) and controllers
([`TaxiFleet`](@ref), [`FreightFleet`](@ref), [`EmergencyService`](@ref)).
Pass `name => item` to choose the field name (e.g. two taxi fleets);
otherwise fields are `trips`, `transit`, `waste`, `vehicle_km`, `samples`,
`taxi`, `freight`, `emergency`. Always has `time`, `persons`, `en_route`.
"""
function kpis(sim::QSim, items...; until::Real = sim_time(sim))
    out = Pair{Symbol,Any}[:time => sim_time(sim), :persons => length(sim.agents), :en_route => agents_en_route(sim)]
    for it in items
        name, h = it isa Pair ? (Symbol(it.first), it.second) : (nothing, it)
        k, v = _kpi(sim, h, until)
        push!(out, something(name, k) => v)
    end
    keys_ = first.(out)
    allunique(keys_) || throw(ArgumentError("duplicate KPI names $(keys_); pass name => item pairs"))
    return NamedTuple{Tuple(keys_)}(Tuple(last.(out)))
end

function _kpi(::QSim, c::TripCounter, until)
    modes = sort!(collect(union(keys(c.departures), keys(c.stucks))))
    by_mode = NamedTuple{Tuple(modes)}(Tuple((departed = departed(c, m), arrived = arrived(c, m), stuck = stuck(c, m),
                                              mean_travel_time_min = mean_travel_time(c, m) / 60) for m in modes))
    return :trips, (departed = departed(c), arrived = arrived(c), stuck = stuck(c), en_route = en_route(c),
                    mode_share = NamedTuple{Tuple(modes)}(Tuple(departed(c, m) / max(departed(c), 1) for m in modes)),
                    by_mode = by_mode)
end
_kpi(::QSim, st::TransitStats, until) =
    :transit, (boardings = boardings(st), passenger_km = passenger_km(st), mean_wait_s = mean_wait(st),
               denied_boardings = denied_boardings(st), runs = trips_served(st))
_kpi(::QSim, s::WasteStats, until) = :waste, waste_summary(s, until)
_kpi(sim::QSim, c::LinkVolumeCounter, until) =
    :vehicle_km, sum(sum(@view c.counts[l, :]) * sim.network.links[l].length_m for l in axes(c.counts, 1)) / 1000
_kpi(::QSim, s::PositionSampler, until) = :samples, length(s.sample_times)
_kpi(::QSim, f::TaxiFleet, until) = :taxi, taxi_kpis(f; until)
_kpi(::QSim, f::FreightFleet, until) = :freight, freight_kpis(f)
_kpi(::QSim, s::EmergencyService, until) = :emergency, emergency_kpis(s; until)
_kpi(sim::QSim, c::Every, until) = _kpi(sim, c.inner, until)
_kpi(::QSim, x, until) = throw(ArgumentError("kpis: no summary for $(typeof(x))"))
