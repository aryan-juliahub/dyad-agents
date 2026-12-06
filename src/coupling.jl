export CouplingInput, CouplingReadback, CouplingSpec, Cosim, CosimLog, run_cosim!, exchange!
export physics_read, physics_write!, physics_step!, MockPhysics, MTKPhysics
export cosim_series, write_cosim_csv
export PresenceCounter, presence, mean_presence!, people_accounted
export EventRate, rate!, IntervalSampler, mean_sample!
export ZoneCapacityRule, apply_rule!, active_zones

# --- physics protocol ---------------------------------------------------------

"""
    physics_read(physics) -> AbstractDict{String} or NamedTuple

Current values of the physics model's readbacks, keyed by readback name.
Part of the protocol [`run_cosim!`](@ref) drives; see also
[`physics_write!`](@ref) and [`physics_step!`](@ref).
"""
function physics_read end

"""
    physics_write!(physics, values::AbstractDict{String})

Set the physics model's inputs, keyed by input name. The values hold until
the next write.
"""
function physics_write! end

"""
    physics_step!(physics, Δt)

Advance the physics model by `Δt` seconds with the inputs last written.
"""
function physics_step! end

"""
    MTKPhysics(sys_or_prob; inputs, readbacks, tspan = (0.0, 86400.0), alg = nothing,
               abstol = 1e-6, reltol = 1e-6)

A ModelingToolkit model as co-simulation physics. Defined by the
`DyadAgentsMTKExt` extension, which loads with ModelingToolkit, SciMLBase
and SymbolicIndexingInterface. See `docs/coupling.md`.
"""
function MTKPhysics end

"""
    MockPhysics(update!; inputs = Dict(), outputs = Dict(), t = 0.0)

Pure-Julia physics for tests and examples. `physics_step!(m, Δt)` calls
`update!(outputs, inputs, t, Δt)`, which mutates `outputs`, then advances
`m.t`. `physics_read` returns a copy of `outputs`; `physics_write!` merges
into `inputs`. Every protocol call is recorded in `m.calls` as
`(:read | :write | :step, t)`.
"""
mutable struct MockPhysics{F}
    update!::F
    inputs::Dict{String,Any}
    outputs::Dict{String,Any}
    t::Float64
    calls::Vector{Tuple{Symbol,Float64}}
end
MockPhysics(update!; inputs = Dict{String,Any}(), outputs = Dict{String,Any}(), t::Real = 0.0) =
    MockPhysics(update!, Dict{String,Any}(inputs), Dict{String,Any}(outputs), Float64(t), Tuple{Symbol,Float64}[])

function physics_read(m::MockPhysics)
    push!(m.calls, (:read, m.t))
    return Dict{String,Any}(k => copy(v) for (k, v) in m.outputs)
end
function physics_write!(m::MockPhysics, values::AbstractDict)
    push!(m.calls, (:write, m.t))
    for (k, v) in values
        m.inputs[k] = v
    end
    return m
end
function physics_step!(m::MockPhysics, Δt::Real)
    push!(m.calls, (:step, m.t))
    m.update!(m.outputs, m.inputs, m.t, Float64(Δt))
    m.t += Δt
    return m
end

# --- coupling spec ------------------------------------------------------------

"""
    CouplingInput(name, getter)

An agent-to-physics value. Once per exchange, after the agents have
stepped over `[t0, t1)`, [`run_cosim!`](@ref) calls `getter(sim, t0, t1)`
and writes the result to the physics input `name`. Getters may keep state
(an interval average resets on each call); they are called exactly once
per exchange.
"""
struct CouplingInput
    name::String
    getter::Any
end

"""
    CouplingReadback(name, applier)

A physics-to-agent value. At the start of each exchange at time `t`,
[`run_cosim!`](@ref) reads the physics value `name` and calls
`applier(sim, value, t)`, which may change the agent simulation (capacity
factors, speeds, flags).
"""
struct CouplingReadback
    name::String
    applier::Any
end

"""
    CouplingSpec(inputs, readbacks)
    CouplingSpec(; inputs = CouplingInput[], readbacks = CouplingReadback[])

The values exchanged between an agent simulation and a physics model.
"""
struct CouplingSpec
    inputs::Vector{CouplingInput}
    readbacks::Vector{CouplingReadback}
end
CouplingSpec(; inputs = CouplingInput[], readbacks = CouplingReadback[]) =
    CouplingSpec(collect(CouplingInput, inputs), collect(CouplingReadback, readbacks))

"""
    CosimLog()

Time series of a co-simulation, one row per exchange: `t` (start of the
exchange), `readbacks` (values read at `t`), `inputs` (values computed
over `[t, t + Δt)` and written), `wall_agents` and `wall_physics`
(seconds spent stepping each side, readbacks counted with the agents).
"""
struct CosimLog
    t::Vector{Float64}
    readbacks::Vector{Dict{String,Any}}
    inputs::Vector{Dict{String,Any}}
    wall_agents::Vector{Float64}
    wall_physics::Vector{Float64}
end
CosimLog() = CosimLog(Float64[], Dict{String,Any}[], Dict{String,Any}[], Float64[], Float64[])
Base.length(log::CosimLog) = length(log.t)

"""
    cosim_series(log, name) -> Vector

Every logged value of the input or readback `name`, in exchange order.
Vector-valued entries give a vector of vectors.
"""
function cosim_series(log::CosimLog, name::AbstractString)
    !isempty(log.inputs) && haskey(log.inputs[1], name) && return [r[name] for r in log.inputs]
    !isempty(log.readbacks) && haskey(log.readbacks[1], name) && return [r[name] for r in log.readbacks]
    throw(KeyError(name))
end

"""
    write_cosim_csv(io, log)

One row per exchange: `t`, `wall_agents`, `wall_physics`, then every
readback and input. A vector value `v` of `name` becomes columns
`name[1]`, `name[2]`, …
"""
function write_cosim_csv(io::IO, log::CosimLog)
    isempty(log.t) && return nothing
    cols(d) = [(k, v) for k in sort!(collect(keys(d))) for v in (d[k],)]
    head = ["t", "wall_agents", "wall_physics"]
    for (k, v) in vcat(cols(log.readbacks[1]), cols(log.inputs[1]))
        v isa AbstractVector ? append!(head, ["$k[$i]" for i in eachindex(v)]) : push!(head, k)
    end
    println(io, join(head, ','))
    for i in eachindex(log.t)
        row = Any[log.t[i], log.wall_agents[i], log.wall_physics[i]]
        for (_, v) in vcat(cols(log.readbacks[i]), cols(log.inputs[i]))
            v isa AbstractVector ? append!(row, v) : push!(row, v)
        end
        println(io, join(row, ','))
    end
    return nothing
end

"""
    Cosim(sim, spec; Δt = 300.0)

A co-simulation of the agent simulation `sim` (a [`QSim`](@ref)) and a
physics model, exchanging the values of `spec` every `Δt` seconds of
simulated time. Run it with [`run_cosim!`](@ref); the record is in
`cosim.log`.
"""
struct Cosim{S}
    sim::S
    spec::CouplingSpec
    Δt::Float64
    log::CosimLog
end
function Cosim(sim, spec::CouplingSpec; Δt::Real = 300.0)
    Δt > 0 || throw(ArgumentError("Δt must be > 0"))
    return Cosim(sim, spec, Float64(Δt), CosimLog())
end

_lookup(vals::AbstractDict, k) = vals[k]
_lookup(vals::NamedTuple, k) = vals[Symbol(k)]

"""
    exchange!(cosim, physics, Δt = cosim.Δt)

One exchange from the agents' current time `t0`:

1. read the physics readbacks;
2. apply them to the agents;
3. step the agents to `t1 = t0 + Δt`;
4. compute the inputs over `[t0, t1)`;
5. write them to the physics;
6. step the physics by `Δt`.

Appends one row to `cosim.log`.
"""
function exchange!(c::Cosim, physics, Δt::Real = c.Δt)
    sim = c.sim
    t0 = sim_time(sim)
    tic = time_ns()
    vals = physics_read(physics)
    rb = Dict{String,Any}()
    for r in c.spec.readbacks
        v = _lookup(vals, r.name)
        rb[r.name] = v
        r.applier(sim, v, t0)
    end
    step!(sim, Δt)
    t1 = sim_time(sim)
    inp = Dict{String,Any}(i.name => i.getter(sim, t0, t1) for i in c.spec.inputs)
    t_agents = (time_ns() - tic) / 1e9
    tic = time_ns()
    physics_write!(physics, inp)
    physics_step!(physics, t1 - t0)
    t_physics = (time_ns() - tic) / 1e9
    log = c.log
    push!(log.t, t0); push!(log.readbacks, rb); push!(log.inputs, inp)
    push!(log.wall_agents, t_agents); push!(log.wall_physics, t_physics)
    return c
end

"""
    run_cosim!(cosim, physics; until) -> cosim

Repeat [`exchange!`](@ref) until the agents reach `until`. The last
exchange is shortened to end at `until`. `physics` is any object with
methods for [`physics_read`](@ref), [`physics_write!`](@ref) and
[`physics_step!`](@ref), e.g. a [`MockPhysics`](@ref) or an
[`MTKPhysics`](@ref). The physics clock must start at the agents' time.
"""
function run_cosim!(c::Cosim, physics; until::Real)
    while sim_time(c.sim) < until - 1e-9
        exchange!(c, physics, min(c.Δt, until - sim_time(c.sim)))
    end
    return c
end

# --- input helpers ------------------------------------------------------------

"""
    PresenceCounter(population, zone_of_link, nzones; travellers = :origin)

Counts the persons of `population` present in each of `nzones` zones, as
an event handler on `sim.bus`. `zone_of_link[l]` is the zone of link `l`
(`0` = outside every zone). A person is where their current activity is;
with `travellers = :origin` a person on a leg still counts in the zone of
the activity they left, so every person is always somewhere, and with
`travellers = :none` they count in no zone until they arrive. Persons
removed as stuck count as `lost`.

[`presence`](@ref) gives the counts now; [`mean_presence!`](@ref) the
time average over an exchange interval.
"""
mutable struct PresenceCounter
    zone_of_link::Vector{Int32}
    travellers::Symbol
    where::Vector{Int32}
    counts::Vector{Int}
    outside::Int
    travelling::Int
    lost::Int
    integral::Vector{Float64}
    tlast::Vector{Float64}
end

const _OUTSIDE = Int32(0)
const _TRAVELLING = Int32(-1)
const _LOST = Int32(-2)
const _NOPLAN = Int32(-3)

function PresenceCounter(pop::Population, zone_of_link::AbstractVector{<:Integer}, nzones::Integer;
                         travellers::Symbol = :origin, t0::Real = 0.0)
    travellers in (:origin, :none) || throw(ArgumentError("travellers must be :origin or :none"))
    all(z -> 0 <= z <= nzones, zone_of_link) || throw(ArgumentError("zones must be in 0:$nzones"))
    pc = PresenceCounter(Int32.(zone_of_link), travellers, fill(_NOPLAN, length(pop.persons)), zeros(Int, nzones),
                         0, 0, 0, zeros(nzones), fill(Float64(t0), nzones))
    for p in pop.persons
        isempty(p.plans) && continue
        a = selected_plan(p).elements[1]
        _move!(pc, p.id, pc.zone_of_link[a.link], Float64(t0))
    end
    return pc
end

function _move!(pc::PresenceCounter, p::Integer, to::Int32, t::Float64)
    from = pc.where[p]
    from == to && return nothing
    _leave!(pc, from, t)
    _enter!(pc, to, t)
    pc.where[p] = to
    return nothing
end

function _settle!(pc::PresenceCounter, z::Int32, t::Float64)
    pc.integral[z] += pc.counts[z] * (t - pc.tlast[z])
    pc.tlast[z] = t
    return nothing
end

function _leave!(pc::PresenceCounter, z::Int32, t::Float64)
    if z > 0
        _settle!(pc, z, t); pc.counts[z] -= 1
    elseif z == _OUTSIDE
        pc.outside -= 1
    elseif z == _TRAVELLING
        pc.travelling -= 1
    elseif z == _LOST
        pc.lost -= 1
    end
    return nothing
end

function _enter!(pc::PresenceCounter, z::Int32, t::Float64)
    if z > 0
        _settle!(pc, z, t); pc.counts[z] += 1
    elseif z == _OUTSIDE
        pc.outside += 1
    elseif z == _TRAVELLING
        pc.travelling += 1
    elseif z == _LOST
        pc.lost += 1
    end
    return nothing
end

handle!(pc::PresenceCounter, e::ActivityStart) = _move!(pc, e.person, pc.zone_of_link[e.link], e.time)
handle!(pc::PresenceCounter, e::ActivityEnd) =
    pc.travellers === :none ? _move!(pc, e.person, _TRAVELLING, e.time) : nothing
handle!(pc::PresenceCounter, e::PersonStuck) = _move!(pc, e.person, _LOST, e.time)

"Persons present in each zone now."
presence(pc::PresenceCounter) = copy(pc.counts)

"""
    people_accounted(pc) -> NamedTuple

`(zones, outside, travelling, lost, total)`: where every person with a
plan is. `total` equals the number of persons with a plan.
"""
function people_accounted(pc::PresenceCounter)
    z = sum(pc.counts)
    return (zones = z, outside = pc.outside, travelling = pc.travelling, lost = pc.lost,
            total = z + pc.outside + pc.travelling + pc.lost)
end

"""
    mean_presence!(pc, t0, t1) -> Vector{Float64}

Time-averaged presence per zone over `[t0, t1)`, then restart the average
at `t1`. Call it once per interval, with `t0` the end of the last one.
"""
function mean_presence!(pc::PresenceCounter, t0::Real, t1::Real)
    t1 > t0 || return Float64.(pc.counts)
    for z in eachindex(pc.counts)
        _settle!(pc, Int32(z), Float64(t1))
    end
    m = pc.integral ./ (t1 - t0)
    fill!(pc.integral, 0.0)
    return m
end

"""
    EventRate(kind, field = nothing; zone_of = nothing, nzones = 0)

Sums `e.data[field]` (or counts events, when `field === nothing`) of
every `ControllerEvent` of `kind` on `sim.bus`. [`rate!`](@ref) returns
the sum per second over an interval and restarts it. With a function
`zone_of(e) -> zone` and `nzones`, it keeps one sum per zone. `total` is
the cumulative sum.
"""
mutable struct EventRate
    kind::Symbol
    field::Union{Nothing,Symbol}
    zone_of::Any
    acc::Vector{Float64}
    total::Float64
end
EventRate(kind::Symbol, field::Union{Nothing,Symbol} = nothing; zone_of = nothing, nzones::Integer = 0) =
    EventRate(kind, field, zone_of, zeros(zone_of === nothing ? 1 : nzones), 0.0)

function handle!(r::EventRate, e::ControllerEvent)
    e.kind === r.kind || return nothing
    x = r.field === nothing ? 1.0 : Float64(e.data[r.field])
    z = r.zone_of === nothing ? 1 : r.zone_of(e)
    z > 0 && (r.acc[z] += x)
    r.total += x
    return nothing
end

"""
    rate!(r, t0, t1) -> Float64 or Vector{Float64}

What `r` summed since the last call, divided by `t1 - t0`; restarts the
sum. A scalar without `zone_of`, else one value per zone.
"""
function rate!(r::EventRate, t0::Real, t1::Real)
    v = r.acc ./ (t1 - t0)
    fill!(r.acc, 0.0)
    return r.zone_of === nothing ? v[1] : v
end

"""
    IntervalSampler(f, interval)

A controller that calls `f(sim, t)` every `interval` seconds (register it
with `add_controller!(sim, s)`); [`mean_sample!`](@ref) gives the mean of
the samples since the last call. `f` may return a number or a vector.
"""
mutable struct IntervalSampler{F} <: VehicleController
    f::F
    interval::Float64
    sum::Any
    n::Int
end
IntervalSampler(f, interval::Real) = IntervalSampler(f, Float64(interval), nothing, 0)
wants_tick(::IntervalSampler) = true
tick_interval(s::IntervalSampler) = s.interval
function tick!(s::IntervalSampler, sim, t)
    v = s.f(sim, t)
    s.sum = s.sum === nothing ? copy(v) : s.sum .+ v
    s.n += 1
    return nothing
end

"""
    mean_sample!(s, default) -> mean

Mean of the samples since the last call (`default` if there were none);
restarts the mean.
"""
function mean_sample!(s::IntervalSampler, default)
    s.n == 0 && return default
    m = s.sum ./ s.n
    s.sum, s.n = nothing, 0
    return m
end

# --- readback helpers ---------------------------------------------------------

"""
    ZoneCapacityRule(links_by_zone, factor_of_link; key = :outage, trigger)

A readback that degrades link capacity zone by zone. Given one value per
zone, [`apply_rule!`](@ref) calls `trigger(value) -> Bool` for each zone;
on a `false → true` change it pushes the capacity factor `key` with
`factor_of_link(l)` on every link of the zone, on `true → false` it pops
it. Applying the same values again changes nothing. Each change emits a
`ControllerEvent` `:<key>_start` or `:<key>_end` with `(zone,)` and is
logged in `changes` as `(t, zone, active)`.
"""
mutable struct ZoneCapacityRule
    links::Vector{Vector{Int32}}
    factors::Vector{Vector{Float64}}
    key::Symbol
    trigger::Any
    active::BitVector
    changes::Vector{Tuple{Float64,Int,Bool}}
end
function ZoneCapacityRule(links_by_zone::AbstractVector, factor_of_link; key::Symbol = :outage, trigger)
    links = [Int32.(ls) for ls in links_by_zone]
    factors = [Float64[factor_of_link(l) for l in ls] for ls in links]
    return ZoneCapacityRule(links, factors, key, trigger, falses(length(links)), Tuple{Float64,Int,Bool}[])
end

"Zones whose rule is in force."
active_zones(r::ZoneCapacityRule) = findall(r.active)

"""
    apply_rule!(rule, sim, values, t) -> Vector{Int}

Apply `rule` for the zone values `values` at time `t`; returns the zones
that changed.
"""
function apply_rule!(r::ZoneCapacityRule, sim::QSim, values::AbstractVector, t::Real)
    length(values) == length(r.links) || throw(DimensionMismatch("$(length(values)) values for $(length(r.links)) zones"))
    changed = Int[]
    for z in eachindex(r.links)
        on = r.trigger(values[z])::Bool
        on == r.active[z] && continue
        for (l, f) in zip(r.links[z], r.factors[z])
            on ? push_capacity_factor!(sim, l, r.key, f) : pop_capacity_factor!(sim, l, r.key)
        end
        r.active[z] = on
        push!(r.changes, (Float64(t), z, on))
        emit!(sim.bus, ControllerEvent(t, 0, Symbol(r.key, on ? "_start" : "_end"), (zone = z,)))
        push!(changed, z)
    end
    return changed
end
(r::ZoneCapacityRule)(sim, values, t) = (apply_rule!(r, sim, values, t); nothing)
