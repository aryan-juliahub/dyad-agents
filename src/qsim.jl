export SimConfig, QSim, run!, step!, sim_time, is_finished
export agents_en_route, link_vehicle_count, link_occupancy, link_storage, set_link_capacity!
export link_capacity, push_capacity_factor!, pop_capacity_factor!, capacity_factors
export agent_state, AT_ACTIVITY, DRIVING, TELEPORTING, DONE, ABORTED
export set_departure_handler!, handle_departure!, resume_plan!

"""
    SimConfig(; kwargs...)

Settings of a [`QSim`](@ref) run. All times in seconds since midnight.

- `start_time = 0.0`, `end_time = 30 * 3600.0`: simulated window
- `tick = 1.0`: time step of the queue model
- `flow_capacity_factor = 1.0`, `storage_capacity_factor = 1.0`: scale link
  capacities for a population sample (use the sample fraction for both)
- `stuck_time = 10.0`: how long the head of a link may wait for space
  downstream before it is forced on (`remove_stuck = false`, MATSim's
  default) or removed from the simulation with a [`PersonStuck`](@ref) event
  (`remove_stuck = true`). `Inf` disables it.
- `cell_size = 7.5`: metres of jam per PCE, for storage capacity
- `network_modes = [:car]`: modes driven through link queues; other modes
  are teleported
- `teleport_speed`: mode → m/s for teleported legs without a finite
  `travel_time`; `default_teleport_speed` for unlisted modes
- `beeline_factor = 1.3`: detour factor on the straight-line distance of a
  teleported leg
"""
Base.@kwdef struct SimConfig
    start_time::Float64 = 0.0
    end_time::Float64 = 30 * 3600.0
    tick::Float64 = 1.0
    flow_capacity_factor::Float64 = 1.0
    storage_capacity_factor::Float64 = 1.0
    stuck_time::Float64 = 10.0
    remove_stuck::Bool = false
    cell_size::Float64 = DEFAULT_CELL_SIZE
    network_modes::Vector{Symbol} = [:car]
    teleport_speed::Dict{Symbol,Float64} = Dict(:walk => 1.34, :bike => 4.17, :pt => 6.94)
    default_teleport_speed::Float64 = 4.0
    beeline_factor::Float64 = 1.3
end

"Agent states reported by [`agent_state`](@ref)."
const AT_ACTIVITY = 0x00
const DRIVING = 0x01
const TELEPORTING = 0x02
const DONE = 0x03
const ABORTED = 0x04

mutable struct Agent
    elem::Int32
    state::UInt8
    own_vehicle::Int32
end

mutable struct SimVehicle
    driver::Int32
    route::Vector{Int32}
    pos::Int32
    exit_time::Float64
    pce::Float64
    max_speed::Float64
    mode::Symbol
    dyn::Int32
    priority::Bool
end
SimVehicle(driver, route, pos, exit_time, pce, max_speed, mode) =
    SimVehicle(driver, route, pos, exit_time, pce, max_speed, mode, 0, false)

"""
    VehicleController

Supertype of the controllers that drive dynamic vehicles (taxis, trucks,
buses, ambulances). See [`add_dynamic_vehicle!`](@ref) and
`docs/controllers.md` for the callback protocol.
"""
abstract type VehicleController end

mutable struct DynVehicle
    vehicle::Int32
    controller::VehicleController
    mode::Symbol
    link::Int32
    state::Symbol
    tag::Symbol
    wake_pending::Bool
    wake_seq::Int64
    in_idle::Bool
end

mutable struct Ticker
    controller::VehicleController
    interval::Float64
    next_due::Float64
    after_wakeups::Bool
end

# A link is a FIFO `lane` of vehicles that entered it, plus `waiting`
# vehicles that departed from it and sit at its downstream end. Both drain
# through the link's outflow slot; only `lane` vehicles use storage.
# Priority vehicles in `fast` use neither the slot nor storage.
mutable struct LinkQueue
    lane::Deque{Int32}
    waiting::Deque{Int32}
    fast::Vector{Int32}
    used::Float64
    storage::Float64
    headway::Float64
    next_slot::Float64
    blocked_since::Float64
    length_m::Float64
    freespeed::Float64
    capacity_vph::Float64
    base_storage::Float64
end

function LinkQueue(l::Link, cfg::SimConfig)
    storage = max(storage_capacity(l; cell_size = cfg.cell_size) * cfg.storage_capacity_factor, 1.0)
    return LinkQueue(Deque{Int32}(), Deque{Int32}(), Int32[], 0.0, storage, _headway(l.capacity_vph, cfg),
                     -Inf, NaN, l.length_m, l.freespeed_mps, l.capacity_vph, storage)
end

struct CapacityFactor
    key::Symbol
    factor::Float64
    storage::Bool
end

_headway(capacity_vph, cfg) = 3600.0 / (capacity_vph * cfg.flow_capacity_factor)

"""
    QSim(network, population; config = SimConfig(), rng = StableRNG(0), bus = EventBus(),
         router = nothing, travel_times = nothing)

A MATSim-style queue simulation of the selected plans of `population` on
`network`. Subscribe handlers to `sim.bus` (or pass a prepared `bus`), then
call [`run!`](@ref) or [`step!`](@ref).

Model, per tick of `config.tick` seconds at time `t`:

1. Agents whose activity ends (or whose teleported leg arrives) at or before
   `t` act: end activity → depart. Network-mode legs place the vehicle at the
   end of `route[1]`; other legs are teleported.
2. Nodes downstream of links with vehicles are processed in an order
   shuffled by `rng`. At each node, in-links with vehicles take turns in a
   random order where a link's chance to go next is proportional to its
   outflow capacity (MATSim's merge rule), so when downstream space is
   scarce the in-links share it by capacity. A link's front vehicle may leave when its free-flow exit time has passed
   (lane vehicles; departing vehicles wait behind them), the link's outflow
   capacity allows it (one PCE every `3600 / capacity_vph` s, carried over
   between ticks), and the next link has free storage (`used < storage`).
   Otherwise the link blocks (spillback). A vehicle reaching the end of its
   last route link arrives without using outflow capacity.

Every link takes at least one tick to cross. Vehicle ids in events are
`population.vehicles` ids; persons without a vehicle for a network mode get
a private [`DEFAULT_CAR`](@ref) numbered after them, and dynamic vehicles
([`add_dynamic_vehicle!`](@ref)) are numbered after those.

`router` (a [`Router`](@ref), built on first use when `nothing`) and
`travel_times` (free flow when `nothing`) route dynamic vehicles.
"""
mutable struct QSim{R<:AbstractRNG}
    network::Network
    population::Population
    config::SimConfig
    bus::EventBus
    rng::R
    ticks::Int64
    queues::Vector{LinkQueue}
    vehicles::Vector{SimVehicle}
    agents::Vector{Agent}
    agenda::BinaryMinHeap{Tuple{Float64,Int64,Int32}}
    seq::Int64
    active::Vector{Int32}
    is_active::BitVector
    link_to::Vector{Int32}
    node_work::Vector{Int32}
    node_marked::BitVector
    in_buf::Vector{Int32}
    w_buf::Vector{Float64}
    n_on_network::Int
    n_teleporting::Int
    dyn::Vector{DynVehicle}
    tickers::Vector{Ticker}
    router::Union{Nothing,Router}
    travel_times::Union{Nothing,TravelTimes}
    departure_handlers::Dict{Symbol,Any}
    capacity_factors::Dict{Int32,Vector{CapacityFactor}}
end

function QSim(net::Network, pop::Population; config::SimConfig = SimConfig(),
              rng::AbstractRNG = StableRNG(0), bus::EventBus = EventBus(),
              router::Union{Nothing,Router} = nothing, travel_times::Union{Nothing,TravelTimes} = nothing)
    config.tick > 0 || throw(ArgumentError("tick must be > 0"))
    config.flow_capacity_factor > 0 && config.storage_capacity_factor > 0 ||
        throw(ArgumentError("capacity factors must be > 0"))
    queues = [LinkQueue(l, config) for l in net.links]
    vehicles = [SimVehicle(0, Int32[], 0, 0.0, pce(v), max_speed(v), v.type.id, 0, v.type.priority)
                for v in pop.vehicles]
    sim = QSim(net, pop, config, bus, rng, Int64(0), queues, vehicles, Agent[],
               BinaryMinHeap{Tuple{Float64,Int64,Int32}}(), Int64(0), Int32[],
               falses(num_links(net)), Int32[l.to for l in net.links], Int32[], falses(num_nodes(net)),
               Int32[], Float64[], 0, 0, DynVehicle[], Ticker[], router, travel_times, Dict{Symbol,Any}(),
               Dict{Int32,Vector{CapacityFactor}}())
    for p in pop.persons
        agent = Agent(1, DONE, 0)
        push!(sim.agents, agent)
        isempty(p.plans) && continue
        plan = selected_plan(p)
        validate_plan(plan, net; network_modes = config.network_modes)
        for (i, e) in enumerate(plan.elements)
            (e isa Leg && e.mode in config.network_modes) || continue
            isempty(e.route) && throw(ArgumentError(
                "person $(p.name), element $i: $(e.mode) leg has no route; route the population first"))
            if !haskey(p.vehicles, e.mode) && agent.own_vehicle == 0
                push!(vehicles, SimVehicle(0, Int32[], 0, 0.0, DEFAULT_CAR.pce, DEFAULT_CAR.max_speed_mps, :car))
                agent.own_vehicle = length(vehicles)
            end
        end
        length(plan.elements) == 1 && continue
        agent.state = AT_ACTIVITY
        _schedule_activity_end!(sim, p.id, plan.elements[1], config.start_time)
    end
    return sim
end

Base.show(io::IO, sim::QSim) = print(io, "QSim(t = ", sim_time(sim), " s, ", length(sim.agents), " agents, ",
                                     sim.n_on_network, " vehicles on network)")

"Current simulation time in seconds since midnight (the next tick to run)."
sim_time(sim::QSim) = sim.config.start_time + sim.ticks * sim.config.tick

"Agents currently travelling: vehicles on the network (dynamic ones included) plus teleporting agents."
agents_en_route(sim::QSim) = sim.n_on_network + sim.n_teleporting

"Number of vehicles on `link`, including vehicles waiting to depart from it."
link_vehicle_count(sim::QSim, link::Integer) =
    (q = sim.queues[link]; length(q.lane) + length(q.waiting) + length(q.fast))

"PCE currently using the storage of `link` (departing vehicles don't)."
link_occupancy(sim::QSim, link::Integer) = sim.queues[link].used

"Effective storage capacity of `link` in PCE, after the storage factor and any storage-scaling [`push_capacity_factor!`](@ref)."
link_storage(sim::QSim, link::Integer) = sim.queues[link].storage

"State of a person: `AT_ACTIVITY`, `DRIVING`, `TELEPORTING`, `DONE` (last activity) or `ABORTED`."
agent_state(sim::QSim, person::Integer) = sim.agents[person].state

"`true` when nobody is travelling and nothing (activity end, stop end, wake-up) is scheduled."
is_finished(sim::QSim) = agents_en_route(sim) == 0 && isempty(sim.agenda)

"""
    set_link_capacity!(sim, link, capacity_vph)

Set the base outflow capacity of `link` during a run. Factors pushed with
[`push_capacity_factor!`](@ref) still multiply it, and so does the flow
capacity factor of the [`SimConfig`](@ref).
"""
function set_link_capacity!(sim::QSim, link::Integer, capacity_vph::Real)
    (isfinite(capacity_vph) && capacity_vph >= 0) ||
        throw(ArgumentError("capacity must be finite and >= 0, got $capacity_vph"))
    sim.queues[link].capacity_vph = capacity_vph
    _apply_capacity!(sim, Int32(link))
    return nothing
end

"""
    link_capacity(sim, link) -> Float64

Current outflow capacity of `link` in PCE per hour: its base capacity (the
network's, or the last [`set_link_capacity!`](@ref)) times every factor of
[`capacity_factors`](@ref). The flow capacity factor of the sample is not
included.
"""
function link_capacity(sim::QSim, link::Integer)
    c = sim.queues[link].capacity_vph
    for f in get(sim.capacity_factors, Int32(link), CapacityFactor[])
        c *= f.factor
    end
    return c
end

"""
    push_capacity_factor!(sim, link, key, factor; storage = false)

Multiply the outflow capacity of `link` by `factor` (≥ 0; `0` stops all
outflow) until [`pop_capacity_factor!`](@ref)`(sim, link, key)`. With
`storage = true` the link's storage is scaled too. Factors under different
keys (e.g. `:double_parking` and `:outage`) stack by multiplication;
pushing an existing key replaces its factor.
"""
function push_capacity_factor!(sim::QSim, link::Integer, key::Symbol, factor::Real; storage::Bool = false)
    (isfinite(factor) && factor >= 0) || throw(ArgumentError("capacity factor must be finite and >= 0, got $factor"))
    fs = get!(() -> CapacityFactor[], sim.capacity_factors, Int32(link))
    i = findfirst(f -> f.key === key, fs)
    i === nothing ? push!(fs, CapacityFactor(key, factor, storage)) : (fs[i] = CapacityFactor(key, factor, storage))
    _apply_capacity!(sim, Int32(link))
    return nothing
end

"""
    pop_capacity_factor!(sim, link, key) -> factor or nothing

Remove the factor `key` from `link` and return it; `nothing` if `link` has
no factor under `key`.
"""
function pop_capacity_factor!(sim::QSim, link::Integer, key::Symbol)
    fs = get(sim.capacity_factors, Int32(link), nothing)
    fs === nothing && return nothing
    i = findfirst(f -> f.key === key, fs)
    i === nothing && return nothing
    f = fs[i]
    deleteat!(fs, i)
    isempty(fs) && delete!(sim.capacity_factors, Int32(link))
    _apply_capacity!(sim, Int32(link))
    return f.factor
end

"Factors applied to `link`, as `key => factor` pairs in the order they were pushed."
capacity_factors(sim::QSim, link::Integer) =
    [f.key => f.factor for f in get(sim.capacity_factors, Int32(link), CapacityFactor[])]

function _apply_capacity!(sim::QSim, l::Int32)
    q = sim.queues[l]
    storage = q.base_storage
    for f in get(sim.capacity_factors, l, CapacityFactor[])
        f.storage && (storage *= f.factor)
    end
    q.headway = _headway(link_capacity(sim, l), sim.config)
    q.storage = storage
    return nothing
end

"""
    step!(sim, Δt) -> sim

Advance the simulation by `Δt` seconds (rounded up to whole ticks). Spans
with no vehicle on the network skip ahead to the next scheduled activity end,
stop end, wake-up or controller tick.
"""
function step!(sim::QSim, Δt::Real)
    cfg = sim.config
    target = sim.ticks + ceil(Int64, Δt / cfg.tick - 1e-9)
    while sim.ticks < target
        if isempty(sim.active)
            tnext = isempty(sim.agenda) ? Inf : first(sim.agenda)[1]
            isempty(sim.tickers) || (tnext = min(tnext, _next_tick_due(sim)))
            if !isfinite(tnext)
                sim.ticks = target
                break
            end
            next = ceil(Int64, (tnext - cfg.start_time) / cfg.tick - 1e-9)
            if next > sim.ticks
                sim.ticks = min(next, target)
                continue
            end
        end
        _tick!(sim)
        sim.ticks += 1
    end
    return sim
end

"""
    run!(sim; until = sim.config.end_time) -> sim

Run until simulated time `until`.
"""
run!(sim::QSim; until::Real = sim.config.end_time) = step!(sim, until - sim_time(sim))

function _tick!(sim::QSim)
    t = sim_time(sim)
    isempty(sim.tickers) || _run_tickers!(sim, t, false)
    _process_wakeups!(sim, t)
    if !isempty(sim.tickers)
        _run_tickers!(sim, t, true) && _process_wakeups!(sim, t)
    end
    nodes = sim.node_work
    empty!(nodes)
    for l in sim.active
        n = sim.link_to[l]
        if !sim.node_marked[n]
            sim.node_marked[n] = true
            push!(nodes, n)
        end
    end
    shuffle!(sim.rng, nodes)
    for n in nodes
        sim.node_marked[n] = false
        _move_node!(sim, n, t)
    end
    filter!(sim.active) do l
        q = sim.queues[l]
        keep = !(isempty(q.lane) && isempty(q.waiting) && isempty(q.fast))
        sim.is_active[l] = keep
        keep
    end
    return nothing
end

function _process_wakeups!(sim::QSim, t::Float64)
    agenda = sim.agenda
    while !isempty(agenda) && first(agenda)[1] <= t + 1e-9
        _, s, p = pop!(agenda)
        p > 0 ? _wake!(sim, p, t) : _dyn_wake!(sim, -p, t, s)
    end
    return nothing
end

@inline function _activate!(sim::QSim, l::Int32)
    if !sim.is_active[l]
        sim.is_active[l] = true
        push!(sim.active, l)
    end
    return nothing
end

function _activity_end_time(a::Activity, start::Float64)
    t = min(isnan(a.end_time) ? Inf : a.end_time, isnan(a.max_duration) ? Inf : start + a.max_duration)
    return t
end

function _schedule!(sim::QSim, t::Float64, person::Int32)
    sim.seq += 1
    push!(sim.agenda, (t, sim.seq, person))
    return nothing
end

function _schedule_activity_end!(sim::QSim, person::Int32, a::Activity, start::Float64)
    t = _activity_end_time(a, start)
    isfinite(t) && _schedule!(sim, max(t, start), person)
    return nothing
end

function _wake!(sim::QSim, p::Int32, t::Float64)
    agent = sim.agents[p]
    plan = selected_plan(sim.population.persons[p])
    if agent.state == AT_ACTIVITY
        act = plan.elements[agent.elem]::Activity
        emit!(sim.bus, ActivityEnd(t, p, act.link, act.type))
        agent.elem += 1
        _depart!(sim, p, agent, plan, t)
    elseif agent.state == TELEPORTING
        sim.n_teleporting -= 1
        _arrive!(sim, p, agent, plan, t)
    end
    return nothing
end

function _activity_xy(net::Network, a::Activity)
    (isfinite(a.x) && isfinite(a.y)) && return (a.x, a.y)
    l = net.links[a.link]
    f, g = net.nodes[l.from], net.nodes[l.to]
    return ((f.x + g.x) / 2, (f.y + g.y) / 2)
end

function _teleport_time(sim::QSim, leg::Leg, from::Activity, to::Activity)
    isfinite(leg.travel_time) && return leg.travel_time
    cfg = sim.config
    (x1, y1) = _activity_xy(sim.network, from)
    (x2, y2) = _activity_xy(sim.network, to)
    speed = get(cfg.teleport_speed, leg.mode, cfg.default_teleport_speed)
    return hypot(x2 - x1, y2 - y1) * cfg.beeline_factor / speed
end

function _depart!(sim::QSim, p::Int32, agent::Agent, plan::Plan, t::Float64)
    leg = plan.elements[agent.elem]::Leg
    from = plan.elements[agent.elem-1]::Activity
    emit!(sim.bus, PersonDeparture(t, p, from.link, leg.mode))
    if !(leg.mode in sim.config.network_modes)
        agent.state = TELEPORTING
        sim.n_teleporting += 1
        h = get(sim.departure_handlers, leg.mode, nothing)
        h === nothing || return handle_departure!(h, sim, p, agent.elem, t)
        _schedule!(sim, t + _teleport_time(sim, leg, from, plan.elements[agent.elem+1]::Activity), p)
        return nothing
    end
    v = Int32(get(sim.population.persons[p].vehicles, leg.mode, agent.own_vehicle))
    veh = sim.vehicles[v]
    veh.driver == 0 || error("vehicle $v is already on the network (person $p, t = $t)")
    route = leg.route
    emit!(sim.bus, PersonEntersVehicle(t, p, v))
    emit!(sim.bus, VehicleEntersTraffic(t, p, v, route[1], leg.mode))
    agent.state = DRIVING
    veh.driver = p
    veh.route = route
    veh.pos = 1
    veh.exit_time = t
    veh.mode = leg.mode
    sim.n_on_network += 1
    if length(route) == 1
        _finish_drive!(sim, v, route[1], t)
    else
        _enter_traffic!(sim, v, veh, route[1])
    end
    return nothing
end

"""
    set_departure_handler!(sim, mode, handler)

Hand legs of the teleported `mode` to `handler` instead of teleporting them:
at departure the simulation calls [`handle_departure!`](@ref)`(handler, sim,
person, leg_index, t)`, and the handler ends the leg with [`resume_plan!`](@ref).
"""
function set_departure_handler!(sim::QSim, mode::Symbol, handler)
    mode in sim.config.network_modes && throw(ArgumentError("$mode is a network mode; only teleported modes can be handed off"))
    sim.departure_handlers[mode] = handler
    return handler
end

"""
    handle_departure!(handler, sim, person, leg_index, t)

Called when `person` starts leg `selected_plan(person).elements[leg_index]`
of a mode registered with [`set_departure_handler!`](@ref). The person counts
as teleporting until the handler calls [`resume_plan!`](@ref).
"""
function handle_departure! end

"""
    resume_plan!(sim, person, t)

End the handed-off leg of `person` at time `t` (normally `sim_time(sim)`):
the person arrives at the next activity's link and continues the plan.
"""
function resume_plan!(sim::QSim, p::Integer, t::Real)
    agent = sim.agents[p]
    agent.state == TELEPORTING || throw(ArgumentError("person $p is not on a handed-off leg"))
    sim.n_teleporting -= 1
    _arrive!(sim, Int32(p), agent, selected_plan(sim.population.persons[p]), Float64(t))
    return nothing
end

function _enter_traffic!(sim::QSim, v::Int32, veh::SimVehicle, l::Int32)
    q = sim.queues[l]
    veh.priority ? push!(q.fast, v) : push!(q.waiting, v)
    _activate!(sim, l)
    return nothing
end

_end_drive!(sim::QSim, v::Int32, veh::SimVehicle, l::Int32, t::Float64) =
    veh.dyn == 0 ? _finish_drive!(sim, v, l, t) : _dyn_arrive!(sim, veh.dyn, l, t)

function _finish_drive!(sim::QSim, v::Int32, l::Int32, t::Float64)
    veh = sim.vehicles[v]
    p = veh.driver
    emit!(sim.bus, VehicleLeavesTraffic(t, p, v, l, veh.mode))
    emit!(sim.bus, PersonLeavesVehicle(t, p, v))
    veh.driver = 0
    sim.n_on_network -= 1
    _arrive!(sim, p, sim.agents[p], selected_plan(sim.population.persons[p]), t)
    return nothing
end

function _arrive!(sim::QSim, p::Int32, agent::Agent, plan::Plan, t::Float64)
    leg = plan.elements[agent.elem]::Leg
    agent.elem += 1
    act = plan.elements[agent.elem]::Activity
    emit!(sim.bus, PersonArrival(t, p, act.link, leg.mode))
    emit!(sim.bus, ActivityStart(t, p, act.link, act.type))
    if agent.elem == length(plan.elements)
        agent.state = DONE
    else
        agent.state = AT_ACTIVITY
        _schedule_activity_end!(sim, p, act, t)
    end
    return nothing
end

function _move_node!(sim::QSim, n::Int32, t::Float64)
    ins, ws = sim.in_buf, sim.w_buf
    empty!(ins)
    empty!(ws)
    total = 0.0
    for l in sim.network.in_links[n]
        sim.is_active[l] || continue
        w = 1 / sim.queues[l].headway
        push!(ins, l)
        push!(ws, w)
        total += w
    end
    k = length(ins)
    while k > 1
        u = rand(sim.rng) * total
        i = 1
        while i < k && u >= ws[i]
            u -= ws[i]
            i += 1
        end
        l = ins[i]
        total -= ws[i]
        ins[i], ws[i] = ins[k], ws[k]
        k -= 1
        _move_link!(sim, l, t)
    end
    k == 1 && _move_link!(sim, ins[1], t)
    return nothing
end

function _move_link!(sim::QSim, l::Int32, t::Float64)
    q = sim.queues[l]
    cfg = sim.config
    tick = cfg.tick
    isempty(q.fast) || _move_fast!(sim, l, q, t)
    while true
        if !isempty(q.lane) && sim.vehicles[first(q.lane)].exit_time <= t + 1e-9
            v = first(q.lane)
            veh = sim.vehicles[v]
            if veh.pos == length(veh.route)
                popfirst!(q.lane)
                q.used -= veh.pce
                _end_drive!(sim, v, veh, l, t)
                continue
            end
            from_lane = true
        elseif !isempty(q.waiting)
            v = first(q.waiting)
            veh = sim.vehicles[v]
            if veh.pos == length(veh.route)
                popfirst!(q.waiting)
                _end_drive!(sim, v, veh, l, t)
                continue
            end
            from_lane = false
        else
            break
        end
        q.next_slot < t + tick - 1e-9 && isfinite(q.headway) || break
        nl = veh.route[veh.pos+1]
        nq = sim.queues[nl]
        if nq.used >= nq.storage - 1e-9
            isnan(q.blocked_since) && (q.blocked_since = t)
            t - q.blocked_since >= cfg.stuck_time || break
            if cfg.remove_stuck && veh.dyn == 0
                from_lane ? (popfirst!(q.lane); q.used -= veh.pce) : popfirst!(q.waiting)
                q.blocked_since = NaN
                p = veh.driver
                emit!(sim.bus, PersonStuck(t, p, l, veh.mode))
                veh.driver = 0
                sim.agents[p].state = ABORTED
                sim.n_on_network -= 1
                continue
            end
        end
        from_lane ? (popfirst!(q.lane); q.used -= veh.pce) : popfirst!(q.waiting)
        q.next_slot = max(q.next_slot, t) + veh.pce * q.headway
        q.blocked_since = NaN
        emit!(sim.bus, LinkLeave(t, v, l))
        veh.pos += 1
        emit!(sim.bus, LinkEnter(t, v, nl))
        push!(nq.lane, v)
        nq.used += veh.pce
        veh.exit_time = _link_exit_time(nq, veh, t, tick)
        _activate!(sim, nl)
    end
    return nothing
end

_link_exit_time(nq::LinkQueue, veh::SimVehicle, t::Float64, tick::Float64) =
    t + max(tick, nq.length_m / min(nq.freespeed, veh.max_speed))

function _move_fast!(sim::QSim, l::Int32, q::LinkQueue, t::Float64)
    tick = sim.config.tick
    i = 1
    while i <= length(q.fast)
        v = q.fast[i]
        veh = sim.vehicles[v]
        if veh.exit_time > t + 1e-9
            i += 1
            continue
        end
        deleteat!(q.fast, i)
        if veh.pos == length(veh.route)
            _end_drive!(sim, v, veh, l, t)
            continue
        end
        emit!(sim.bus, LinkLeave(t, v, l))
        veh.pos += 1
        nl = veh.route[veh.pos]
        emit!(sim.bus, LinkEnter(t, v, nl))
        nq = sim.queues[nl]
        push!(nq.fast, v)
        veh.exit_time = _link_exit_time(nq, veh, t, tick)
        _activate!(sim, nl)
    end
    return nothing
end
