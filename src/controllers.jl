export VehicleController, VehicleTask, DriveTo, Stop, Wait, Park, Retire
export on_idle, on_arrival, on_stop_end, tick!, wants_tick, tick_interval, tick_phase, every
export add_dynamic_vehicle!, add_controller!, poke!, reroute!
export time_left_on_link
export vehicle_link, vehicle_state, vehicle_route, vehicle_controller, dynamic_vehicles, router, travel_times

# --- tasks ------------------------------------------------------------------

"Supertype of the instructions a [`VehicleController`](@ref) returns from [`on_idle`](@ref)."
abstract type VehicleTask end

"""
    DriveTo(link; route = nothing)

Drive from the vehicle's current link to the end of `link` (id or name).
Without `route`, the simulation's [`router`](@ref) finds the fastest path
under its [`travel_times`](@ref) at departure. A given `route` must start at
the current link and end at `link`. When the vehicle already is on `link`
it arrives at once ([`on_arrival`](@ref) runs, no time passes).
"""
struct DriveTo <: VehicleTask
    link::Union{Int32,String}
    route::Union{Nothing,Vector{Int32}}
end
DriveTo(link::Integer; route = nothing) =
    DriveTo(Int32(link), route === nothing ? nothing : Vector{Int32}(route))
DriveTo(link::AbstractString; route = nothing) =
    DriveTo(String(link), route === nothing ? nothing : Vector{Int32}(route))

"""
    Stop(duration; tag = :dwell)

Stand at the end of the current link for `duration` seconds, off the lane:
the vehicle uses no storage and does not block the vehicles behind it.
Emits [`VehicleArrivesStop`](@ref) now and [`VehicleDepartsStop`](@ref) at
the end, then calls [`on_stop_end`](@ref) with `tag`.
"""
struct Stop <: VehicleTask
    duration::Float64
    tag::Symbol
    function Stop(duration::Real, tag::Symbol)
        (isfinite(duration) && duration >= 0) ||
            throw(ArgumentError("stop duration must be finite and >= 0, got $duration; use Wait() or Park()"))
        return new(Float64(duration), tag)
    end
end
Stop(duration::Real; tag::Symbol = :dwell) = Stop(duration, tag)

"Stay idle (state `:idle`) until [`poke!`](@ref)ed. Returning `nothing` from `on_idle` means the same."
struct Wait <: VehicleTask end
"Go out of service (state `:parked`) until [`poke!`](@ref)ed."
struct Park <: VehicleTask end
"Leave the simulation for good (state `:retired`); callbacks stop and `poke!` is ignored."
struct Retire <: VehicleTask end

# --- callbacks --------------------------------------------------------------

"""
    on_idle(ctrl, sim, veh, t) -> VehicleTask or nothing

Called whenever vehicle `veh` has nothing to do: at its start time, after
an arrival or stop, and when [`poke!`](@ref)ed. Return the next
[`VehicleTask`](@ref); `nothing` means [`Wait`](@ref). Default: `nothing`.
"""
on_idle(::VehicleController, sim, veh, t) = nothing

"""
    on_arrival(ctrl, sim, veh, link, t)

Called when `veh` reaches the end of the destination `link` of a
[`DriveTo`](@ref), before [`on_idle`](@ref). Default: nothing.
"""
on_arrival(::VehicleController, sim, veh, link, t) = nothing

"""
    on_stop_end(ctrl, sim, veh, tag, t)

Called when a [`Stop`](@ref) with `tag` ends, before [`on_idle`](@ref).
Default: nothing.
"""
on_stop_end(::VehicleController, sim, veh, tag, t) = nothing

"""
    tick!(ctrl, sim, t)

Periodic callback for controllers with [`wants_tick`](@ref)` = true`, run
every [`tick_interval`](@ref) seconds from registration, before any vehicle
moves in the step: at its start or after its wake-ups, as
[`tick_phase`](@ref) says. Default: nothing.
"""
tick!(::VehicleController, sim, t) = nothing

"Whether the simulation calls [`tick!`](@ref) on `ctrl`. Default `false`."
wants_tick(::VehicleController) = false

"Seconds between [`tick!`](@ref) calls; `0` (the default) means every simulation step."
tick_interval(::VehicleController) = 0.0

"""
    tick_phase(ctrl) -> Symbol

When in a step [`tick!`](@ref) runs. `:start` (the default): before the
step's wake-ups, so a vehicle whose stop ends at `t` is still `:stopped`.
`:after_wakeups`: after them, so vehicles freed at `t` are idle and can be
dispatched at once; pokes made then are handled before vehicles move.
"""
tick_phase(::VehicleController) = :start

"""
    every(ctrl, Δt) -> VehicleController

Wrap `ctrl` so that its [`tick!`](@ref) runs every `Δt` seconds; every other
callback is forwarded unchanged. Register vehicles with the wrapper.
"""
every(ctrl::VehicleController, Δt::Real) =
    Δt > 0 ? Every(ctrl, Float64(Δt)) : throw(ArgumentError("Δt must be > 0"))

struct Every{C<:VehicleController} <: VehicleController
    inner::C
    interval::Float64
end
on_idle(c::Every, sim, veh, t) = on_idle(c.inner, sim, veh, t)
on_arrival(c::Every, sim, veh, link, t) = on_arrival(c.inner, sim, veh, link, t)
on_stop_end(c::Every, sim, veh, tag, t) = on_stop_end(c.inner, sim, veh, tag, t)
tick!(c::Every, sim, t) = tick!(c.inner, sim, t)
wants_tick(::Every) = true
tick_interval(c::Every) = c.interval
tick_phase(c::Every) = tick_phase(c.inner)

# --- registration -----------------------------------------------------------

"""
    add_dynamic_vehicle!(sim, ctrl, vehicle_type; start_link, start_time = sim_time(sim),
                         mode = :car) -> Int32

Add a vehicle driven by controller `ctrl`, standing idle at the end of
`start_link` (id or name), and return its vehicle id (the id used in
events). `vehicle_type` is a [`VehicleType`](@ref) or a key of
`population.vehicle_types`; its PCE, speed cap and `priority` apply.
[`on_idle`](@ref) is first called at `start_time`. Routes use `mode`.
"""
function add_dynamic_vehicle!(sim::QSim, ctrl::VehicleController, vt::VehicleType;
                              start_link, start_time::Real = sim_time(sim), mode::Symbol = :car)
    l = link_id(sim.network, start_link)
    1 <= l <= num_links(sim.network) || throw(ArgumentError("no link $start_link"))
    start_time >= sim_time(sim) - 1e-9 ||
        throw(ArgumentError("start_time $start_time is before the simulation time $(sim_time(sim))"))
    k = Int32(length(sim.dyn) + 1)
    push!(sim.vehicles, SimVehicle(0, Int32[l], 1, 0.0, vt.pce, vt.max_speed_mps, mode, k, vt.priority))
    v = Int32(length(sim.vehicles))
    d = DynVehicle(v, ctrl, mode, l, :idle, :none, true, 0, false)
    push!(sim.dyn, d)
    add_controller!(sim, ctrl)
    _schedule_dyn!(sim, d, Float64(start_time))
    return v
end
add_dynamic_vehicle!(sim::QSim, ctrl::VehicleController, type::Symbol; kw...) =
    add_dynamic_vehicle!(sim, ctrl, get(() -> throw(ArgumentError("unknown vehicle type $(repr(type))")),
                                        sim.population.vehicle_types, type); kw...)

"""
    add_controller!(sim, ctrl) -> ctrl

Register `ctrl` for [`tick!`](@ref) calls if it [`wants_tick`](@ref).
[`add_dynamic_vehicle!`](@ref) does this; call it directly for a controller
without vehicles (e.g. a demand generator). Registering twice is a no-op.
"""
function add_controller!(sim::QSim, ctrl::VehicleController)
    wants_tick(ctrl) || return ctrl
    any(tk -> tk.controller === ctrl, sim.tickers) && return ctrl
    Δt = Float64(tick_interval(ctrl))
    Δt >= 0 || throw(ArgumentError("tick_interval must be >= 0"))
    phase = tick_phase(ctrl)
    phase in (:start, :after_wakeups) ||
        throw(ArgumentError("tick_phase must be :start or :after_wakeups, got $(repr(phase))"))
    push!(sim.tickers, Ticker(ctrl, Δt, sim_time(sim), phase === :after_wakeups))
    return ctrl
end

# --- queries ----------------------------------------------------------------

_dyn(sim::QSim, veh::Integer) = (k = sim.vehicles[veh].dyn; k == 0 ?
    throw(ArgumentError("vehicle $veh is not a dynamic vehicle")) : sim.dyn[k])

"Ids of all dynamic vehicles, in the order they were added."
dynamic_vehicles(sim::QSim) = Int32[d.vehicle for d in sim.dyn]

"The controller of dynamic vehicle `veh`."
vehicle_controller(sim::QSim, veh::Integer) = _dyn(sim, veh).controller

"State of dynamic vehicle `veh`: `:idle`, `:driving`, `:stopped`, `:parked` or `:retired`."
vehicle_state(sim::QSim, veh::Integer) = _dyn(sim, veh).state

"""
    vehicle_link(sim, veh) -> Int32

The link dynamic vehicle `veh` is on: the link it is crossing or waiting to
leave while driving, otherwise the link it stands at the end of.
"""
function vehicle_link(sim::QSim, veh::Integer)
    d = _dyn(sim, veh)
    d.state === :driving || return d.link
    sv = sim.vehicles[veh]
    return sv.route[sv.pos]
end

"""
    time_left_on_link(sim, veh) -> Float64

Seconds until driving dynamic vehicle `veh` reaches the end of its
[`vehicle_link`](@ref) at free flow: the rest of its free-flow crossing
time, `0` once that has passed (queued, or waiting to depart) and for a
vehicle that is not driving. Queueing delay ahead is not included.
"""
function time_left_on_link(sim::QSim, veh::Integer)
    d = _dyn(sim, veh)
    d.state === :driving || return 0.0
    return max(0.0, sim.vehicles[veh].exit_time - sim_time(sim))
end

"""
    eta(tree, sim, veh) -> Float64

After [`eta_to!`](@ref): time for dynamic vehicle `veh` to reach the end of
the target, from where it is now: [`time_left_on_link`](@ref) plus
[`eta`](@ref)`(tree, vehicle_link(sim, veh))`.
"""
eta(e::ETATree, sim::QSim, veh::Integer) = time_left_on_link(sim, veh) + eta(e, vehicle_link(sim, veh))

"Remaining route of a driving dynamic vehicle, from its current link (empty when not driving)."
function vehicle_route(sim::QSim, veh::Integer)
    d = _dyn(sim, veh)
    d.state === :driving || return Int32[]
    sv = sim.vehicles[veh]
    return sv.route[sv.pos:end]
end

"The simulation's [`Router`](@ref), built on first use."
router(sim::QSim) = sim.router === nothing ? (sim.router = Router(sim.network)) : sim.router

"The [`TravelTimes`](@ref) dynamic vehicles are routed with, or `nothing` for free flow."
travel_times(sim::QSim) = sim.travel_times

"Report `event` on the simulation's bus."
emit!(sim::QSim, e::Event) = emit!(sim.bus, e)

# --- control ----------------------------------------------------------------

"""
    poke!(sim, veh)

Wake an `:idle` or `:parked` dynamic vehicle: [`on_idle`](@ref) runs in the
current step if the step's wake-ups are still being processed (from
[`tick!`](@ref), or between [`step!`](@ref) calls), otherwise in the next.
No-op for vehicles that are driving, stopped, retired or already woken, and
for a vehicle poked from its own [`on_idle`](@ref): the task that `on_idle`
returns is what happens next.
"""
function poke!(sim::QSim, veh::Integer)
    d = _dyn(sim, veh)
    (d.state === :idle || d.state === :parked) && !d.wake_pending && !d.in_idle || return nothing
    d.wake_pending = true
    _schedule_dyn!(sim, d, sim_time(sim))
    return nothing
end

# A dynamic vehicle has at most one live agenda entry (start, poke or stop
# end), named by `wake_seq`; entries with another sequence number are stale.
function _schedule_dyn!(sim::QSim, d::DynVehicle, t::Float64)
    _schedule!(sim, t, -sim.vehicles[d.vehicle].dyn)
    d.wake_seq = sim.seq
    return nothing
end

"""
    reroute!(sim, veh, link; route = nothing)

Send driving vehicle `veh` to `link` instead. The vehicle finishes its
current link and continues on the new route from the next link boundary.
Without `route`, routes from the current link at the current time.
"""
function reroute!(sim::QSim, veh::Integer, link; route = nothing)
    d = _dyn(sim, veh)
    d.state === :driving || throw(ArgumentError("vehicle $veh is $(d.state), not driving"))
    sv = sim.vehicles[veh]
    cur = sv.route[sv.pos]
    newroute = _plan_route(sim, d, cur, link, route, sim_time(sim))
    sv.route = vcat(sv.route[1:sv.pos-1], newroute)
    return nothing
end

function _plan_route(sim::QSim, d::DynVehicle, cur::Int32, link, route, t::Float64)
    dest = link_id(sim.network, link)
    if route === nothing
        r = shortest_path(router(sim), cur, dest, t; travel_times = sim.travel_times, mode = d.mode)
        isempty(r) && throw(ArgumentError("vehicle $(d.vehicle): link $(sim.network.links[dest].name) " *
                                          "unreachable from $(sim.network.links[cur].name)"))
        return r
    end
    r = Vector{Int32}(route)
    links = sim.network.links
    (!isempty(r) && r[1] == cur && r[end] == dest &&
     all(i -> links[r[i]].to == links[r[i+1]].from, 1:length(r)-1)) ||
        throw(ArgumentError("vehicle $(d.vehicle): route must be connected, start at link $cur and end at link $dest"))
    return r
end

# --- simulation hooks (called from qsim.jl) -----------------------------------

const _MAX_INSTANT_TASKS = 10_000

function _dyn_wake!(sim::QSim, k::Integer, t::Float64, seq::Integer)
    d = sim.dyn[k]
    seq == d.wake_seq || return nothing
    d.wake_seq = 0
    if d.state === :stopped
        d.state = :idle
        emit!(sim.bus, VehicleDepartsStop(t, d.vehicle, d.link, d.tag))
        on_stop_end(d.controller, sim, d.vehicle, d.tag, t)
    elseif d.state === :idle || d.state === :parked
        d.state = :idle
        d.wake_pending = false
    else
        return nothing
    end
    _dyn_next_task!(sim, d, t)
    return nothing
end

function _dyn_arrive!(sim::QSim, k::Integer, l::Int32, t::Float64)
    d = sim.dyn[k]
    emit!(sim.bus, VehicleLeavesTraffic(t, 0, d.vehicle, l, d.mode))
    sim.n_on_network -= 1
    d.link = l
    d.state = :idle
    on_arrival(d.controller, sim, d.vehicle, l, t)
    _dyn_next_task!(sim, d, t)
    return nothing
end

function _dyn_next_task!(sim::QSim, d::DynVehicle, t::Float64)
    v = d.vehicle
    for _ in 1:_MAX_INSTANT_TASKS
        d.state === :idle || return nothing
        d.in_idle = true
        task = try
            on_idle(d.controller, sim, v, t)
        finally
            d.in_idle = false
        end
        task === nothing || task isa Wait || (d.wake_pending = false; d.wake_seq = 0)
        if task === nothing || task isa Wait
            return nothing
        elseif task isa Park
            d.state = :parked
            return nothing
        elseif task isa Retire
            d.state = :retired
            return nothing
        elseif task isa Stop
            d.state = :stopped
            d.tag = task.tag
            emit!(sim.bus, VehicleArrivesStop(t, v, d.link, task.tag))
            _schedule_dyn!(sim, d, t + task.duration)
            return nothing
        elseif task isa DriveTo
            route = _plan_route(sim, d, d.link, task.link, task.route, t)
            if length(route) == 1
                on_arrival(d.controller, sim, v, d.link, t)
                continue
            end
            sv = sim.vehicles[v]
            sv.route = route
            sv.pos = 1
            sv.exit_time = t
            d.state = :driving
            sim.n_on_network += 1
            emit!(sim.bus, VehicleEntersTraffic(t, 0, v, route[1], d.mode))
            _enter_traffic!(sim, v, sv, route[1])
            return nothing
        else
            throw(ArgumentError("on_idle of $(typeof(d.controller)) returned $(repr(task)), not a VehicleTask"))
        end
    end
    error("vehicle $v: $(_MAX_INSTANT_TASKS) tasks without time passing at t = $t")
end

function _next_tick_due(sim::QSim)
    t = Inf
    for tk in sim.tickers
        t = min(t, tk.next_due)
    end
    return t
end

# Runs the due tickers of one phase; `true` if any ran.
function _run_tickers!(sim::QSim, t::Float64, after_wakeups::Bool)
    step = sim.config.tick
    ran = false
    for tk in sim.tickers
        (tk.after_wakeups == after_wakeups && tk.next_due <= t + 1e-9) || continue
        tick!(tk.controller, sim, t)
        tk.next_due = tk.interval == 0 ? t + step : max(tk.next_due + tk.interval, t + step)
        ran = true
    end
    return ran
end
