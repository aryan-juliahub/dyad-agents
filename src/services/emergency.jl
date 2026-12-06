# Emergency services: stations with ambulances and fire engines, Poisson
# incidents, nearest-unit dispatch, transport to an emergency department.

"""
    EmergencyStation(name, link; ambulances = 1, engines = 0)

A station at the end of `link` housing `ambulances` and fire `engines`.
"""
struct EmergencyStation
    name::String
    link::Int32
    ambulances::Int
    engines::Int
end
EmergencyStation(name::AbstractString, link::Integer; ambulances::Integer = 1, engines::Integer = 0) =
    EmergencyStation(String(name), Int32(link), Int(ambulances), Int(engines))

"""
    Incident(id, time, link, kind; on_scene_s = 1200, transport = false)

An emergency reported at `time` at the end of `link`. `kind` is
`:medical` (served by an ambulance) or `:fire` (a fire engine). The unit
stays `on_scene_s`; with `transport = true` an ambulance then takes the
patient to the nearest emergency department.
"""
struct Incident
    id::Int32
    time::Float64
    link::Int32
    kind::Symbol
    on_scene_s::Float64
    transport::Bool
end
Incident(id::Integer, time::Real, link::Integer, kind::Symbol; on_scene_s::Real = 1200.0, transport::Bool = false) =
    Incident(Int32(id), Float64(time), Int32(link), kind, Float64(on_scene_s), transport)

"""
    ambulance_type(; priority = true, pce = 1.0) -> VehicleType
    fire_engine_type(; priority = true, pce = 2.5) -> VehicleType

Vehicle types of emergency units. With `priority = true` they pass link
queues (see `docs/controllers.md`). Scale `pce` by the population sample
when a unit stands for one real vehicle in a sampled simulation.
"""
ambulance_type(; priority::Bool = true, pce::Real = 1.0) =
    VehicleType(:ambulance; capacity = 3, pce, max_speed_mps = 33.3, length_m = 8.0, priority)
fire_engine_type(; priority::Bool = true, pce::Real = 2.5) =
    VehicleType(:fire_engine; capacity = 6, pce, max_speed_mps = 25.0, length_m = 12.0, priority)

"""
    IncidentConfig(; kwargs...)

Rates for [`poisson_incidents`](@ref): `medical_per_1000_day = 0.35` and
`fire_per_1000_day = 0.08` incidents per 1000 residents per day, `sample = 1`
(scales the rates), `profile = nothing` (uniform in time) or 24 hourly
weights, `medical_on_scene_s = 1200`, `fire_on_scene_s = 2400`,
`transport_prob = 0.7` (share of medical incidents taken to hospital).
"""
Base.@kwdef struct IncidentConfig
    medical_per_1000_day::Float64 = 0.35
    fire_per_1000_day::Float64 = 0.08
    sample::Float64 = 1.0
    profile::Union{Nothing,Vector{Float64}} = nothing
    medical_on_scene_s::Float64 = 1200.0
    fire_on_scene_s::Float64 = 2400.0
    transport_prob::Float64 = 0.7
end

# Share of a day's profile mass falling in [t0, t1).
function _profile_fraction(profile, t0::Float64, t1::Float64)
    profile === nothing && return (t1 - t0) / 86400
    total = sum(profile)
    acc = 0.0
    h = floor(Int, t0 / 3600)
    while h * 3600.0 < t1
        a, b = max(t0, h * 3600.0), min(t1, (h + 1) * 3600.0)
        b > a && (acc += profile[mod(h, length(profile))+1] * (b - a) / 3600)
        h += 1
    end
    return acc / total
end

"""
    poisson_incidents(zones; config = IncidentConfig(), t0 = 0, t1 = 86400, rng) -> Vector{Incident}

Incidents in `[t0, t1)`, sorted by time. Per [`Zone`](@ref) and kind the
count is Poisson with mean `rate / 1000 × population × sample` times the
share of the day's profile in the window; times follow the profile, places
the zone's `home_links` by weight.
"""
function poisson_incidents(zones::AbstractVector; config::IncidentConfig = IncidentConfig(), t0::Real = 0.0,
                           t1::Real = 86400.0, rng::AbstractRNG)
    c = config
    a, b = Float64(t0), Float64(t1)
    frac = _profile_fraction(c.profile, a, b)
    raw = Tuple{Float64,Int32,Symbol,Float64,Bool}[]
    for z in zones
        cum = cumsum(z.home_weights)
        for (kind, rate) in ((:medical, c.medical_per_1000_day), (:fire, c.fire_per_1000_day))
            for _ in 1:poisson_count(rng, rate / 1000 * z.population * c.sample * frac)
                t = _draw_profile_time(rng, c.profile, a, b)
                l = z.home_links[_draw_weighted(rng, cum)]
                if kind === :medical
                    push!(raw, (t, l, kind, c.medical_on_scene_s, rand(rng) < c.transport_prob))
                else
                    push!(raw, (t, l, kind, c.fire_on_scene_s, false))
                end
            end
        end
    end
    sort!(raw; by = first)
    return [Incident(k, r[1], r[2], r[3]; on_scene_s = r[4], transport = r[5]) for (k, r) in enumerate(raw)]
end

mutable struct _IncidentState
    status::Symbol
    unit::Int32
    dispatched::Float64
    on_scene::Float64
    cleared::Float64
end

"""
    EmergencyService(network, stations, incidents; eds = Int32[], interval = 10,
                     handover_s = 900, travel_times = nothing, mode = :car)

Controller of the emergency units of `stations`, serving `incidents`.
Add the units with [`add_emergency_units!`](@ref). `eds` are the links of
hospitals with an emergency department.

Every `interval` seconds new incidents join a FIFO queue, and each queued
incident (oldest first) gets the available unit of its kind (`:medical` →
ambulance, `:fire` → engine) with the smallest network ETA. Available
units stand at their station or are driving back to it (they are
redirected). A unit drives to the scene, stays `on_scene_s`, takes a
patient (`transport = true`, ambulances) to the ED with the smallest ETA
from the scene and stays `handover_s` there, then returns to its station.

Events (`ControllerEvent`): `:dispatch` `(incident, eta)`, `:on_scene`
`(incident, response)`, `:at_ed` `(incident,)`, `:cleared` `(incident,)`,
`:at_station` `(;)`.
"""
mutable struct EmergencyService <: VehicleController
    net::Network
    stations::Vector{EmergencyStation}
    eds::Vector{Int32}
    incidents::Vector{Incident}
    istate::Vector{_IncidentState}
    next::Int
    open::Vector{Int}
    interval::Float64
    handover_s::Float64
    travel_times::Union{Nothing,TravelTimes}
    mode::Symbol
    tree::ETATree
    units::Vector{Int32}
    uindex::Dict{Int32,Int}
    ukind::Vector{Symbol}
    ustation::Vector{Int}
    ustatus::Vector{Symbol}
    ujob::Vector{Int}
    uted::Vector{Int32}
    busy_since::Vector{Float64}
    busy_s::Vector{Float64}
    t_start::Float64
end

function EmergencyService(net::Network, stations::AbstractVector{EmergencyStation},
                          incidents::AbstractVector{Incident}; eds::AbstractVector{<:Integer} = Int32[],
                          interval::Real = 10.0, handover_s::Real = 900.0, travel_times = nothing,
                          mode::Symbol = :car)
    inc = sort(collect(incidents); by = i -> (i.time, i.id))
    all(i -> i.kind in (:medical, :fire), inc) || throw(ArgumentError("incident kind must be :medical or :fire"))
    any(i -> i.transport, inc) && isempty(eds) && throw(ArgumentError("incidents need transport but no eds given"))
    return EmergencyService(net, collect(stations), Vector{Int32}(eds), inc,
                            [_IncidentState(:future, 0, NaN, NaN, NaN) for _ in inc], 1, Int[], Float64(interval),
                            Float64(handover_s), travel_times, mode, ETATree(net; mode), Int32[], Dict{Int32,Int}(),
                            Symbol[], Int[], Symbol[], Int[], Int32[], Float64[], Float64[], NaN)
end

wants_tick(::EmergencyService) = true
tick_interval(s::EmergencyService) = s.interval

"""
    add_emergency_units!(sim, service; priority = true, ambulance = ambulance_type(; priority),
                         engine = fire_engine_type(; priority)) -> Vector{Int32}

Add every station's ambulances and engines, idle at the station.
"""
function add_emergency_units!(sim::QSim, s::EmergencyService; priority::Bool = true,
                              ambulance::VehicleType = ambulance_type(; priority),
                              engine::VehicleType = fire_engine_type(; priority))
    isempty(s.units) || throw(ArgumentError("service already has units"))
    s.t_start = sim_time(sim)
    for (j, st) in enumerate(s.stations), (kind, n, vt) in ((:ambulance, st.ambulances, ambulance),
                                                             (:engine, st.engines, engine))
        for _ in 1:n
            v = add_dynamic_vehicle!(sim, s, vt; start_link = st.link, mode = s.mode)
            push!(s.units, v)
            s.uindex[v] = length(s.units)
            push!(s.ukind, kind)
            push!(s.ustation, j)
            push!(s.ustatus, :at_station)
            push!(s.ujob, 0)
            push!(s.uted, 0)
            push!(s.busy_since, NaN)
            push!(s.busy_s, 0.0)
        end
    end
    return copy(s.units)
end

_unit_kind(i::Incident) = i.kind === :medical ? :ambulance : :engine
_available(s::EmergencyService, k) = s.ustatus[k] === :at_station || s.ustatus[k] === :returning

function tick!(s::EmergencyService, sim, t)
    while s.next <= length(s.incidents) && s.incidents[s.next].time <= t + 1e-9
        s.istate[s.next].status = :open
        push!(s.open, s.next)
        s.next += 1
    end
    i = 1
    while i <= length(s.open)
        r = s.open[i]
        inc = s.incidents[r]
        kind = _unit_kind(inc)
        if !any(k -> s.ukind[k] === kind && _available(s, k), eachindex(s.units))
            i += 1
            continue
        end
        eta_to!(s.tree, inc.link, t; travel_times = s.travel_times)
        best, bk = Inf, 0
        for k in eachindex(s.units)
            (s.ukind[k] === kind && _available(s, k)) || continue
            e = eta(s.tree, vehicle_link(sim, s.units[k]))
            e < best && ((best, bk) = (e, k))
        end
        if bk == 0
            i += 1
            continue
        end
        deleteat!(s.open, i)
        _dispatch!(s, sim, bk, r, best, t)
    end
    return nothing
end

function _dispatch!(s::EmergencyService, sim, k::Int, r::Int, e::Float64, t)
    v = s.units[k]
    st = s.istate[r]
    st.status, st.unit, st.dispatched = :dispatched, v, t
    was = s.ustatus[k]
    s.ustatus[k] = :to_scene
    s.ujob[k] = r
    isnan(s.busy_since[k]) && (s.busy_since[k] = t)
    emit!(sim, ControllerEvent(t, v, :dispatch, (incident = Int(s.incidents[r].id), eta = e)))
    if was === :returning && vehicle_state(sim, v) === :driving
        reroute!(sim, v, s.incidents[r].link)
    else
        poke!(sim, v)
    end
    return nothing
end

function on_idle(s::EmergencyService, sim, v, t)
    k = s.uindex[v]
    u = s.ustatus[k]
    u === :to_scene && return DriveTo(s.incidents[s.ujob[k]].link)
    if u === :at_scene
        s.ustatus[k] = :on_scene
        return Stop(s.incidents[s.ujob[k]].on_scene_s; tag = :on_scene)
    end
    u === :to_ed && return DriveTo(s.uted[k])
    if u === :at_ed
        s.ustatus[k] = :handover
        return Stop(s.handover_s; tag = :handover)
    end
    u === :returning && return DriveTo(s.stations[s.ustation[k]].link)
    return nothing
end

function on_arrival(s::EmergencyService, sim, v, link, t)
    k = s.uindex[v]
    u = s.ustatus[k]
    if u === :to_scene && link == s.incidents[s.ujob[k]].link
        r = s.ujob[k]
        s.ustatus[k] = :at_scene
        s.istate[r].on_scene = t
        s.istate[r].status = :on_scene
        emit!(sim, ControllerEvent(t, v, :on_scene, (incident = Int(s.incidents[r].id),
                                                     response = t - s.istate[r].dispatched)))
    elseif u === :to_ed && link == s.uted[k]
        s.ustatus[k] = :at_ed
        emit!(sim, ControllerEvent(t, v, :at_ed, (incident = Int(s.incidents[s.ujob[k]].id),)))
    elseif u === :returning && link == s.stations[s.ustation[k]].link
        s.ustatus[k] = :at_station
        s.busy_s[k] += t - s.busy_since[k]
        s.busy_since[k] = NaN
        emit!(sim, ControllerEvent(t, v, :at_station, NamedTuple()))
    end
    return nothing
end

function on_stop_end(s::EmergencyService, sim, v, tag, t)
    k = s.uindex[v]
    r = s.ujob[k]
    inc = s.incidents[r]
    if tag === :on_scene && inc.transport && s.ukind[k] === :ambulance
        eta_from!(s.tree, inc.link, t; travel_times = s.travel_times)
        s.uted[k] = s.eds[argmin([eta(s.tree, l) for l in s.eds])]
        s.ustatus[k] = :to_ed
        return nothing
    end
    s.istate[r].status = :cleared
    s.istate[r].cleared = t
    emit!(sim, ControllerEvent(t, v, :cleared, (incident = Int(inc.id),)))
    s.ustatus[k] = :returning
    s.ujob[k] = 0
    return nothing
end

"""
    emergency_kpis(service; until, targets = (480, 900)) -> NamedTuple

`generated` (incidents by `until`), `reached` (a unit got to the scene),
`cleared`, `pending` (generated − reached); per incident `response` =
dispatch → on scene and `call_to_scene` = report → on scene, as
`response_mean_min`, `response_p50_min`, `response_p90_min`,
`call_to_scene_mean_min`, `call_to_scene_p90_min`, `within_8min` and
`within_15min` (shares of reached incidents whose response is within
`targets`); `utilisation_ambulance`, `utilisation_engine` (share of unit
time away from the station on a call); `transports`.
"""
function emergency_kpis(s::EmergencyService; until::Real, targets = (480.0, 900.0))
    gen = count(i -> i.time <= until, s.incidents)
    reached = [r for r in eachindex(s.incidents) if !isnan(s.istate[r].on_scene)]
    resp = [s.istate[r].on_scene - s.istate[r].dispatched for r in reached]
    c2s = [s.istate[r].on_scene - s.incidents[r].time for r in reached]
    horizon = until - s.t_start
    util(kind) = begin
        ks = [k for k in eachindex(s.units) if s.ukind[k] === kind]
        isempty(ks) ? NaN : sum(s.busy_s[k] + (isnan(s.busy_since[k]) ? 0.0 : until - s.busy_since[k]) for k in ks) /
                            (length(ks) * horizon)
    end
    return (units = length(s.units), generated = gen, reached = length(reached),
            cleared = count(st -> st.status === :cleared, s.istate), pending = gen - length(reached),
            response_mean_min = _mean(resp) / 60, response_p50_min = _quantile(resp, 0.5) / 60,
            response_p90_min = _quantile(resp, 0.9) / 60, call_to_scene_mean_min = _mean(c2s) / 60,
            call_to_scene_p90_min = _quantile(c2s, 0.9) / 60,
            within_8min = isempty(resp) ? NaN : count(<=(targets[1] + 1e-9), resp) / length(resp),
            within_15min = isempty(resp) ? NaN : count(<=(targets[2] + 1e-9), resp) / length(resp),
            utilisation_ambulance = util(:ambulance), utilisation_engine = util(:engine),
            transports = count(r -> s.incidents[r].transport && !isnan(s.istate[r].cleared), eachindex(s.incidents)))
end

"Response times (dispatch → on scene, s) of the incidents a unit reached, in incident order."
response_times(s::EmergencyService) = [st.on_scene - st.dispatched for st in s.istate if !isnan(st.on_scene)]
