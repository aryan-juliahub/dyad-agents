export ActivityParams, ModeParams, ScoringParams, ScoringFunction
export zero_utility_duration, activity_utility, leg_utility, stuck_utility
export score!, finish!, person_score, mode_counts

"""
    ActivityParams(; typical_duration, opening_time = NaN, closing_time = NaN,
                     latest_start_time = NaN, earliest_end_time = NaN,
                     minimal_duration = NaN, priority = 1.0)

Scoring parameters of one activity type, in seconds (times of day since
midnight). `NaN` means "not set". As in MATSim, time outside the opening
hours is not performed, an activity starting after `latest_start_time`
costs `beta_late` per hour, and one ending before `earliest_end_time` (or
lasting less than `minimal_duration`) costs `beta_early` per hour.
"""
Base.@kwdef struct ActivityParams
    typical_duration::Float64
    opening_time::Float64 = NaN
    closing_time::Float64 = NaN
    latest_start_time::Float64 = NaN
    earliest_end_time::Float64 = NaN
    minimal_duration::Float64 = NaN
    priority::Float64 = 1.0
end

"""
    ModeParams(; constant = 0.0, beta_trav = -6.0, beta_distance = 0.0,
                 monetary_distance_rate = 0.0)

Leg utility of one mode: `constant + beta_trav · hours + beta_distance ·
metres + utility_of_money · monetary_distance_rate · metres`. `beta_trav`
is in utils/h (MATSim's `marginalUtilityOfTraveling_util_hr`, default −6),
`beta_distance` in utils/m and `monetary_distance_rate` in money/m
(negative for a cost).
"""
Base.@kwdef struct ModeParams
    constant::Float64 = 0.0
    beta_trav::Float64 = -6.0
    beta_distance::Float64 = 0.0
    monetary_distance_rate::Float64 = 0.0
end

const _H = 3600.0

default_activity_params() = Dict{Symbol,ActivityParams}(
    :home => ActivityParams(; typical_duration = 12 * _H),
    :work => ActivityParams(; typical_duration = 8 * _H, opening_time = 7 * _H, closing_time = 18 * _H,
                            latest_start_time = 9 * _H),
    :education => ActivityParams(; typical_duration = 6 * _H, opening_time = 8 * _H, closing_time = 18 * _H,
                                 latest_start_time = 9 * _H),
    :shop => ActivityParams(; typical_duration = 1 * _H, opening_time = 8 * _H, closing_time = 20 * _H),
    :leisure => ActivityParams(; typical_duration = 2 * _H),
    :other => ActivityParams(; typical_duration = 1 * _H),
)

default_mode_params() = Dict{Symbol,ModeParams}(m => ModeParams() for m in (:car, :pt, :walk, :bike, :ride, :taxi, :other))

"""
    ScoringParams(; kwargs...)

Charypar–Nagel scoring as in MATSim. Rates are in utils per hour, like
MATSim's config; defaults are MATSim's:

- `beta_perf = 6.0`: marginal utility of performing an activity
- `beta_late = -18.0`, `beta_early = 0.0`, `beta_waiting = 0.0`: late
  arrival, early departure (and too-short activity), waiting before opening
- `utility_of_money = 1.0`
- `activities`: type → [`ActivityParams`](@ref) (`home` 12 h; `work` 8 h,
  open 07–18, latest start 09:00; `education`, `shop`, `leisure`, `other`).
  Unknown types use `:other` if present, otherwise throw.
- `modes`: mode → [`ModeParams`](@ref) (every mode −6 utils/h, no
  constant); unknown modes use `:other` likewise.
- `typical_duration_score = :uniform`: zero-utility duration
  `t₀ = t_typ · exp(−10 h / (priority · t_typ))`; `:relative` uses
  `t₀ = t_typ · exp(−1 / priority)`. See [`zero_utility_duration`](@ref).
- `day_start = 0.0`, `day_end = 86400.0`: the scored day. When the first
  and last activity have the same type they are one overnight activity
  from the last arrival to `first end + day_end - day_start`, opening times
  ignored; otherwise the first runs from `day_start` and the last until
  `day_end`.
- `stuck_score = NaN`: added when a person gets stuck; `NaN` uses MATSim's
  `24 h × min(beta_late, beta_early, beta_waiting, all beta_trav)`
  (−432 with the defaults). See [`stuck_utility`](@ref).
- `beta_trav_modifier = nothing`: optional `(mode, t) -> Δβ` in utils/h
  added to `beta_trav` of a leg departing at `t`, e.g. to make walking and
  cycling costlier in heat.
"""
Base.@kwdef struct ScoringParams
    beta_perf::Float64 = 6.0
    beta_late::Float64 = -18.0
    beta_early::Float64 = 0.0
    beta_waiting::Float64 = 0.0
    utility_of_money::Float64 = 1.0
    activities::Dict{Symbol,ActivityParams} = default_activity_params()
    modes::Dict{Symbol,ModeParams} = default_mode_params()
    typical_duration_score::Symbol = :uniform
    day_start::Float64 = 0.0
    day_end::Float64 = 86400.0
    stuck_score::Float64 = NaN
    beta_trav_modifier::Any = nothing
end

function _activity_params(sp::ScoringParams, type::Symbol)
    ap = get(sp.activities, type, nothing)
    ap === nothing || return ap
    ap = get(sp.activities, :other, nothing)
    ap === nothing && throw(ArgumentError("no scoring parameters for activity type $(repr(type))"))
    return ap
end

function _mode_params(sp::ScoringParams, mode::Symbol)
    mp = get(sp.modes, mode, nothing)
    mp === nothing || return mp
    mp = get(sp.modes, :other, nothing)
    mp === nothing && throw(ArgumentError("no scoring parameters for mode $(repr(mode))"))
    return mp
end

"""
    zero_utility_duration(params, activity_params) -> seconds

Duration `t₀` at which performing the activity is worth zero. `:uniform`:
`t_typ · exp(−10 h / (priority · t_typ))`, so every activity type is worth
`beta_perf · 10 h / priority` at its typical duration; `:relative`:
`t_typ · exp(−1 / priority)`.
"""
function zero_utility_duration(sp::ScoringParams, ap::ActivityParams)
    t = ap.typical_duration
    sp.typical_duration_score === :uniform && return t * exp(-10 * _H / (ap.priority * t))
    sp.typical_duration_score === :relative && return t * exp(-1 / ap.priority)
    throw(ArgumentError("typical_duration_score must be :uniform or :relative"))
end

"""
    activity_utility(params, type, arrival, departure; opening_hours = true) -> utils

Utility of performing an activity of `type` from `arrival` to `departure`
(seconds): `beta_perf · t_typ · ln(dur / t₀)` for `dur ≥ t₀`, continued
linearly with the slope at `t₀` below it, plus waiting, late-arrival,
early-departure and minimal-duration terms. `dur` counts only time inside
the opening hours.
"""
function activity_utility(sp::ScoringParams, type::Symbol, arr::Real, dep::Real; opening_hours::Bool = true)
    ap = _activity_params(sp, type)
    open = opening_hours && isfinite(ap.opening_time) ? ap.opening_time : -Inf
    close = opening_hours && isfinite(ap.closing_time) ? ap.closing_time : Inf
    s = max(Float64(arr), open)
    e = min(Float64(dep), close)
    dur = max(e - s, 0.0)
    u = 0.0
    arr < open && (u += sp.beta_waiting * (min(open, dep) - arr) / _H)
    isfinite(ap.latest_start_time) && s > ap.latest_start_time &&
        (u += sp.beta_late * (s - ap.latest_start_time) / _H)
    isfinite(ap.earliest_end_time) && e < ap.earliest_end_time &&
        (u += sp.beta_early * (ap.earliest_end_time - e) / _H)
    isfinite(ap.minimal_duration) && dur < ap.minimal_duration &&
        (u += sp.beta_early * (ap.minimal_duration - dur) / _H)
    t0 = zero_utility_duration(sp, ap)
    ttyp = ap.typical_duration / _H
    u += dur >= t0 ? sp.beta_perf * ttyp * log(dur / t0) : -sp.beta_perf * ttyp * (t0 - dur) / t0
    return u
end

"""
    leg_utility(params, mode, departure, travel_time, distance) -> utils

`constant + (beta_trav + Δβ(mode, departure)) · hours + (beta_distance +
utility_of_money · monetary_distance_rate) · metres`, where `Δβ` comes from
`params.beta_trav_modifier` (zero when unset).
"""
function leg_utility(sp::ScoringParams, mode::Symbol, dep::Real, tt::Real, dist::Real)
    mp = _mode_params(sp, mode)
    b = mp.beta_trav
    sp.beta_trav_modifier === nothing || (b += sp.beta_trav_modifier(mode, dep))
    return mp.constant + b * tt / _H + (mp.beta_distance + sp.utility_of_money * mp.monetary_distance_rate) * dist
end

"Score added when a person gets stuck (see [`ScoringParams`](@ref))."
function stuck_utility(sp::ScoringParams)
    isnan(sp.stuck_score) || return sp.stuck_score
    m = min(sp.beta_late, sp.beta_early, sp.beta_waiting, minimum(mp.beta_trav for mp in values(sp.modes); init = 0.0))
    return 24 * m
end

"""
    ScoringFunction(network, population; params = ScoringParams(), sim_config = SimConfig())

Event handler that scores the selected plan of every person from the event
stream of one simulated day. Subscribe it to `sim.bus`, run the simulation,
then call [`score!`](@ref) (or [`finish!`](@ref) and [`person_score`](@ref)).

Activities are scored as they end (the first and last at `finish!`, with
overnight wrapping), legs at arrival. Car distance is the length of every
link entered (the departure link excluded); a teleported leg's distance is
its travel time × the teleport speed of `sim_config`. A [`PersonStuck`](@ref)
adds [`stuck_utility`](@ref) and stops scoring the person; the first
activity is then scored from `day_start` without wrapping.
"""
mutable struct ScoringFunction
    params::ScoringParams
    network::Network
    population::Population
    sim_config::SimConfig
    score::Vector{Float64}
    first_end::Vector{Float64}
    first_type::Vector{Symbol}
    act_start::Vector{Float64}
    act_type::Vector{Symbol}
    dep_time::Vector{Float64}
    dep_mode::Vector{Symbol}
    dist::Vector{Float64}
    stuck::BitVector
    driver::Vector{Int32}
    finished::Bool
    legs::Dict{Symbol,Int}
    travel_time_sum::Float64
    n_stuck::Int
end

function ScoringFunction(net::Network, pop::Population; params::ScoringParams = ScoringParams(),
                         sim_config::SimConfig = SimConfig())
    n = num_persons(pop)
    sf = ScoringFunction(params, net, pop, sim_config, zeros(n), fill(NaN, n), fill(:none, n), fill(NaN, n),
                         fill(:none, n), fill(NaN, n), fill(:none, n), zeros(n), falses(n), Int32[], false,
                         Dict{Symbol,Int}(), 0.0, 0)
    return reset!(sf)
end

Base.show(io::IO, sf::ScoringFunction) = print(io, "ScoringFunction(", length(sf.score), " persons)")

function reset!(sf::ScoringFunction)
    fill!(sf.score, 0.0)
    fill!(sf.first_end, NaN)
    fill!(sf.act_start, NaN)
    fill!(sf.dep_time, NaN)
    fill!(sf.dist, 0.0)
    fill!(sf.stuck, false)
    fill!(sf.driver, 0)
    for (k, p) in enumerate(sf.population.persons)
        t = isempty(p.plans) ? :none : (selected_plan(p).elements[1]::Activity).type
        sf.first_type[k] = t
        sf.act_type[k] = t
        sf.act_start[k] = isempty(p.plans) ? NaN : sf.params.day_start
    end
    sf.finished = false
    empty!(sf.legs)
    sf.travel_time_sum = 0.0
    sf.n_stuck = 0
    return sf
end

function handle!(sf::ScoringFunction, e::ActivityEnd)
    p = e.person
    sf.stuck[p] && return nothing
    if isnan(sf.first_end[p])
        sf.first_end[p] = e.time
        sf.first_type[p] = e.acttype
    else
        sf.score[p] += activity_utility(sf.params, e.acttype, sf.act_start[p], e.time)
    end
    sf.act_start[p] = NaN
    return nothing
end

function handle!(sf::ScoringFunction, e::ActivityStart)
    sf.stuck[e.person] && return nothing
    sf.act_start[e.person] = e.time
    sf.act_type[e.person] = e.acttype
    return nothing
end

function handle!(sf::ScoringFunction, e::PersonDeparture)
    p = e.person
    sf.stuck[p] && return nothing
    sf.dep_time[p] = e.time
    sf.dep_mode[p] = e.mode
    sf.dist[p] = 0.0
    return nothing
end

function handle!(sf::ScoringFunction, e::PersonEntersVehicle)
    v = e.vehicle
    v > length(sf.driver) && append!(sf.driver, zeros(Int32, max(v, 2 * length(sf.driver)) - length(sf.driver)))
    sf.driver[v] = e.person
    return nothing
end

function handle!(sf::ScoringFunction, e::LinkEnter)
    v = e.vehicle
    v <= length(sf.driver) || return nothing
    p = sf.driver[v]
    p > 0 && (sf.dist[p] += sf.network.links[e.link].length_m)
    return nothing
end

function handle!(sf::ScoringFunction, e::PersonArrival)
    p = e.person
    sf.stuck[p] && return nothing
    tt = e.time - sf.dep_time[p]
    mode = sf.dep_mode[p]
    cfg = sf.sim_config
    dist = mode in cfg.network_modes ? sf.dist[p] : tt * get(cfg.teleport_speed, mode, cfg.default_teleport_speed)
    sf.score[p] += leg_utility(sf.params, mode, sf.dep_time[p], tt, dist)
    sf.legs[mode] = get(sf.legs, mode, 0) + 1
    sf.travel_time_sum += tt
    return nothing
end

function handle!(sf::ScoringFunction, e::PersonStuck)
    p = e.person
    sf.stuck[p] && return nothing
    sf.stuck[p] = true
    sf.n_stuck += 1
    sf.score[p] += stuck_utility(sf.params)
    return nothing
end

"""
    finish!(scorer) -> scorer

Score the first and last activity of every person (overnight wrapping, see
[`ScoringParams`](@ref)). Called by [`score!`](@ref); idempotent.
"""
function finish!(sf::ScoringFunction)
    sf.finished && return sf
    sp = sf.params
    for p in eachindex(sf.score)
        sf.first_type[p] === :none && continue
        if isnan(sf.first_end[p])
            sf.stuck[p] || (sf.score[p] += activity_utility(sp, sf.first_type[p], sp.day_start, sp.day_end))
            continue
        end
        if sf.stuck[p] || isnan(sf.act_start[p])
            sf.score[p] += activity_utility(sp, sf.first_type[p], sp.day_start, sf.first_end[p])
        elseif sf.act_type[p] === sf.first_type[p]
            sf.score[p] += activity_utility(sp, sf.first_type[p], sf.act_start[p],
                                            sf.first_end[p] + sp.day_end - sp.day_start; opening_hours = false)
        else
            sf.score[p] += activity_utility(sp, sf.first_type[p], sp.day_start, sf.first_end[p]) +
                           activity_utility(sp, sf.act_type[p], sf.act_start[p], max(sp.day_end, sf.act_start[p]))
        end
    end
    sf.finished = true
    return sf
end

"Score of person `p` (internal id) after [`finish!`](@ref)."
person_score(sf::ScoringFunction, p::Integer) = (finish!(sf); sf.score[p])

"Number of completed legs per mode seen by the scorer."
mode_counts(sf::ScoringFunction) = copy(sf.legs)

"""
    score!(population, scorer; learning_rate = 1.0) -> population

Write each person's score into their selected plan: `new = (1 - rate) · old
+ rate · experienced` (MATSim's score averaging; the experienced score
alone when the plan has none yet).
"""
function score!(pop::Population, sf::ScoringFunction; learning_rate::Real = 1.0)
    finish!(sf)
    for (k, p) in enumerate(pop.persons)
        isempty(p.plans) && continue
        plan = selected_plan(p)
        s = sf.score[k]
        plan.score = isnan(plan.score) ? s : (1 - learning_rate) * plan.score + learning_rate * s
    end
    return pop
end
