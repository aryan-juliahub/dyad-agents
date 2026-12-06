export PlanStrategy, BestScore, ChangeExpBeta, SelectRandom, ReRoute, TimeAllocationMutator
export SubtourModeChoice, ChangeTripMode, is_innovative, apply_strategy!, has_car
export add_plan!, remove_worst_plan!, copy_plan
export ReplanningConfig, ReplanningContext, Scenario, replan!, iterate!

# --- plan memory ----------------------------------------------------------------

"Deep copy of a plan (legs and routes are not shared)."
copy_plan(p::Plan) =
    Plan(PlanElement[e isa Leg ? Leg(e.mode, copy(e.route), e.departure_time, e.travel_time) : e for e in p.elements],
         p.score)

_worse(a::Float64, b::Float64) = isnan(a) ? !isnan(b) : (!isnan(b) && a < b)

"""
    remove_worst_plan!(person; keep = 0) -> removed index or 0

Remove the plan with the lowest score (unscored plans first; the earliest
on ties), never the selected plan nor `person.plans[keep]`.
`person.selected` keeps pointing at the same plan. MATSim's
`WorstPlanForRemovalSelector`.
"""
function remove_worst_plan!(person::Person; keep::Integer = 0)
    worst = 0
    for (i, pl) in enumerate(person.plans)
        (i == keep || i == person.selected) && continue
        (worst == 0 || _worse(pl.score, person.plans[worst].score)) && (worst = i)
    end
    worst == 0 && return 0
    deleteat!(person.plans, worst)
    person.selected > worst && (person.selected -= 1)
    return worst
end

"""
    add_plan!(person, plan; max_plans = 5, select = true) -> person

Append `plan` to the person's plan memory (selecting it), then remove the
worst plans other than `plan` and the selected one while the memory holds
more than `max_plans`.
"""
function add_plan!(person::Person, plan::Plan; max_plans::Integer = 5, select::Bool = true)
    push!(person.plans, plan)
    select && (person.selected = length(person.plans))
    while length(person.plans) > max(max_plans, 1)
        remove_worst_plan!(person; keep = findfirst(p -> p === plan, person.plans)) == 0 && break
    end
    return person
end

"""
    has_car(person) -> Bool

`false` when the person's `"car_avail"` attribute is `false`, `"never"` or
`"no"`; `true` otherwise.
"""
function has_car(p::Person)
    v = get(p.attributes, "car_avail", true)
    return !(v === false || v in ("never", "no", "false"))
end

# --- strategies -------------------------------------------------------------------

"""
    PlanStrategy

A replanning strategy. Selectors (`BestScore`, `ChangeExpBeta`,
`SelectRandom`) pick a plan from memory; innovative strategies (`ReRoute`,
`TimeAllocationMutator`, `SubtourModeChoice`, `ChangeTripMode`) copy the
selected plan, modify the copy and add it with [`add_plan!`](@ref).
Implement [`apply_strategy!`](@ref) and [`is_innovative`](@ref) for new ones.
"""
abstract type PlanStrategy end

"Select the plan with the highest score."
struct BestScore <: PlanStrategy end

"Select a plan uniformly at random."
struct SelectRandom <: PlanStrategy end

"""
    ChangeExpBeta(; beta = 1.0, change_probability = 0.01)

MATSim's `ExpBetaPlanChanger`: draw a plan uniformly from memory (possibly
the current one) and switch to it with probability `min(1,
change_probability · exp(beta/2 · (s_other − s_current)))`. Its stationary
distribution is the logit `P(i) ∝ exp(beta · sᵢ)`. An unscored current
plan is kept; an unscored drawn plan is taken.
"""
Base.@kwdef struct ChangeExpBeta <: PlanStrategy
    beta::Float64 = 1.0
    change_probability::Float64 = 0.01
end

"Re-route every network-mode leg of a copy of the selected plan on the current travel times."
struct ReRoute <: PlanStrategy end

"""
    TimeAllocationMutator(; range = 1800.0)

Shift the end time (or, without one, the maximum duration) of every
activity but the last by an independent `U(−range, range)` seconds,
floored at zero.
"""
Base.@kwdef struct TimeAllocationMutator <: PlanStrategy
    range::Float64 = 1800.0
end

"""
    SubtourModeChoice(; modes = [:car, :pt])

Pick one home-based tour of a copy of the selected plan (legs between two
visits to the first activity's link; the whole plan if it never returns)
and switch all its legs to another mode from `modes`, drawn uniformly.
`:car` is offered only to persons who [`has_car`](@ref).
"""
Base.@kwdef struct SubtourModeChoice <: PlanStrategy
    modes::Vector{Symbol} = [:car, :pt]
end

"""
    ChangeTripMode(; modes = [:car, :pt])

Switch every leg of a copy of the selected plan to another mode from
`modes` (`:car` only for persons who [`has_car`](@ref)).
"""
Base.@kwdef struct ChangeTripMode <: PlanStrategy
    modes::Vector{Symbol} = [:car, :pt]
end

"`true` for strategies that create new plans (switched off after `innovation_off`)."
is_innovative(::PlanStrategy) = false
is_innovative(::Union{ReRoute,TimeAllocationMutator,SubtourModeChoice,ChangeTripMode}) = true

"""
    ReplanningContext(network; travel_times, router = Router(network),
                      network_modes = [:car], max_plans = 5)

What strategies need besides the person: current link travel times, a
router, which modes are routed on the network, and the plan memory size.
"""
Base.@kwdef struct ReplanningContext
    network::Network
    travel_times::TravelTimes
    router::Router
    network_modes::Vector{Symbol} = [:car]
    max_plans::Int = 5
end
ReplanningContext(net::Network; travel_times::TravelTimes = TravelTimes(net), router::Router = Router(net),
                  network_modes = [:car], max_plans::Integer = 5) =
    ReplanningContext(net, travel_times, router, Vector{Symbol}(network_modes), Int(max_plans))

"""
    apply_strategy!(strategy, person, ctx::ReplanningContext, rng) -> person

Apply one strategy to one person's plan memory.
"""
function apply_strategy! end

function apply_strategy!(::BestScore, person::Person, ::ReplanningContext, ::AbstractRNG)
    best = 1
    for (i, pl) in enumerate(person.plans)
        _worse(person.plans[best].score, pl.score) && (best = i)
    end
    person.selected = best
    return person
end

function apply_strategy!(::SelectRandom, person::Person, ::ReplanningContext, rng::AbstractRNG)
    person.selected = rand(rng, eachindex(person.plans))
    return person
end

function apply_strategy!(s::ChangeExpBeta, person::Person, ::ReplanningContext, rng::AbstractRNG)
    plans = person.plans
    cur = plans[person.selected]
    (length(plans) <= 1 || isnan(cur.score)) && return person
    k = rand(rng, eachindex(plans))
    other = plans[k]
    if isnan(other.score) || rand(rng) < s.change_probability * exp(0.5 * s.beta * (other.score - cur.score))
        person.selected = k
    end
    return person
end

function _innovate!(f, person::Person, ctx::ReplanningContext)
    plan = copy_plan(selected_plan(person))
    plan.score = NaN
    f(plan) === false && return person
    return add_plan!(person, plan; max_plans = ctx.max_plans)
end

apply_strategy!(::ReRoute, person::Person, ctx::ReplanningContext, ::AbstractRNG) =
    _innovate!(person, ctx) do plan
        route_plan!(ctx.router, plan; travel_times = ctx.travel_times, modes = ctx.network_modes, reroute = true)
    end

function apply_strategy!(s::TimeAllocationMutator, person::Person, ctx::ReplanningContext, rng::AbstractRNG)
    return _innovate!(person, ctx) do plan
        els = plan.elements
        for i in 1:2:length(els)-1
            a = els[i]::Activity
            δ = s.range * (2 * rand(rng) - 1)
            if isfinite(a.end_time)
                els[i] = Activity(a.type, a.link, a.x, a.y, a.start_time, max(a.end_time + δ, 0.0), a.max_duration)
            elseif isfinite(a.max_duration)
                els[i] = Activity(a.type, a.link, a.x, a.y, a.start_time, a.end_time, max(a.max_duration + δ, 0.0))
            end
        end
        for i in 2:2:length(els)
            (els[i]::Leg).departure_time = NaN
        end
    end
end

_offered_modes(modes, person) = has_car(person) ? modes : filter(!=(:car), modes)

function _set_mode!(legs, mode::Symbol)
    for leg in legs
        leg.mode = mode
        leg.route = Int32[]
        leg.travel_time = NaN
        leg.departure_time = NaN
    end
end

function _draw_mode(rng, offered, current)
    choices = length(current) == 1 ? filter(!in(current), offered) : offered
    isempty(choices) && return nothing
    return rand(rng, choices)
end

function apply_strategy!(s::SubtourModeChoice, person::Person, ctx::ReplanningContext, rng::AbstractRNG)
    return _innovate!(person, ctx) do plan
        els = plan.elements
        length(els) >= 3 || return false
        home = (els[1]::Activity).link
        tours = StepRange{Int,Int}[]
        start = 2
        for i in 3:2:length(els)
            if (els[i]::Activity).link == home || i == length(els)
                push!(tours, start:2:i-1)
                start = i + 1
            end
        end
        tour = rand(rng, tours)
        tl = Leg[els[i] for i in tour]
        mode = _draw_mode(rng, _offered_modes(s.modes, person), unique(l.mode for l in tl))
        mode === nothing && return false
        _set_mode!(tl, mode)
    end
end

function apply_strategy!(s::ChangeTripMode, person::Person, ctx::ReplanningContext, rng::AbstractRNG)
    return _innovate!(person, ctx) do plan
        ls = legs(plan)
        isempty(ls) && return false
        mode = _draw_mode(rng, _offered_modes(s.modes, person), unique(l.mode for l in ls))
        mode === nothing && return false
        _set_mode!(ls, mode)
    end
end

# --- configuration and loop ------------------------------------------------------

"""
    ReplanningConfig(; kwargs...)

- `strategies`: `strategy => weight` pairs; each person draws one per
  iteration in proportion to the weights. Default: `ChangeExpBeta()` 0.8,
  `ReRoute()` 0.1, `TimeAllocationMutator()` 0.05, `SubtourModeChoice()`
  0.05.
- `innovation_off = nothing`: from this iteration on only selectors are
  drawn (weights renormalised); `nothing` means 80 % of the iterations,
  MATSim's `fractionOfIterationsToDisableInnovation`.
- `max_plans = 5`: plan memory per person.
- `travel_time_alpha = 1.0`: smoothing of link travel times between
  iterations (`new = (1 − α) old + α observed`).
- `learning_rate = 1.0`: score averaging, see [`score!`](@ref).
- `travel_time_bin = 900.0`, `travel_time_bins = 120`: [`TravelTimes`](@ref) slots.
"""
Base.@kwdef struct ReplanningConfig
    strategies::Vector{Pair{PlanStrategy,Float64}} =
        Pair{PlanStrategy,Float64}[ChangeExpBeta() => 0.8, ReRoute() => 0.1,
                                   TimeAllocationMutator() => 0.05, SubtourModeChoice() => 0.05]
    innovation_off::Union{Nothing,Int} = nothing
    max_plans::Int = 5
    travel_time_alpha::Float64 = 1.0
    learning_rate::Float64 = 1.0
    travel_time_bin::Float64 = 900.0
    travel_time_bins::Int = 120
end

"""
    Scenario(network, population; config = ReplanningConfig(), sim = SimConfig(),
             scoring = ScoringParams())

Everything [`iterate!`](@ref) needs. Holds the learned [`TravelTimes`](@ref)
and a [`Router`](@ref), both reused across iterations.
"""
struct Scenario
    network::Network
    population::Population
    config::ReplanningConfig
    sim::SimConfig
    scoring::ScoringParams
    travel_times::TravelTimes
    router::Router
end

function Scenario(net::Network, pop::Population; config::ReplanningConfig = ReplanningConfig(),
                  sim::SimConfig = SimConfig(), scoring::ScoringParams = ScoringParams())
    tt = TravelTimes(net; bin = config.travel_time_bin, nbins = config.travel_time_bins)
    return Scenario(net, pop, config, sim, scoring, tt, Router(net))
end

Base.show(io::IO, sc::Scenario) = print(io, "Scenario(", sc.network, ", ", sc.population, ")")

ReplanningContext(sc::Scenario) =
    ReplanningContext(sc.network, sc.travel_times, sc.router, sc.sim.network_modes, sc.config.max_plans)

function _draw_strategy(rng, strategies, total)
    u = rand(rng) * total
    for (s, w) in strategies
        u < w && return s
        u -= w
    end
    return first(strategies[end])
end

"""
    replan!(population, ctx, strategies; rng) -> population

Apply one strategy, drawn by weight from `strategies` (`strategy => weight`
pairs), to every person with a plan, in person order.
"""
function replan!(pop::Population, ctx::ReplanningContext, strategies; rng::AbstractRNG)
    total = sum(last, strategies)
    total > 0 || return pop
    for p in pop.persons
        isempty(p.plans) && continue
        apply_strategy!(_draw_strategy(rng, strategies, total), p, ctx, rng)
    end
    return pop
end

function _iteration_stats(it, pop, sf, n_stuck)
    ex = best = worst = avg = 0.0
    n = 0
    for p in pop.persons
        isempty(p.plans) && continue
        n += 1
        ex += selected_plan(p).score
        s = [pl.score for pl in p.plans if !isnan(pl.score)]
        best += maximum(s)
        worst += minimum(s)
        avg += sum(s) / length(s)
    end
    nlegs = sum(values(sf.legs); init = 0)
    shares = Dict(m => c / nlegs for (m, c) in sf.legs)
    return (; iteration = it, avg_executed = ex / n, avg_best = best / n, avg_worst = worst / n,
            avg_average = avg / n, mode_shares = shares, mean_travel_time = nlegs == 0 ? NaN : sf.travel_time_sum / nlegs,
            stuck = n_stuck, legs = nlegs)
end

"""
    iterate!(scenario; iterations, rng, on_iteration = nothing) -> Vector{NamedTuple}
    iterate!(network, population; iterations, rng, config, sim, scoring, on_iteration)

MATSim's co-evolution loop. Iteration `k = 1, …, iterations`:

1. (`k > 1`) replan: each person draws a strategy from
   `config.strategies`; innovative ones only before `config.innovation_off`;
2. route the network-mode legs of selected plans that have no route, on the
   learned travel times;
3. run a fresh [`QSim`](@ref) (seeded from `rng`) with a
   [`ScoringFunction`](@ref) and a [`TravelTimeCollector`](@ref); persons
   still travelling at `sim.end_time` are scored as stuck;
4. write scores into the selected plans and blend the observed link travel
   times into `scenario.travel_times`;
5. call `on_iteration(stats, scenario)`.

Returns one named tuple per iteration (MATSim's scorestats and more):
`iteration`, `avg_executed`, `avg_best`, `avg_worst`, `avg_average`,
`mode_shares` (mode → fraction of completed legs), `mean_travel_time` (s
per completed leg), `stuck` (persons), `legs`.
"""
function iterate!(sc::Scenario; iterations::Integer, rng::AbstractRNG, on_iteration = nothing)
    cfg = sc.config
    off = cfg.innovation_off === nothing ? round(Int, 0.8 * iterations) + 1 : cfg.innovation_off
    selectors = filter(s -> !is_innovative(first(s)), cfg.strategies)
    ctx = ReplanningContext(sc)
    net, pop = sc.network, sc.population
    stats = NamedTuple[]
    for it in 1:iterations
        it > 1 && replan!(pop, ctx, it < off ? cfg.strategies : selectors; rng)
        route!(pop, net; travel_times = sc.travel_times, modes = sc.sim.network_modes)
        sim = QSim(net, pop; config = sc.sim, rng = StableRNG(rand(rng, UInt64)))
        sf = subscribe!(sim.bus, ScoringFunction(net, pop; params = sc.scoring, sim_config = sc.sim))
        ttc = subscribe!(sim.bus, TravelTimeCollector(net; bin = cfg.travel_time_bin,
                                                      nbins = cfg.travel_time_bins, alpha = cfg.travel_time_alpha))
        run!(sim)
        for p in pop.persons
            st = agent_state(sim, p.id)
            (st == DRIVING || st == TELEPORTING) &&
                handle!(sf, PersonStuck(sim_time(sim), p.id, Int32(0), sf.dep_mode[p.id]))
        end
        score!(pop, sf; learning_rate = cfg.learning_rate)
        update!(sc.travel_times, ttc)
        s = _iteration_stats(it, pop, sf, sf.n_stuck)
        push!(stats, s)
        on_iteration === nothing || on_iteration(s, sc)
    end
    return stats
end

iterate!(net::Network, pop::Population; config::ReplanningConfig = ReplanningConfig(), sim::SimConfig = SimConfig(),
         scoring::ScoringParams = ScoringParams(), kw...) =
    iterate!(Scenario(net, pop; config, sim, scoring); kw...)
