avg(x) = sum(x) / length(x)

const H = 3600.0

# Two links far enough apart that only the plan's teleport times matter.
function two_link_network()
    net = Network()
    for (n, x) in (("a", 0.0), ("b", 100.0), ("c", 200.0))
        add_node!(net, n, x, 0.0)
    end
    add_link!(net, "l1", "a", "b"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
    add_link!(net, "l2", "b", "c"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
    return net
end

commute(home_end; tt = 1800.0, work_end = 17H, mode = :walk) =
    Plan([Activity(:home, 1; end_time = home_end), Leg(mode; travel_time = tt),
          Activity(:work, 2; end_time = work_end), Leg(mode; travel_time = tt), Activity(:home, 1)])

function simulate_score(net, plan; params = ScoringParams(), config = SimConfig())
    pop = Population()
    add_person!(pop, "p"; plans = [plan])
    sim = QSim(net, pop; config)
    sf = subscribe!(sim.bus, ScoringFunction(net, pop; params, sim_config = config))
    run!(sim)
    score!(pop, sf)
    return selected_plan(pop.persons[1]).score
end

@testset "scoring" begin
    net = two_link_network()
    @testset "hand calculation" begin
        # Home wraps overnight: 8 h + (24 − 17.5) h = 14.5 h, t₀ = 12 h·e^(−10/12),
        # so 6·12·ln(14.5/t₀) = 72 ln(14.5/12) + 60. Work 8.5 h → 48 ln(8.5/8) + 60.
        expected = 72 * log(14.5 / 12) + 60 + 48 * log(8.5 / 8) + 60 - 6 * 0.5 * 2
        @test expected ≈ 130.53540 atol = 1e-5
        @test abs(simulate_score(net, commute(8H)) - expected) < 1e-9
        sp = ScoringParams()
        @test zero_utility_duration(sp, sp.activities[:home]) ≈ 12H * exp(-10 / 12)
        @test activity_utility(sp, :work, 8.5H, 17H) ≈ 48 * log(8.5 / 8) + 60
    end

    @testset "car leg with distance cost, no wrapping" begin
        bn = bottleneck_network()
        # in → bottleneck (100 s, 1000 m) → out (50 s, 1000 m); home ≠ work.
        plan = Plan([Activity(:home, 1; end_time = 8H), Leg(:car; route = Int32[1, 2, 3]), Activity(:work, 3)])
        modes = merge(ScoringParams().modes, Dict(:car => ModeParams(; monetary_distance_rate = -1e-4)))
        sp = ScoringParams(; modes)
        work_dur = 18H - (8H + 150)
        expected = 72 * log(8 / 12) + 60 + 48 * log(work_dur / 8H) + 60 - 6 * 150 / H - 2000 * 1e-4
        @test abs(simulate_score(bn, plan; params = sp) - expected) < 1e-9
    end

    @testset "late arrival" begin
        # Arrive at work 09:30, half an hour after its latest start time.
        expected = 72 * log(15.5 / 12) + 60 + 48 * log(7.5 / 8) + 60 - 18 * 0.5 - 6
        @test abs(simulate_score(net, commute(9H)) - expected) < 1e-9
        on_time = simulate_score(net, commute(8.5H))
        sp = ScoringParams(; beta_late = 0.0)
        @test simulate_score(net, commute(9H); params = sp) - simulate_score(net, commute(9H)) ≈ 9.0
        @test on_time > simulate_score(net, commute(9H))
    end

    @testset "stuck penalty" begin
        sp = ScoringParams()
        @test stuck_utility(sp) == -18 * 24
        pop = Population()
        add_person!(pop, "p"; plans = [commute(8H)])
        sf = ScoringFunction(net, pop)
        for e in (ActivityEnd(8H, 1, 1, :home), PersonDeparture(8H, 1, 1, :walk), PersonStuck(9H, 1, 1, :walk),
                  PersonArrival(9.5H, 1, 2, :walk), ActivityStart(9.5H, 1, 2, :work))
            handle!(sf, e)
        end
        @test person_score(sf, 1) ≈ 72 * log(8 / 12) + 60 - 432 atol = 1e-9
        # A person still driving when the simulation ends is scored as stuck.
        bn = bottleneck_network()
        pop = Population()
        add_person!(pop, "p"; plans = [Plan([Activity(:home, 1; end_time = 8H), Leg(:car; route = Int32[1, 2, 3]),
                                             Activity(:work, 3)])])
        st = iterate!(bn, pop; iterations = 1, rng = StableRNG(1), sim = SimConfig(; end_time = 8H + 60))
        @test st[1].stuck == 1
        @test selected_plan(pop.persons[1]).score ≈ 72 * log(8 / 12) + 60 - 432
    end

    @testset "travel time modifier" begin
        heat = ScoringParams(; beta_trav_modifier = (mode, t) -> mode === :walk && t > 12H ? -12.0 : 0.0)
        # Only the evening walk (departing 17:00) pays the extra 12 utils/h for 0.5 h.
        @test simulate_score(net, commute(8H); params = heat) ≈ simulate_score(net, commute(8H)) - 6
        @test leg_utility(heat, :car, 13H, H, 0.0) == -6.0
    end
end

@testset "plan memory" begin
    p = Person(1, "p", Dict{String,Any}(), Plan[], 1, Dict{Symbol,Int32}())
    for s in (5.0, 1.0, 7.0, 3.0, 9.0)
        push!(p.plans, Plan(PlanElement[Activity(:home, 1)]; score = s))
    end
    p.selected = 2
    new = Plan(PlanElement[Activity(:home, 1)])
    add_plan!(p, new; max_plans = 5)
    @test length(p.plans) == 5
    @test [pl.score for pl in p.plans[1:4]] == [5.0, 7.0, 3.0, 9.0]
    @test p.plans[p.selected] === new
    # Neither the selected (unscored) plan nor the added one is removed.
    add_plan!(p, Plan(PlanElement[Activity(:home, 1)]; score = 4.0); max_plans = 5, select = false)
    @test [pl.score for pl in p.plans[[1, 2, 3, 5]]] == [5.0, 7.0, 9.0, 4.0]
    @test p.plans[p.selected] === new
    @test remove_worst_plan!(p) == 5
    @test p.plans[p.selected] === new

    net = two_link_network()
    pop = Population()
    add_person!(pop, "p"; plans = [commute(8H)])
    ctx = ReplanningContext(net; max_plans = 3)
    rng = StableRNG(3)
    for k in 1:20
        selected_plan(pop.persons[1]).score = k
        apply_strategy!(TimeAllocationMutator(), pop.persons[1], ctx, rng)
        @test length(pop.persons[1].plans) <= 3
    end
    # The two best scores survive next to the newest, unscored plan.
    @test sort([pl.score for pl in pop.persons[1].plans if !isnan(pl.score)]) == [19.0, 20.0]
    ends = [pl.elements[1].end_time for pl in pop.persons[1].plans]
    @test all(e -> abs(e - 8H) <= 20 * 1800, ends)
end

@testset "selectors" begin
    mk(scores...) = (p = Person(1, "p", Dict{String,Any}(), [Plan(PlanElement[Activity(:home, 1)]; score = s) for s in scores],
                                1, Dict{Symbol,Int32}()); p)
    ctx = ReplanningContext(two_link_network())
    p = mk(1.0, 4.0, 2.0)
    apply_strategy!(BestScore(), p, ctx, StableRNG(1))
    @test p.selected == 2
    rng = StableRNG(11)
    counts = zeros(Int, 3)
    for _ in 1:30_000
        apply_strategy!(SelectRandom(), p, ctx, rng)
        counts[p.selected] += 1
    end
    @test all(c -> abs(c / 30_000 - 1 / 3) < 0.02, counts)

    # One step from plan 1: the other plan is drawn with probability 1/2 and
    # taken with probability min(1, 0.01·exp(β/2·Δ)).
    for (Δ, β) in ((6.0, 1.0), (9.0, 1.0), (-2.0, 1.0), (3.0, 2.0))
        hits = 0
        for _ in 1:10_000
            q = mk(0.0, Δ)
            apply_strategy!(ChangeExpBeta(; beta = β), q, ctx, rng)
            hits += q.selected == 2
        end
        expected = 0.5 * min(1.0, 0.01 * exp(β / 2 * Δ))
        @test abs(hits / 10_000 - expected) < 0.02
        @test abs(hits / 10_000 - expected) < 4 * sqrt(expected * (1 - expected) / 10_000) + 1e-3
    end
    # Stationary choice over many persons is the logit exp(s₁)/(exp(s₁)+exp(s₂)).
    qs = [mk(1.0, 0.0) for _ in 1:10_000]
    foreach(q -> q.selected = 2, qs)
    for _ in 1:600, q in qs
        apply_strategy!(ChangeExpBeta(), q, ctx, rng)
    end
    share = count(q -> q.selected == 1, qs) / length(qs)
    @test abs(share - exp(1) / (exp(1) + 1)) < 0.02
    # Unscored current plans are kept; unscored drawn plans are taken.
    q = mk(NaN, 5.0)
    apply_strategy!(ChangeExpBeta(), q, ctx, rng)
    @test q.selected == 1
end

@testset "mode choice strategies" begin
    net = two_link_network()
    ctx = ReplanningContext(net)
    rng = StableRNG(5)
    pop = Population()
    add_person!(pop, "car"; plans = [commute(8H; mode = :car, tt = NaN)])
    add_person!(pop, "nocar"; plans = [commute(8H; mode = :walk)], attributes = Dict{String,Any}("car_avail" => "never"))
    @test has_car(pop.persons[1]) && !has_car(pop.persons[2])
    for _ in 1:10
        apply_strategy!(SubtourModeChoice(; modes = [:car, :walk, :bike]), pop.persons[2], ctx, rng)
        apply_strategy!(ChangeTripMode(; modes = [:car, :walk]), pop.persons[1], ctx, rng)
    end
    @test all(l.mode != :car for pl in pop.persons[2].plans for l in legs(pl))
    @test all(length(unique(l.mode for l in legs(pl))) == 1 for pl in pop.persons[2].plans)
    # Car plan → walk only (the drawn mode differs from the current one).
    @test legs(pop.persons[1].plans[2])[1].mode == :walk
    # Two home-based tours: only one of them changes.
    pl = Plan([Activity(:home, 1; end_time = 8H), Leg(:car), Activity(:work, 2; end_time = 12H), Leg(:car),
               Activity(:home, 1; end_time = 13H), Leg(:car), Activity(:shop, 2; end_time = 14H), Leg(:car),
               Activity(:home, 1)])
    add_person!(pop, "tours"; plans = [pl])
    apply_strategy!(SubtourModeChoice(; modes = [:car, :pt]), pop.persons[3], ctx, rng)
    m = [l.mode for l in legs(selected_plan(pop.persons[3]))]
    @test m in ([:pt, :pt, :car, :car], [:car, :car, :pt, :pt])
    @test all(l.mode == :car for l in legs(pl))
end

# Uniform departures every `dt` s from 06:00 on the Pigou network. The top
# route has one bottleneck (top1); the bottom route never congests.
function pigou_population(net, N, dt)
    pop = Population()
    for k in 1:N
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, link_id(net, "orig"); end_time = 6H + (k - 1) * dt),
                                               Leg(:car), Activity(:work, link_id(net, "dest"))])])
    end
    return pop
end

@testset "Wardrop equilibrium on the Pigou network" begin
    C, N, dt = 360.0, 1200, 6.0
    net = pigou_network(; fast_capacity_vph = C, slow_length_m = 12_000)
    top1 = link_id(net, "top1")
    route_of(names) = Int32[link_id(net, n) for n in names]
    top, bot = route_of(("orig", "top1", "top2", "dest")), route_of(("orig", "bot1", "bot2", "dest"))

    # Measure the congested travel-time function: everyone on top.
    pop = pigou_population(net, N, dt)
    foreach(p -> selected_plan(p).elements[2].route = copy(top), pop.persons)
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    log = subscribe!(sim.bus, EventLog())
    run!(sim)
    arr = Dict(e.person => e.time for e in log.events if e isa PersonArrival)
    T_top = [arr[k] - (6H + (k - 1) * dt) for k in 1:N]
    leaves = [e.time for e in log.events if e isa LinkLeave && e.link == top1]
    h = (leaves[end] - leaves[1]) / (N - 1)
    T0 = T_top[1]
    @test h ≈ 3600 / C
    @test T_top ≈ [T0 + (k - 1) * (h - dt) for k in 1:N]
    pop1 = pigou_population(net, 1, dt)
    selected_plan(pop1.persons[1]).elements[2].route = copy(bot)
    sim = QSim(net, pop1)
    tc = subscribe!(sim.bus, TripCounter())
    run!(sim)
    T_bot = mean_travel_time(tc, :car)
    Δ = T_bot - T0
    @test (T0, T_bot) == (105.0, 605.0)

    # Wardrop (dynamic): top users pass top1 back to back, and the last one
    # still finds a queue delay ≤ Δ, so they span (N − 1)·dt + Δ seconds.
    n_star = floor(Int, ((N - 1) * dt + Δ) / h) + 1
    share_star = n_star / N
    @test share_star ≈ 0.6417 atol = 1e-4

    pop = pigou_population(net, N, dt)
    cfg = ReplanningConfig(; strategies = [ChangeExpBeta() => 0.95, ReRoute() => 0.05], innovation_off = 81)
    sp = ScoringParams(; activities = Dict(:home => ActivityParams(; typical_duration = 12H),
                                           :work => ActivityParams(; typical_duration = 8H)))
    sc = Scenario(net, pop; config = cfg, sim = SimConfig(; stuck_time = Inf), scoring = sp)
    split = Float64[]
    stats = iterate!(sc; iterations = 100, rng = StableRNG(2024),
                     on_iteration = (s, sc) -> push!(split, count(p -> selected_plan(p).elements[2].route == top,
                                                                  sc.population.persons) / N))
    @test length(stats) == 100
    @test split[1] == 1.0
    @test all(p -> selected_plan(p).elements[2].route in (top, bot), pop.persons)
    @test abs(split[end] - share_star) < 0.02
    @test abs(avg(split[61:80]) - share_star) < 0.02
    ex = [s.avg_executed for s in stats]
    @test avg(ex[91:100]) >= avg(ex[81:90]) - 0.01
    @test avg(ex[81:100]) > ex[1]
    @test all(s -> s.avg_best >= s.avg_executed - 1e-9, stats)
    @test all(s -> s.stuck == 0, stats)
    @test stats[end].mode_shares == Dict(:car => 1.0)
end

@testset "mode choice converges to walking for short trips" begin
    net = Network()
    for (n, x, y) in (("s", 0, 0), ("o", 100, 0), ("d", 200, 0), ("e", 300, 0),
                      ("S", 0, 5000), ("O", 100, 5000), ("D", 8000, 5000), ("E", 8100, 5000))
        add_node!(net, n, Float64(x), Float64(y))
    end
    road = (capacity_vph = 1e5, lanes = 10)
    # Short OD: 200 m apart, but the car detours 15 km each way.
    add_link!(net, "h", "s", "o"; length_m = 100, freespeed_mps = 10, road...)
    add_link!(net, "road", "o", "d"; length_m = 15_000, freespeed_mps = 10, road...)
    add_link!(net, "w", "d", "e"; length_m = 100, freespeed_mps = 10, road...)
    add_link!(net, "back", "e", "s"; length_m = 15_000, freespeed_mps = 10, road...)
    add_link!(net, "H", "S", "O"; length_m = 100, freespeed_mps = 10, road...)
    add_link!(net, "R", "O", "D"; length_m = 7900, freespeed_mps = 20, road...)
    add_link!(net, "W", "D", "E"; length_m = 100, freespeed_mps = 10, road...)
    add_link!(net, "B", "E", "S"; length_m = 8100, freespeed_mps = 20, road...)
    pop = Population()
    for k in 1:220
        short = k <= 100 || k > 200
        hl, wl = short ? (link_id(net, "h"), link_id(net, "w")) : (link_id(net, "H"), link_id(net, "W"))
        mode = k > 200 ? :walk : :car
        attrs = k > 200 ? Dict{String,Any}("car_avail" => "never") : Dict{String,Any}()
        add_person!(pop, "p$k"; attributes = attrs,
                    plans = [Plan([Activity(:home, hl; end_time = 8H + k), Leg(mode), Activity(:work, wl; end_time = 17H + k),
                                   Leg(mode), Activity(:home, hl)])])
    end
    cfg = ReplanningConfig(; strategies = [ChangeExpBeta() => 0.8, SubtourModeChoice(; modes = [:car, :walk]) => 0.2],
                           innovation_off = 41)
    walk_share(r) = count(p -> selected_plan(p).elements[2].mode == :walk, pop.persons[r]) / length(r)
    short_walk = Float64[]
    stats = iterate!(net, pop; config = cfg, iterations = 50, rng = StableRNG(1),
                     on_iteration = (s, sc) -> push!(short_walk, walk_share(1:100)))
    @test short_walk[1] == 0.0
    @test short_walk[end] >= 0.95
    @test walk_share(101:200) <= 0.05
    @test all(l.mode == :walk for p in pop.persons[201:220] for pl in p.plans for l in legs(pl))
    @test stats[end].avg_executed > stats[1].avg_executed
    @test stats[end].mode_shares[:walk] > stats[1].mode_shares[:walk]
end
