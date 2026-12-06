_mean(x) = sum(x) / length(x)
_std(x) = sqrt(sum(abs2, x .- _mean(x)) / (length(x) - 1))

# Three zones on a line, each one two-way link pair centred at `xs`, plus a
# gateway pair far to the east.
function _line_world(xs = (0.0, 1000.0, 3000.0); pops = (3000, 2000, 1000), workers = (1500, 1200, 400),
                     jobs = (100.0, 200.0, 300.0))
    net = Network(; name = "line")
    for (k, x) in enumerate(xs)
        add_node!(net, "a$k", x - 50, 0.0)
        add_node!(net, "b$k", x + 50, 0.0)
        add_link!(net, "z$k>", "a$k", "b$k"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
        add_link!(net, "z$k<", "b$k", "a$k"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
    end
    add_node!(net, "g1", 9950.0, 0.0)
    add_node!(net, "g2", 10050.0, 0.0)
    add_link!(net, "gin", "g2", "g1"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
    add_link!(net, "gout", "g1", "g2"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000)
    zones = [Zone("Z$k"; population = pops[k], households = pops[k] ÷ 2, jobs = jobs[k], workers = workers[k],
                  home_links = [link_id(net, "z$k>"), link_id(net, "z$k<")])
             for k in eachindex(xs)]
    gws = [Gateway("G", link_id(net, "gin"), link_id(net, "gout"), 500)]
    return net, zones, gws
end

@testset "synthetic population" begin
    net, zones, gws = _line_world()

    @testset "zone and config inputs" begin
        z = Zone("f"; population = 1000, f_out = 0.237, home_links = [1])
        @test z.workers == 237
        @test_throws ArgumentError Zone("x"; population = 10, home_links = [1])
        @test_throws ArgumentError Zone("x"; population = 10, workers = 11, home_links = [1])
        @test_throws ArgumentError Zone("x"; population = 10, workers = 1, home_links = Int32[])
    end

    @testset "gravity model on a 3-zone line" begin
        D = zone_distances(zones, net)
        @test D[1, 2] ≈ 1000 && D[1, 3] ≈ 3000 && D[3, 2] ≈ 2000
        @test all(D[i, i] ≈ 0 for i in 1:3)
        beta = 1 / 1000
        w = [100 * exp(0.0), 200 * exp(-1.0), 300 * exp(-3.0)]
        expected = w ./ sum(w)                       # ≈ [0.539, 0.397, 0.064]
        P = gravity_probabilities([z.jobs for z in zones], D, beta)
        @test P[1, :] ≈ expected
        @test all(sum(P; dims = 2) .≈ 1)

        cfg = SynthPopConfig(; beta, p_secondary_worker = 0.0, p_secondary_nonworker = 0.0)
        big = [Zone("Z1"; population = 20000, workers = 20000, jobs = 100, home_links = zones[1].home_links),
               zones[2], zones[3]]
        pop = generate_population(big, Gateway[], net, cfg; rng = StableRNG(7))
        od = population_summary(pop).od
        n1 = sum(get(od, ("Z1", "Z$j"), 0) for j in 1:3)
        @test n1 == 20000
        for j in 1:3
            @test od[("Z1", "Z$j")] / n1 ≈ expected[j] atol = 0.01
        end
    end

    @testset "gravity calibration" begin
        cfg = SynthPopConfig()
        D = zone_distances(zones, net)
        jobs = [z.jobs for z in zones]
        free = mean_commute_distance(zones, D, gravity_probabilities(jobs, D, 0.0))
        b = calibrate_gravity!(cfg, zones, net; target = 1200.0)
        @test cfg.beta == b > 0
        @test mean_commute_distance(zones, D, gravity_probabilities(jobs, D, b)) ≈ 1200 rtol = 1e-6
        @test mean_commute_distance(zones, D, gravity_probabilities(jobs, D, 2b)) < 1200
        @test calibrate_gravity!(cfg, zones, net; target = free + 1) == 0.0
    end

    cfg = SynthPopConfig(; beta = 1 / 2000)
    pop = generate_population(zones, gws, net, cfg; rng = StableRNG(42))
    s = population_summary(pop; link_zone = zone_link_map(zones, gws))

    @testset "deterministic" begin
        again = generate_population(zones, gws, net, cfg; rng = StableRNG(42))
        mktempdir() do dir
            a = write_population_json(joinpath(dir, "a.json"), pop, net)
            b = write_population_json(joinpath(dir, "b.json"), again, net)
            @test read(a) == read(b)
            back = read_population_json(a, net)
            @test num_persons(back) == num_persons(pop) && length(back.vehicles) == length(pop.vehicles)
        end
        other = generate_population(zones, gws, net, cfg; rng = StableRNG(43))
        @test any(selected_plan(p).elements[1].end_time != selected_plan(q).elements[1].end_time
                  for (p, q) in zip(pop.persons, other.persons))
    end

    @testset "totals at 100 %" begin
        @test s.persons == 3000 + 2000 + 1000 + 500
        for z in zones
            residents = [p for p in pop.persons if p.attributes["home_zone"] == z.id]
            @test length(residents) == z.population
            nwork = count(p -> p.attributes["type"] == "worker", residents)
            @test abs(nwork - z.workers) <= 0.01 * z.workers
        end
        @test s.by_type["incommuter"] == 500
        @test sum(c for ((o, _), c) in s.od if o == "G") == 500
        @test sum(values(s.presence)) == s.persons
        @test sum(s.departures_per_hour) == sum(values(s.mode_counts))
        @test sum(values(s.mode_share)) ≈ 1
    end

    @testset "sampling" begin
        tenth = generate_population(zones, gws, net, SynthPopConfig(; sample_fraction = 0.1); rng = StableRNG(1))
        @test num_persons(tenth) == 300 + 200 + 100 + 50
        @test count(p -> p.attributes["type"] == "worker", tenth.persons) == 150 + 120 + 40
    end

    @testset "work start and duration distributions" begin
        workers = [p for p in pop.persons if p.attributes["type"] != "nonworker"]
        work = [selected_plan(p).elements[3] for p in workers]
        @test all(a.type == :work for a in work)
        starts = [a.start_time for a in work]
        durs = [a.end_time - a.start_time for a in work]
        @test length(starts) == 3600
        @test _mean(starts) ≈ 8.5 * 3600 atol = 3 * 2700 / sqrt(3600)
        @test _std(starts) ≈ 2700 rtol = 0.05
        @test _mean(durs) ≈ 8.5 * 3600 atol = 3 * 3600 / sqrt(3600)
        @test _std(durs) ≈ 3600 rtol = 0.05
        @test all(5 * 3600 <= t <= 12 * 3600 for t in starts)
    end

    @testset "plans" begin
        for p in pop.persons
            plan = selected_plan(p)
            @test validate_plan(plan, net; network_modes = (:car,)) === nothing
            els = plan.elements
            @test all(isodd(i) == (e isa Activity) for (i, e) in enumerate(els))
            @test els[1].type == :home && els[end].type == :home
            @test all(isempty(l.route) for l in legs(plan))
            acts = activities(plan)
            @test all(isfinite(a.end_time) for a in acts[1:end-1]) && isnan(acts[end].end_time)
            ends = [a.end_time for a in acts[1:end-1]]
            @test issorted(ends)
            @test length(unique(l.mode for l in legs(plan))) <= 1
        end
        @test s.activities[:home] == 2 * s.persons - count(p -> length(selected_plan(p).elements) == 1, pop.persons)
    end

    @testset "in-commuters start and end at the gateway" begin
        inc = [p for p in pop.persons if p.attributes["type"] == "incommuter"]
        @test length(inc) == 500
        for p in inc
            els = selected_plan(p).elements
            @test els[1].link == gws[1].entry_link
            @test els[end].link == gws[1].exit_link
        end
        @test get(s.presence, "G", 0) <= 5   # back home by 13:00 only in the far tails
    end

    @testset "vehicles go to car users only" begin
        car_users = [p for p in pop.persons if any(l.mode == :car for l in legs(selected_plan(p)))]
        @test length(pop.vehicles) == length(car_users)
        @test all(haskey(p.vehicles, :car) for p in car_users)
        @test all(p.attributes["car_available"] for p in car_users)
        @test all(isempty(p.vehicles) for p in pop.persons if !(p in car_users))
    end

    @testset "car availability keeps the prior mode shares" begin
        one_band = SynthPopConfig(; mode_bands = [Inf], car_availability = 0.5, p_secondary_nonworker = 1.0,
                                  mode_priors = Dict(:car => [0.4], :walk => [0.3], :pt => [0.3]))
        z = [Zone("A"; population = 20000, workers = 10000, jobs = 1, home_links = zones[1].home_links)]
        p2 = generate_population(z, Gateway[], net, one_band; rng = StableRNG(3))
        tours = [legs(selected_plan(p))[1].mode for p in p2.persons]
        @test count(==(:car), tours) / 20000 ≈ 0.4 atol = 0.012
        @test count(==(:walk), tours) / 20000 ≈ 0.3 atol = 0.012
        carless = [legs(selected_plan(p))[1].mode for p in p2.persons if !p.attributes["car_available"]]
        @test !(:car in carless)
        @test count(==(:walk), carless) / length(carless) ≈ 0.5 atol = 0.02
    end

    @testset "fit_mode_priors matches target shares" begin
        priors = Dict(:walk => [0.8, 0.2], :car => [0.2, 0.8])
        fitted = fit_mode_priors([100.0, 300.0], priors, Dict(:walk => 0.5, :car => 0.5))
        @test fitted[:walk][1] + fitted[:car][1] ≈ 1
        @test (100 * fitted[:walk][1] + 300 * fitted[:walk][2]) / 400 ≈ 0.5 atol = 1e-6
        @test fitted[:walk][1] > fitted[:walk][2]
    end
end
