using DyadAgents: Every

# Ring n1 → n2 → n3 → n4 → n1 at 10 m/s: w1 100 s, w2 50 s, w3 100 s, w4 50 s.
function waste_ring()
    net = Network()
    for (i, (x, y)) in enumerate(((0.0, 0.0), (1000.0, 0.0), (1000.0, 500.0), (0.0, 500.0)))
        add_node!(net, "n$i", x, y)
    end
    for (name, a, b, len) in (("w1", 1, 2, 1000), ("w2", 2, 3, 500), ("w3", 3, 4, 1000), ("w4", 4, 1, 500))
        add_link!(net, name, "n$a", "n$b"; length_m = len, freespeed_mps = 10, capacity_vph = 1.0e6, lanes = 10)
    end
    return net
end

no_waste(net) = ProfileGeneration(Int32[1], [0.0])
quiet_sensor() = BinSensor(; period = 60.0, noise = 0.0, step = 0.0)
wevents(log, kind) = [e for e in log.events if e isa ControllerEvent && e.kind === kind]

function ring_system(; fills = fill(50.0, 4), capacity_kg = 10_000.0, strategy = FixedRounds(; rounds = Dict(1 => [1, 2, 3, 4])),
                     shifts = [(1200.0, 1200.0 + 3600)], generation = nothing, bin_capacity = 100.0, full_fraction = 1.0,
                     sensors = [quiet_sensor() for _ in 1:4], unload = "w4", unload_s = 300.0, service_s = 45.0,
                     k_nearest = 1)
    net = waste_ring()
    bins = [Bin("b$i", link_id(net, "w$i"); capacity_kg = bin_capacity, fill = fills[i], parish = isodd(i) ? "odd" : "even",
                sensor = sensors[i]) for i in 1:4]
    trucks = [Truck("t1"; depot = link_id(net, "w4"), unload = link_id(net, unload), capacity_kg, service_s, unload_s,
                    shifts, max_shift_s = 24 * 3600.0, full_fraction)]
    gen = generation === nothing ? no_waste(net) : generation(net)
    sys = WasteSystem(net, bins, trucks; generation = gen, strategy, update_interval = 60.0, k_nearest)
    sim = QSim(net, Population())
    add_waste_system!(sim, sys)
    log = subscribe!(sim.bus, EventLog())
    stats = subscribe!(sim.bus, WasteStats(sys))
    return net, sys, sim, log, stats
end

@testset "FixedRounds: 4-bin ring by hand" begin
    net, sys, sim, log, stats = ring_system()
    run!(sim; until = 6000)
    em = wevents(log, :bin_emptied)
    # Shift opens at 1200; drive w1 (100 s), 45 s service, w2 (50 s), 45 s, w3 (100 s), 45 s, w4 (50 s), 45 s.
    @test [e.data.bin for e in em] == [1, 2, 3, 4]
    @test [e.time for e in em] ≈ [1345, 1440, 1585, 1680]
    @test all(e -> e.data.kg == 50 && e.data.fill == 0.5 && !e.data.partial, em)
    un = wevents(log, :truck_unload)          # unload at the depot link: 300 s
    @test length(un) == 1 && un[1].time == 1980 && un[1].data.kg == 200
    tin = wevents(log, :truck_in)
    @test length(tin) == 1 && tin[1].time == 1980 && tin[1].data.seconds == 780
    @test only(wevents(log, :shift_end)).data.late == false
    s = waste_summary(stats, 6000)
    @test s.truck_km ≈ 3.0                     # w1 + w2 + w3 + w4
    @test s.truck_hours ≈ 780 / 3600
    @test s.bins_serviced == 4 && s.mean_fill_at_service ≈ 0.5
    @test s.kg_delivered == 200 && s.co2_kg ≈ 3.0 * 1.3
    @test sys.trucks[1].doing == :parked && vehicle_state(sim, sys.trucks[1].vehicle) == :parked
    ps = parish_summary(stats, 6000)
    @test [p.parish for p in ps] == ["even", "odd"] && all(p -> p.services == 2 && p.kg_collected == 100, ps)
end

@testset "truck capacity: unload when full and resume" begin
    net, sys, sim, log, stats = ring_system(; capacity_kg = 120.0, unload = "w2", unload_s = 100.0)
    loads = Float64[]
    load = Ref(0.0)
    subscribe!(sim.bus, e -> if e isa ControllerEvent
        e.kind === :bin_emptied && (load[] += e.data.kg; push!(loads, load[]))
        e.kind === :truck_unload && (load[] = 0.0)
    end)
    run!(sim; until = 8000)
    em = wevents(log, :bin_emptied)
    @test [e.data.bin for e in em] == [1, 2, 3, 3, 4]
    @test [e.data.kg for e in em] ≈ [50, 50, 20, 30, 50]
    @test [e.data.partial for e in em] == [false, false, true, false, false]
    @test maximum(loads) <= 120 + 1e-9
    @test length(wevents(log, :truck_full)) == 1
    un = wevents(log, :truck_unload)
    @test [e.data.kg for e in un] ≈ [120, 80]
    # Full after b3 at 1585: w4, w1, w2 to unload (200 s), 100 s there, back to w3 (100 s), 45 s.
    @test un[1].time == 1585 + 200 + 100
    @test em[4].time == 1885 + 100 + 45
    @test sys.bins[3].fill == 0 && sys.delivered ≈ 200
end

@testset "mass balance at every sample" begin
    net = grid_network(3, 3; spacing_m = 300)
    pop = Population()
    rng = StableRNG(7)
    nl = num_links(net)
    for k in 1:40
        h, w = rand(rng, 1:nl), rand(rng, 1:nl)
        dep = 6 * 3600 + 3 * 3600 * rand(rng)
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, h; end_time = dep), Leg(:walk; travel_time = 600.0),
                                               Activity(:work, w; end_time = dep + 8 * 3600), Leg(:walk; travel_time = 600.0),
                                               Activity(:home, h)])])
    end
    gen = PresenceGeneration(net, pop; rate = 0.0, scale = 25.0)
    calibrate!(gen, 40 * 25 * 1.2; person_seconds = Dict(:home => 40 * 15 * 3600.0, :work => 40 * 8 * 3600.0))
    bins = [Bin("b$i", l; capacity_kg = 30.0, fill = 2.0 * (i % 5), sensor = BinSensor(; period = 300.0, offset = 7.0 * i))
            for (i, l) in enumerate(1:3:nl)]
    trucks = [Truck("t$i"; depot = 1, unload = nl, capacity_kg = 150.0, unload_s = 120.0,
                    shifts = [(8 * 3600.0, 12 * 3600.0), (20 * 3600.0, 23 * 3600.0)]) for i in 1:2]
    sys = WasteSystem(net, bins, trucks; generation = gen, strategy = ThresholdDispatch(; threshold = 0.5),
                      rng = StableRNG(3))
    sim = QSim(net, pop)
    add_waste_system!(sim, sys)
    stats = subscribe!(sim.bus, WasteStats(sys))
    run!(sim; until = 30 * 3600)
    @test length(stats.series) == 30 * 4             # samples at 0, 900, …, up to the last tick before 30 h
    @test all(stats.series) do r
        isapprox(r.initial + r.generated, r.in_bins + r.overflowed + r.in_trucks + r.delivered; atol = 1e-6)
    end
    s = waste_summary(stats, 30 * 3600)
    @test s.kg_delivered > 0 && s.overflow_kg > 0 && s.bins_serviced > 0   # every stock is exercised
    @test s.kg_collected ≈ s.kg_delivered + s.kg_in_trucks
    @test sum(p.kg_received for p in parish_summary(stats, 30 * 3600)) ≈ s.kg_generated
    @test stats.series[1].initial == sum(2.0 * (i % 5) for i in eachindex(bins)) > 0
end

@testset "presence-driven generation matches kg per capita" begin
    # 6 persons: home until 08:00, work 08:00–17:00, home after; legs take no time.
    net = waste_ring()
    pop = Population()
    for k in 1:6
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, 1; end_time = 8 * 3600.0), Leg(:walk; travel_time = 0.0),
                                               Activity(:work, 3; end_time = 17 * 3600.0), Leg(:walk; travel_time = 0.0),
                                               Activity(:home, 1)])])
    end
    gen = PresenceGeneration(net, pop; weights = Dict(:home => 1.0, :work => 0.3), scale = 10.0)
    ps = Dict(:home => 6 * 15 * 3600.0, :work => 6 * 9 * 3600.0)
    kg_day = 60 * 1.2                          # 60 real residents at 1.2 kg/day
    calibrate!(gen, kg_day; person_seconds = ps)
    @test gen.rate ≈ 72 / (10 * (6 * 15 * 3600 + 0.3 * 6 * 9 * 3600))
    bins = [Bin("home", 1; capacity_kg = 1e6, sensor = quiet_sensor()), Bin("work", 3; capacity_kg = 1e6, sensor = quiet_sensor())]
    sys = WasteSystem(net, bins, Truck[]; generation = gen, k_nearest = 1)
    sim = QSim(net, pop)
    add_waste_system!(sim, sys)
    run!(sim; until = 86400)
    sys_t = DyadAgents._advance!(sys, 86400.0)
    @test gen.ps_type[:home] ≈ ps[:home] && gen.ps_type[:work] ≈ ps[:work]
    @test sys.generated ≈ kg_day
    @test bins[1].fill ≈ kg_day * 90 / (90 + 0.3 * 54)
    @test bins[2].fill ≈ kg_day * 0.3 * 54 / (90 + 0.3 * 54)
end

@testset "time-profile generation" begin
    @test profile_kg(1000, 1.42766, 0, 86400) ≈ 1427.66
    @test profile_kg(1000, 1.42766, 3600, 3600 + 86400) ≈ 1427.66
    # Peak hour at 20:00 carries (1 + a) / (1 - a) = 3 times the trough hour at 08:00 (to first order).
    hi = profile_kg(1, 1, 20 * 3600 - 60, 20 * 3600 + 60)
    lo = profile_kg(1, 1, 8 * 3600 - 60, 8 * 3600 + 60)
    @test hi / lo ≈ 3 rtol = 1e-3
    g = ProfileGeneration(Int32[1, 2], [100.0, 300.0]; kg_per_capita_day = 1.5)
    got = Dict{Int32,Float64}()
    for t in 900:900:86400
        generate!((l, kg) -> (got[l] = get(got, l, 0.0) + kg), g, t)
    end
    @test got[1] ≈ 150 && got[2] ≈ 450
end

@testset "routing heuristics" begin
    # A crossing in the unit square: 1 → 3 → 2 → 4 → 1 crosses itself; 2-opt gives the perimeter.
    pts = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    D = [hypot(a[1] - b[1], a[2] - b[2]) for a in pts, b in pts]
    seq = [1, 3, 2, 4, 1]
    @test path_cost(D, seq) ≈ 2 + 2sqrt(2)
    two_opt!(seq, D)
    @test path_cost(D, seq) ≈ 4
    @test seq[1] == 1 && seq[end] == 1 && sort(seq[2:4]) == [2, 3, 4]

    rng = StableRNG(11)
    n = 41
    xy = [(100 * rand(rng), 100 * rand(rng)) for _ in 1:n]
    xy[1] = (50.0, 50.0)
    D = [hypot(a[1] - b[1], a[2] - b[2]) for a in xy, b in xy]
    dem = [0.0; Float64.(rand(rng, 1:10, n - 1))]
    cap = 40.0
    routes = savings_routes(D, dem, cap; start = 1)
    @test sort(reduce(vcat, routes)) == 2:n
    @test all(r -> sum(dem[r]) <= cap, routes)
    cost(rs) = sum(path_cost(D, [1; r; 1]) for r in rs)
    for r in routes
        s = [1; r; 1]
        two_opt!(s, D)
        r .= s[2:end-1]
    end
    # Baseline: nearest neighbour, back to the depot when the next bin does not fit.
    left = collect(2:n)
    nn = Vector{Int}[]
    while !isempty(left)
        cur, load, r = 1, 0.0, Int[]
        while true
            fits = [i for i in left if load + dem[i] <= cap]
            isempty(fits) && break
            nxt = fits[argmin([D[cur, i] for i in fits])]
            push!(r, nxt)
            load += dem[nxt]
            cur = nxt
            deleteat!(left, findfirst(==(nxt), left))
        end
        push!(nn, r)
    end
    @test cost(routes) <= cost(nn)
    @test cost(routes) < 0.9 * cost(nn)
    # An order that visits every point once.
    @test sort(nearest_neighbour_tour(D, 1, 2:n)) == 2:n
    # Savings respects a cost limit per route.
    lim = savings_routes(D, dem, cap; start = 1, max_cost = 150.0)
    @test all(r -> path_cost(D, [1; r; 1]) <= 150 + 1e-9 || length(r) == 1, lim)

    net = waste_ring()
    M = travel_matrix(Router(net), Int32[1, 2, 3, 4], 0.0)
    @test M[4, 1] ≈ 100 && M[1, 2] ≈ 50 && M[1, 4] ≈ 50 + 100 + 50 && M[2, 1] ≈ 100 + 50 + 100 && M[3, 3] == 0
end

@testset "ThresholdDispatch: only bins above the threshold" begin
    fills = [90.0, 20.0, 80.0, 10.0]
    net, sys, sim, log, stats = ring_system(; fills, strategy = ThresholdDispatch(; threshold = 0.5, lookahead = 0.0))
    run!(sim; until = 8000)
    em = wevents(log, :bin_emptied)
    @test sort([e.data.bin for e in em]) == [1, 3]
    @test all(e -> e.data.fill >= 0.5, em)
    @test all(e -> e.time >= 1200, em)
    @test sys.bins[2].fill == 20 && sys.bins[4].fill == 10
    @test only(wevents(log, :truck_unload)).data.kg ≈ 170
end

@testset "ThresholdDispatch: a forecast crossing is collected before overflow" begin
    # Bin 2 receives 100 kg per 3 h at a constant rate and starts empty; the others get nothing.
    rate_pop = 100 / (3 * 3600) * 86400       # residents at 1 kg/day
    gen(net) = ProfileGeneration(Int32[2], [rate_pop]; kg_per_capita_day = 1.0, amplitude = 0.0)
    sensors = [BinSensor(; period = 300.0, noise = 0.0, step = 0.01, min_window = 1200.0) for _ in 1:4]
    net, sys, sim, log, stats = ring_system(; fills = zeros(4), generation = gen, sensors,
                                            strategy = ThresholdDispatch(; threshold = 0.8, lookahead = 3600.0),
                                            shifts = [(0.0, 86400.0)])
    run!(sim; until = 4 * 3600)
    em = wevents(log, :bin_emptied)
    @test !isempty(em) && all(e -> e.data.bin == 2, em)
    first_service = em[1]
    @test first_service.time < 3 * 3600                     # it would overflow at 3 h
    @test first_service.data.fill < 0.8                     # collected on the forecast, not the level
    @test isempty(wevents(log, :bin_overflow_start))
end

@testset "shift windows" begin
    # Shift 1200–1900, too short for the round. Before b3 (at 1440) the truck would need
    # 100 + 45 to serve it, 50 to the depot link and 300 to unload: 1935 > 1900, so it
    # stops after b1, b2 and unloads at 1440 + 150 + 300 = 1890.
    net, sys, sim, log, stats = ring_system(; shifts = [(1200.0, 1900.0)])
    run!(sim; until = 30 * 3600)
    em = wevents(log, :bin_emptied)
    @test [e.data.bin for e in em] == [1, 2, 1, 2]
    @test [e.time for e in em] == [1345, 1440, 1345 + 86400, 1440 + 86400]
    @test [e.time for e in wevents(log, :shift_start)] == [1200, 1200 + 86400]
    # Day 2: b1 and b2 are empty, so the truck drives straight home from w2 (150 s).
    @test [e.time for e in wevents(log, :truck_in)] == [1890, 1590 + 86400]
    @test [e.data.bins_left for e in wevents(log, :round_cut)] == [2, 2]
    @test all(e -> !e.data.late, wevents(log, :shift_end))
    @test all(e -> any(d -> 1200 + d <= e.time <= 1900 + d, (0, 86400)), em)
    @test sys.trucks[1].doing == :parked && vehicle_state(sim, sys.trucks[1].vehicle) == :parked
    # Night shift over midnight.
    tr = Truck("n"; depot = 1, unload = 1)
    @test DyadAgents._next_shift_start(tr, 0.0) == 21 * 3600
    @test DyadAgents._shift_end_for(tr, 21 * 3600.0) == 29 * 3600
    @test DyadAgents._next_shift_start(tr, 21 * 3600.0 + 1) == 86400 + 21 * 3600
end

# 12 bins on a 4×3 grid; two fill fast (≈60 %/day), the rest slowly (≈12 %/day).
function hetero_run(strategy; days = 3, seed = 1)
    net = grid_network(4, 3; spacing_m = 400)
    links = Int32[l.id for l in net.links if l.from < l.to][1:12]
    pops = [i in (3, 8) ? 60.0 : 12.0 for i in 1:12]
    gen = ProfileGeneration(links, pops; kg_per_capita_day = 1.0)
    bins = [Bin("b$i", l; capacity_kg = 100.0, fill = 0.3 * pops[i],
                sensor = BinSensor(; period = 900.0, noise = 0.02, step = 0.05, offset = 60.0 * i))
            for (i, l) in enumerate(links)]
    trucks = [Truck("t"; depot = links[1], unload = links[end], capacity_kg = 2000.0, service_s = 40.0, unload_s = 600.0)]
    sys = WasteSystem(net, bins, trucks; generation = gen, strategy, k_nearest = 1, rng = StableRNG(seed))
    sim = QSim(net, Population())
    add_waste_system!(sim, sys)
    log = subscribe!(sim.bus, EventLog())
    stats = subscribe!(sim.bus, WasteStats(sys))
    run!(sim; until = days * 86400 + 6 * 3600)
    return waste_summary(stats, days * 86400 + 6 * 3600), log, sys
end

@testset "smart beats fixed on heterogeneous fill" begin
    fixed, _, _ = hetero_run(FixedRounds())
    smart, slog, ssys = hetero_run(ThresholdDispatch(; threshold = 0.5, lookahead = 3600.0))
    pred, _, _ = hetero_run(PredictiveDispatch())
    @test fixed.bins_serviced == 3 * 12
    @test fixed.overflow_bin_hours == 0
    @test smart.overflow_bin_hours == 0 && pred.overflow_bin_hours == 0
    @test smart.truck_km < 0.7 * fixed.truck_km
    @test pred.truck_km < fixed.truck_km
    @test smart.mean_fill_at_service > 2 * fixed.mean_fill_at_service
    # The fast bins are the ones collected.
    served = Set(e.data.bin for e in wevents(slog, :bin_emptied))
    @test 3 in served && 8 in served
end

@testset "determinism with seed" begin
    a, la, sa = hetero_run(ThresholdDispatch(; threshold = 0.5); days = 2, seed = 5)
    b, lb, sb = hetero_run(ThresholdDispatch(; threshold = 0.5); days = 2, seed = 5)
    @test a == b
    same = la.events == lb.events
    @test same
    @test [x.sensor.rate for x in sa.bins] == [x.sensor.rate for x in sb.bins]
    c, lc, sc = hetero_run(ThresholdDispatch(; threshold = 0.5); days = 2, seed = 6)
    @test [x.sensor.rate for x in sc.bins] != [x.sensor.rate for x in sa.bins]   # the seed drives sensor noise
end

@testset "sensors" begin
    b = Bin("s", 1; capacity_kg = 100.0, fill = 42.0,
            sensor = BinSensor(; period = 600.0, noise = 0.0, step = 0.05, min_window = 1200.0))
    rng = StableRNG(1)
    DyadAgents._sensor_report!(b, 0.0, rng)
    @test bin_reading(b) == (0.4, 0.0)                    # 0.42 rounds down to 0.40
    b.fill = 62.0
    DyadAgents._sensor_report!(b, 1800.0, rng)
    @test bin_reading(b)[1] ≈ 0.6
    @test b.sensor.rate ≈ 0.2 / 1800
    @test forecast_fill(b, 3600.0) ≈ 0.8
    b.sensor.fail_rate = 1.0                               # fails at once
    DyadAgents._sensor_report!(b, 2400.0, rng)
    @test b.sensor.failed && bin_reading(b)[2] == 1800.0
    @test_throws ArgumentError Bin("x", 1; fraction = :plutonium)
    @test_throws ArgumentError Bin("x", 1; capacity_kg = 10.0, fill = 11.0)
end

@testset "plant closed: trucks are refused and retry" begin
    net, sys, sim, log, stats = ring_system()
    sys.unload_open[] = false
    run!(sim; until = 2000)
    # The round ends at w4 (the unload link) at 1680; the plant refuses the 200 kg.
    ref = wevents(log, :unload_refused)
    @test length(ref) == 1 && ref[1].time == 1680 && ref[1].data.kg == 200
    @test isempty(wevents(log, :truck_unload))
    sys.unload_open[] = true
    run!(sim; until = 6000)
    # Retry after the 600 s wait at 2280, then 300 s unloading.
    un = wevents(log, :truck_unload)
    @test length(un) == 1 && un[1].time == 2280 + 300 && un[1].data.kg == 200
    @test length(wevents(log, :unload_refused)) == 1 && sys.delivered == 200
end
