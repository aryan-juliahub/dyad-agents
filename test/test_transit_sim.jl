using DyadAgents, Test, StableRNGs, Random

# A rail line S1 (x = 0) — S2 (x = 5 km) — S3 (x = 10 km), 20 m/s, so each
# 5 km leg takes 250 s. Short stub links before S1 and after S3 let runs
# start in both directions and turn around.
function tsim_line(; headway = 600.0, first = 21600.0, last = 32400.0, offsets = ([0, 250, 510], [0, 260, 510]),
                   reverse = false)
    net = Network(; name = "line")
    for (n, x) in (("r0", -100), ("r1", 0), ("r2", 5000), ("r3", 10000), ("r4", 10100))
        add_node!(net, n, x, 0)
    end
    for (a, b) in (("r0", "r1"), ("r1", "r2"), ("r2", "r3"), ("r3", "r4"))
        L = abs(net.nodes[node_id(net, a)].x - net.nodes[node_id(net, b)].x)
        add_link!(net, "$a>$b", a, b; length_m = L, freespeed_mps = 20, capacity_vph = 3600, modes = (:rail,))
        add_link!(net, "$b>$a", b, a; length_m = L, freespeed_mps = 20, capacity_vph = 3600, modes = (:rail,))
    end
    l(n) = link_id(net, n)
    s = TransitSchedule()
    for (i, x) in enumerate((0, 5000, 10000))
        add_stop!(s, "S$i", x, 0; node = node_id(net, "r$i"))
    end
    add_line!(s, "M"; mode = :rail)
    deps = [Departure(t, "f$i", "f$i") for (i, t) in enumerate(first:headway:last)]
    add_route!(s, "M", "fwd"; stops = [1, 2, 3], links = [l("r0>r1"), l("r1>r2"), l("r2>r3")], stop_index = [1, 2, 3],
               arrival_offsets = offsets[1], departure_offsets = offsets[2], departures = deps)
    if reverse
        rdeps = [Departure(t + headway / 2, "b$i", "b$i") for (i, t) in enumerate(first:headway:last)]
        add_route!(s, "M", "bwd"; stops = [3, 2, 1], links = [l("r4>r3"), l("r3>r2"), l("r2>r1")],
                   stop_index = [1, 2, 3], arrival_offsets = offsets[1], departure_offsets = offsets[2],
                   departures = rdeps)
    end
    return net, s
end

# One person per (departure time, origin xy, destination xy), with a single :pt leg.
function tsim_pop(net, trips; l = 1)
    pop = Population()
    for (i, (t, (x1, y1), (x2, y2))) in enumerate(trips)
        add_person!(pop, "p$i"; plans = [Plan([Activity(:home, l; x = x1, y = y1, end_time = t), Leg(:pt),
                                               Activity(:work, l; x = x2, y = y2)])])
    end
    return pop
end

tsim_kind(log, k) = [e for e in log.events if e isa ControllerEvent && e.kind === k]

function tsim_run(net, sched, pop; until = 40000.0, rng = StableRNG(1), config = TransitConfig(blocking = false),
                  router_config = TransitRouterConfig(), simconfig = SimConfig(network_modes = Symbol[]))
    sim = QSim(net, pop; config = simconfig, rng)
    log = subscribe!(sim.bus, EventLog())
    stats = subscribe!(sim.bus, TransitStats(sched))
    eng = TransitEngine(sim, sched; config, router_config)
    run!(sim; until)
    return sim, eng, log, stats
end

# Earliest arrival by repeated relaxation over whole runs, with the same
# walking rules as the router: one footpath (or stay) after each ride.
function brute_force_arrival(s, cfg, p1, p2, t0)
    walk(d) = d * cfg.beeline_factor / cfg.walk_speed
    dist(st, p) = hypot(st.x - p[1], st.y - p[2])
    ready = [dist(st, p1) <= cfg.access_radius ? t0 + walk(dist(st, p1)) : Inf for st in s.stops]
    best = t0 + walk(hypot(p2[1] - p1[1], p2[2] - p1[2]))
    changed = true
    while changed
        changed = false
        for r in s.routes, d in r.departures, i in 1:length(r.stops)-1
            ready[r.stops[i]] <= d.time + r.departure_offsets[i] || continue
            for j in i+1:length(r.stops)
                a = d.time + r.arrival_offsets[j]
                sj = s.stops[r.stops[j]]
                dist(sj, p2) <= cfg.access_radius && (best = min(best, a + walk(dist(sj, p2))))
                for o in s.stops
                    dt = o.id == sj.id ? cfg.min_transfer :
                         hypot(o.x - sj.x, o.y - sj.y) <= cfg.transfer_radius ?
                         max(cfg.min_transfer, walk(hypot(o.x - sj.x, o.y - sj.y))) : Inf
                    if a + dt < ready[o.id]
                        ready[o.id] = a + dt
                        changed = true
                    end
                end
            end
        end
    end
    return best
end

@testset "transit simulation" begin
    @testset "mean wait under uniform arrivals is about half the headway" begin
        H = 600.0
        net, sched = tsim_line(; headway = H)
        # Passengers reach S2 every 6 s for two hours, bound for S3.
        times = [22200.0 + 3 + 6 * (i - 1) for i in 1:1200]
        pop = tsim_pop(net, [(t, (5000.0, 0.0), (10000.0, 0.0)) for t in times])
        cfg = TransitConfig(blocking = false, t_board = 0.0, t_alight = 0.0, min_dwell = 10.0)
        sim, eng, log, stats = tsim_run(net, sched, pop; config = cfg)
        @test boardings(stats) == 1200
        @test passenger_counts(eng).arrived == 1200
        # Vehicles reach S2 at a = 21600 + 600n + 250 and keep the doors open
        # 10 s; anyone arriving meanwhile boards at once.
        arrivals = [21600.0 + 600n + 250 for n in 0:18]
        expected = map(times) do t
            a = arrivals[findfirst(a -> t <= a + 10, arrivals)]
            max(a - t, 0.0)
        end
        @test mean_wait(stats) ≈ sum(expected) / length(expected)
        @test abs(mean_wait(stats) - H / 2) <= 0.05 * H / 2
        @test boardings(stats; stop = 2) == 1200
        @test alightings(stats; stop = 3) == 1200
        @test passenger_km(stats) ≈ 1200 * 5.0
        @test load_profile(stats, 1)[1] == 0 && load_profile(stats, 1)[3] == 0
        @test load_profile(stats, 1)[2] * trips_served(stats; route = 1) ≈ 1200
    end

    @testset "capacity: denied boarding, FIFO, dwell formula" begin
        net, sched = tsim_line()
        # 120 passengers reach S2 when the first vehicle does (21850).
        pop = tsim_pop(net, [(21850.0, (5000.0, 0.0), (10000.0, 0.0)) for _ in 1:120])
        rail = VehicleType(:rail; capacity = 50, pce = 1.0)
        cfg = TransitConfig(blocking = false, vehicle_types = Dict(:rail => rail))
        sim, eng, log, stats = tsim_run(net, sched, pop; config = cfg)
        board = tsim_kind(log, :pt_board)
        vs = unique(e.vehicle for e in board)
        @test [count(e -> e.vehicle == v, board) for v in vs] == [50, 50, 20]
        denied = tsim_kind(log, :denied_boarding)
        @test [count(e -> e.vehicle == v, denied) for v in vs] == [70, 20, 0]
        @test denied_boardings(stats) == 90 == denied_boardings(stats; stop = 2)
        @test [e.data.person for e in board] == 1:120                       # FIFO
        @test board[end].data.wait == 1200.0
        @test maximum(e.data.wait for e in board) == 1200.0
        # Dwell = max(min_dwell, boardings·t_board + alightings·t_alight):
        # 50 boarding at S2 take 100 s, 50 alighting at S3 take 75 s.
        stops = [(e.time, e isa VehicleArrivesStop) for e in log.events
                 if (e isa VehicleArrivesStop || e isa VehicleDepartsStop) && e.vehicle == vs[1]]
        @test stops == [(21540.0, true), (21600.0, false), (21850.0, true), (21950.0, false),
                        (22200.0, true), (22275.0, false)]
        v3 = [e.time for e in log.events if e isa VehicleDepartsStop && e.vehicle == vs[3]]
        @test v3 == [22800.0, 23050.0 + 40, 23300.0 + 40 + 30]  # 20 board (40 s), 20 alight (30 s)
    end

    @testset "departure load counts passengers who board during the stop" begin
        # One run: at S1 21540–21600 (start_lead 60), at S2 21850–21865
        # (min_dwell 15 outlasts the scheduled 21600 + 260).
        net, sched = tsim_line(; first = 21600.0, last = 21600.0)
        S1, S2, S3 = (0.0, 0.0), (5000.0, 0.0), (10000.0, 0.0)
        trips = [fill((21500.0, S1, S3), 3); fill((21570.0, S1, S3), 4); fill((21855.0, S2, S3), 2)]
        sim, eng, log, stats = tsim_run(net, sched, tsim_pop(net, trips))
        at = Dict(e.data.pos => e for e in tsim_kind(log, :vehicle_at_stop))
        leaves = Dict(e.data.pos => e for e in tsim_kind(log, :vehicle_leaves_stop))
        @test (at[1].time, at[1].data.boarded, at[1].data.load) == (21540.0, 3, 3)
        @test (leaves[1].time, leaves[1].data.boarded, leaves[1].data.load) == (21600.0, 7, 7)
        @test (at[2].data.boarded, at[2].data.load) == (0, 7)
        @test (leaves[2].time, leaves[2].data.boarded, leaves[2].data.load) == (21865.0, 2, 9)
        @test sort(collect(keys(leaves))) == [1, 2]
        @test load_profile(stats, 1) == [7.0, 9.0, 0.0]
    end

    @testset "schedule holding" begin
        # Scheduled 400 s to S2 but 250 s to drive: the vehicle is 150 s early.
        offs = ([0, 400, 660], [0, 410, 660])
        for (hold, dep) in ((true, 21600.0 + 410), (false, 21600.0 + 250 + 15))
            net, sched = tsim_line(; first = 21600.0, last = 21600.0, offsets = offs)
            sim, eng, log, stats = tsim_run(net, sched, Population();
                                            config = TransitConfig(blocking = false, hold_early = hold))
            at = only(e for e in tsim_kind(log, :vehicle_at_stop) if e.data.pos == 2)
            @test at.time == 21850.0 && at.data.delay == -150.0
            departs = [e.time for e in log.events if e isa VehicleDepartsStop]
            @test departs[2] == dep
        end
    end

    @testset "passengers are conserved; same seed, same events" begin
        net, sched = tsim_line(; reverse = true)
        rng = StableRNG(7)
        xs = (0.0, 5000.0, 10000.0)
        trips = map(1:300) do _
            i, j = randperm(rng, 3)[1:2]
            (21600.0 + 3 * 3600 * rand(rng), (xs[i] + 300 * rand(rng), 300 * rand(rng)), (xs[j] - 300 * rand(rng), 0.0))
        end
        pop = tsim_pop(net, trips)
        runlog(seed) = begin
            sim = QSim(net, pop; config = SimConfig(network_modes = Symbol[]), rng = StableRNG(seed))
            log = subscribe!(sim.bus, EventLog())
            tc = subscribe!(sim.bus, TripCounter())
            eng = TransitEngine(sim, sched)
            ok = true
            while sim_time(sim) < 36000
                step!(sim, 60)
                walking = length(eng.walks)
                waiting = sum(length, eng.waiting)
                riding = sum(length(v.onboard) for v in values(eng.vehicles))
                ok &= walking + waiting + riding + arrived(tc, :pt) + (300 - departed(tc, :pt)) == 300
                c = passenger_counts(eng)
                ok &= (c.walking, c.waiting, c.riding, c.arrived) == (walking, waiting, riding, arrived(tc, :pt))
            end
            ok, log, tc
        end
        ok, log1, tc = runlog(3)
        @test ok
        @test arrived(tc, :pt) == 300
        @test length(tsim_kind(log1, :pt_board)) > 250
        ok2, log2, _ = runlog(3)
        @test ok2
        @test string.(log1.events) == string.(log2.events)
    end

    @testset "connection scan matches brute force" begin
        rng = StableRNG(11)
        for trial in 1:30
            s = TransitSchedule()
            for i in 1:8
                add_stop!(s, "s$i", 3000 * rand(rng), 3000 * rand(rng))
            end
            for li in 1:6
                add_line!(s, "L$li"; mode = :bus)
                n = rand(rng, 3:5)
                stops = randperm(rng, 8)[1:n]
                arr = cumsum([0; rand(rng, 60:400, n - 1)])
                dep = arr .+ [0; rand(rng, 0:30, n - 2); 0]
                arr[1] = 0
                deps = [Departure(t, "", "") for t in sort(rand(rng, 0:7200, rand(rng, 2:12)))]
                add_route!(s, "L$li", "r$li"; stops, links = 1:n, stop_index = 1:n, arrival_offsets = arr,
                           departure_offsets = dep, departures = deps)
            end
            cfg = TransitRouterConfig(access_radius = 900.0, transfer_radius = 500.0, min_transfer = 90.0)
            r = TransitRouter(s; config = cfg)
            for q in 1:15
                p1 = (3000 * rand(rng), 3000 * rand(rng))
                p2 = (3000 * rand(rng), 3000 * rand(rng))
                t0 = 3600 * rand(rng)
                route = pt_route(r, p1, p2, t0)
                @test planned_arrival(route) ≈ brute_force_arrival(s, cfg, p1, p2, t0)
                segs = route.segments
                @test segs[1].departure == t0
                @test all(segs[i].arrival <= segs[i+1].departure + 1e-9 for i in 1:length(segs)-1)
            end
        end
    end

    @testset "transfer respects the minimum transfer time" begin
        # Line 1: A (x = 0) -> B (5 km). Line 2: B2, 20 m east of B -> C (9.9 km).
        net = Network(; name = "two lines")
        for (n, x) in (("a0", -100), ("a", 0), ("b", 5000), ("b20", 4920), ("b2", 5020), ("c", 9920))
            add_node!(net, n, x, 0)
        end
        for (n, a, b, L) in (("a0>a", "a0", "a", 100), ("a>b", "a", "b", 5000), ("b20>b2", "b20", "b2", 100),
                             ("b2>c", "b2", "c", 4900))
            add_link!(net, n, a, b; length_m = L, freespeed_mps = 20, capacity_vph = 3600, modes = (:rail,))
        end
        s = TransitSchedule()
        for (n, x, node) in (("A", 0, "a"), ("B", 5000, "b"), ("B2", 5020, "b2"), ("C", 9920, "c"))
            add_stop!(s, n, x, 0; node = node_id(net, node))
        end
        add_line!(s, "L1"; mode = :rail)
        add_line!(s, "L2"; mode = :rail)
        add_route!(s, "L1", "l1"; stops = [1, 2], links = link_id.(Ref(net), ["a0>a", "a>b"]), stop_index = [1, 2],
                   arrival_offsets = [0, 250], departures = [Departure(21600.0, "x", "x")])
        add_route!(s, "L2", "l2"; stops = [3, 4], links = link_id.(Ref(net), ["b20>b2", "b2>c"]), stop_index = [1, 2],
                   arrival_offsets = [0, 245], departures = [Departure(21910.0, "y", "y"), Departure(22150.0, "z", "z")])
        pop = tsim_pop(net, [(21590.0, (0.0, 0.0), (9920.0, 0.0))])
        # Arrive at B at 21850; the walk to B2 takes 19.4 s, so the 21910 run
        # is reachable with a 30 s minimum transfer but not with 120 s.
        for (mt, dep2, arrive) in ((120.0, 22150.0, 22395.0), (30.0, 21910.0, 22155.0))
            rc = TransitRouterConfig(min_transfer = mt)
            plan = pt_route(TransitRouter(s; config = rc), (0.0, 0.0), (9920.0, 0.0), 21590.0)
            rides = [g for g in plan.segments if g.mode === :ride]
            @test [(g.route, g.departure) for g in rides] == [(1, 21600.0), (2, dep2)]
            @test planned_arrival(plan) == arrive
            transfer = plan.segments[findfirst(g -> g.mode === :ride, plan.segments)+1]
            @test transfer.mode === :walk && transfer.arrival - transfer.departure ≈ max(mt, 20 * 1.3 / 1.34)
            sim, eng, log, stats = tsim_run(net, s, pop; router_config = rc)
            b2 = only(e for e in tsim_kind(log, :pt_board) if e.data.line == 2)
            @test b2.time >= 21850 + mt
            @test [e.time for e in log.events if e isa PersonArrival] == [arrive]
        end
    end

    @testset "bus is delayed by congestion, rail is not" begin
        net = Network(; name = "corridor")
        for (n, x, y) in (("n0", -100, 0), ("n1", 0, 0), ("n2", 1000, 0), ("n3", 2000, 0),
                          ("m0", -100, 500), ("m1", 0, 500), ("m2", 1000, 500), ("m3", 2000, 500))
            add_node!(net, n, x, y)
        end
        # Departures from n0>n1 drain at 360 veh/h: 200 cars queue for 2000 s.
        add_link!(net, "n0>n1", "n0", "n1"; length_m = 100, freespeed_mps = 10, capacity_vph = 360, modes = (:car, :bus))
        add_link!(net, "n1>n2", "n1", "n2"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600, modes = (:car, :bus))
        add_link!(net, "n2>n3", "n2", "n3"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600, modes = (:car, :bus))
        for (a, b, L) in (("m0", "m1", 100), ("m1", "m2", 1000), ("m2", "m3", 1000))
            add_link!(net, "$a>$b", a, b; length_m = L, freespeed_mps = 10, capacity_vph = 360, modes = (:rail,))
        end
        L(n) = link_id(net, n)
        s = TransitSchedule()
        add_stop!(s, "B1", 0, 0; node = node_id(net, "n1"))
        add_stop!(s, "B2", 2000, 0; node = node_id(net, "n3"))
        add_stop!(s, "R1", 0, 500; node = node_id(net, "m1"))
        add_stop!(s, "R2", 2000, 500; node = node_id(net, "m3"))
        add_line!(s, "bus"; mode = :bus)
        add_line!(s, "rail"; mode = :rail)
        add_route!(s, "bus", "b"; stops = [1, 2], links = L.(["n0>n1", "n1>n2", "n2>n3"]), stop_index = [1, 3],
                   arrival_offsets = [0, 200], departures = [Departure(21600.0, "b", "b")])
        add_route!(s, "rail", "r"; stops = [3, 4], links = L.(["m0>m1", "m1>m2", "m2>m3"]), stop_index = [1, 3],
                   arrival_offsets = [0, 200], departures = [Departure(21600.0, "r", "r")])
        pop = Population()
        for i in 1:200
            add_person!(pop, "car$i"; plans = [Plan([Activity(:home, L("n0>n1"); end_time = 21000.0 + i),
                                                     Leg(:car; route = L.(["n0>n1", "n1>n2", "n2>n3"])),
                                                     Activity(:work, L("n2>n3"))])])
        end
        sim, eng, log, stats = tsim_run(net, s, pop; simconfig = SimConfig(stuck_time = Inf))
        delay(line) = only(e.data.delay for e in tsim_kind(log, :vehicle_at_stop) if e.data.line == line && e.data.pos == 2)
        @test delay(2) == 0.0
        @test delay(1) > 1000.0
    end

    @testset "blocking chains runs into vehicles" begin
        net, sched = tsim_line(; headway = 1800.0, first = 21600.0, last = 28800.0, reverse = true)
        sim, eng, log, stats = tsim_run(net, sched, Population(); config = TransitConfig())
        @test length(transit_vehicles(eng)) == 1
        @test trips_served(stats) == 10
        @test vehicle_trips(eng, only(transit_vehicles(eng))) == [(r, d) for d in 1:5 for r in (1, 2)]
        sim, eng, log, stats = tsim_run(net, sched, Population(); config = TransitConfig(blocking = false))
        @test length(transit_vehicles(eng)) == 10
        @test trips_served(stats) == 10
    end

    @testset "departure hook" begin
        net, sched = tsim_line()
        pop = tsim_pop(net, [(21000.0, (0.0, 0.0), (100.0, 0.0))])
        sim = QSim(net, pop; config = SimConfig(network_modes = Symbol[]))
        @test_throws ArgumentError set_departure_handler!(QSim(net, pop), :car, nothing)
        # Without a handler a :pt leg is teleported: 130 m at 6.94 m/s.
        run!(sim; until = 22000)
        @test agent_state(sim, 1) == DONE
        # A short trip with a handler is walked: 100 m · 1.3 / 1.34 m/s.
        sim, eng, log, stats = tsim_run(net, sched, pop)
        @test [e.time for e in log.events if e isa PersonArrival] ≈ [21000 + ceil(100 * 1.3 / 1.34)]
        @test agent_state(sim, 1) == DONE
        @test_throws ArgumentError resume_plan!(sim, 1, 30000.0)
    end
end
