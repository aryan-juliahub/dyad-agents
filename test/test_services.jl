using DyadAgents: freeflow_time

# Grid links of 200 m at 10 m/s take exactly 20 s, so hand-computed times are exact.
svc_grid(nx = 5, ny = 5; capacity_vph = 1800) = grid_network(nx, ny; spacing_m = 200, freespeed_mps = 10, capacity_vph)
gl(net, a, b) = link_id(net, "$a>$b")

controller_events(log, kind) = [e for e in log.events if e isa ControllerEvent && e.kind === kind]

function brute_eta(net, from, to, t = 0.0)
    from == to && return 0.0
    r = shortest_path(net, from, to, t)
    isempty(r) ? Inf : route_travel_time(net, r, t)
end

@testset "services" begin

@testset "poisson_count" begin
    rng = StableRNG(11)
    for λ in (0.0, 3.7, 250.0)
        xs = [poisson_count(rng, λ) for _ in 1:4000]
        m = sum(xs) / length(xs)
        v = sum((xs .- m) .^ 2) / (length(xs) - 1)
        @test abs(m - λ) <= 4 * sqrt(max(λ, 1e-9) / length(xs)) + 1e-12
        λ > 0 && @test 0.85λ <= v <= 1.15λ
    end
end

@testset "ETA trees and travel time matrix" begin
    net = svc_grid()
    tree = ETATree(net)
    # From the end of 1_1>2_1 (node 2_1) to the end of 3_3>4_3: 2_1→3_1→3_2→3_3, then the link.
    eta_to!(tree, gl(net, "3_3", "4_3"), 0.0)
    @test eta(tree, gl(net, "1_1", "2_1")) == 80.0
    @test eta(tree, gl(net, "3_3", "4_3")) == 0.0
    eta_from!(tree, gl(net, "1_1", "2_1"), 0.0)
    @test eta(tree, gl(net, "3_3", "4_3")) == 80.0
    rng = StableRNG(3)
    links = rand(rng, 1:num_links(net), 12)
    M = travel_time_matrix(net, links, 0.0)
    @test all(M[i, j] == brute_eta(net, links[i], links[j]) for i in 1:12, j in 1:12)
    # Time-dependent costs are read at the query time.
    tt = TravelTimes(net; bin = 3600.0, nbins = 24)
    tt.times[9, :] .*= 2
    M8 = travel_time_matrix(net, links[1:4], 8 * 3600.0; travel_times = tt)
    @test M8 == 2 .* M[1:4, 1:4]
end

@testset "freight" begin
    @testset "VRPTW on a line: capacity, windows, beats naive order" begin
        xs = [30.0, -10.0, 20.0, -20.0, 10.0, -30.0]   # stop positions; depot at 0, 1 m/s
        pos = [0.0; xs]
        T = [abs(a - b) for a in pos, b in pos]
        n = length(xs)
        routes, un = solve_vrptw(T, ones(n), zeros(n), fill(Inf, n), zeros(n); capacity = 3, vehicles = 2)
        @test isempty(un)
        @test all(length(r) <= 3 for r in routes)
        @test sort(reduce(vcat, routes)) == 1:n
        # Optimum: one van per side, 60 s each. Input order filled 3 per van: 120 s each.
        @test sum(vrptw_route_time(T, r) for r in routes) == 120.0
        @test vrptw_route_time(T, [1, 2, 3]) + vrptw_route_time(T, [4, 5, 6]) == 240.0

        # Windows force 30 → 20 → 10: x=30 closes at 35, x=20 opens at 40, x=10 opens at 50.
        open = zeros(n); close = fill(Inf, n)
        close[1] = 35; open[3] = 40; open[5] = 50
        right = [1, 3, 5]
        routes, un = solve_vrptw(T[[1; right .+ 1], [1; right .+ 1]], ones(3), open[right], close[right], zeros(3);
                                 capacity = 10)
        @test routes == [[1, 2, 3]] && isempty(un)
        # A stop that cannot be reached in its window is left out.
        routes, un = solve_vrptw(T[1:2, 1:2], [1.0], [0.0], [20.0], [0.0]; capacity = 10)
        @test isempty(routes) && un == [1]
    end

    @testset "VRPTW on a grid: every route feasible when rechecked" begin
        net = svc_grid(8, 8)
        rng = StableRNG(5)
        depot = gl(net, "4_4", "5_4")
        n = 40
        stops = rand(rng, 1:num_links(net), n)
        kg = rand(rng, 5.0:5.0:50.0, n)
        open = [rand(rng) < 0.5 ? 7 * 3600.0 : 9 * 3600.0 for _ in 1:n]
        close = open .+ [rand(rng) < 0.5 ? 4 * 3600.0 : 9 * 3600.0 for _ in 1:n]
        service = fill(300.0, n)
        T = travel_time_matrix(net, [depot; stops], 0.0)
        cap = 200.0
        routes, un = solve_vrptw(T, kg, open, close, service; capacity = cap, depot_open = 6.5 * 3600,
                                 depot_close = 19 * 3600)
        @test isempty(un)
        @test sort(reduce(vcat, routes)) == 1:n
        for r in routes
            @test sum(kg[r]) <= cap
            t, prev = 6.5 * 3600, 1
            for s in r
                t = max(t + T[prev, s+1], open[s])
                @test t <= close[s]
                t += service[s]
                prev = s + 1
            end
            @test t + T[prev, 1] <= 19 * 3600
        end
        # Naive: stops in input order, a new van whenever capacity is full.
        naive, cur, load = Vector{Int}[], Int[], 0.0
        for s in 1:n
            if load + kg[s] > cap
                push!(naive, cur); cur, load = Int[], 0.0
            end
            push!(cur, s); load += kg[s]
        end
        push!(naive, cur)
        @test sum(vrptw_route_time(T, r) for r in routes) < 0.6 * sum(vrptw_route_time(T, r) for r in naive)
    end

    @testset "demand generation" begin
        z = Zone("z"; population = 50_000, jobs = 20_000, workers = 0, home_links = [1, 2], work_links = [3],
                 shop_links = [4])
        cfg = FreightDemandConfig(b2b_per_job = 0.05, b2c_per_resident = 0.02, shop_share = 0.5)
        ds = [generate_freight_demand([z]; config = cfg, rng = StableRNG(k)) for k in 1:50]
        mean_b2c = sum(count(d -> d.kind === :b2c, x) for x in ds) / 50
        mean_b2b = sum(count(d -> d.kind !== :b2c, x) for x in ds) / 50
        @test abs(mean_b2c - 1000) < 4 * sqrt(1000 / 50)
        @test abs(mean_b2b - 1000) < 4 * sqrt(1000 / 50)
        d = ds[1]
        @test all(q.link in (1, 2) && q.open == 9 * 3600 for q in d if q.kind === :b2c)
        @test all(q.link == 4 && (q.open, q.close) == (7 * 3600, 11 * 3600) for q in d if q.kind === :shop)
        @test all(q.link == 3 for q in d if q.kind === :office)
        @test [q.id for q in d] == 1:length(d)
    end

    @testset "tours run as planned in free flow" begin
        net = svc_grid(6, 6; capacity_vph = 1e6)   # no outflow wait when vans leave a link together
        dep = FreightDepot("d", gl(net, "3_3", "4_3"); vans = 3, payload_kg = 60, open = 7 * 3600, close = 12 * 3600)
        rng = StableRNG(8)
        demands = [FreightDemand(i, rand(rng, 1:num_links(net)), 20.0; open = 7 * 3600, close = 11 * 3600,
                                 service_s = 240) for i in 1:8]
        tours, un = plan_freight_tours(net, [dep], demands)
        @test isempty(un)
        @test length(tours) == 3              # 8 × 20 kg in vans of 60 kg
        @test all(t.load_kg <= 60 for t in tours)
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = FreightFleet(net, [dep], demands, tours)
        vans = add_freight_vans!(sim, fleet)
        run!(sim; until = 13 * 3600)
        for t in tours, (q, b) in zip(t.stops, t.planned_start)
            @test fleet.service_start[q] == b
        end
        @test all(vehicle_state(sim, v) === :retired for v in vans)
        @test fleet.returned == [t.planned_return for t in tours]
        k = freight_kpis(fleet)
        @test (k.vans, k.delivered, k.on_time, k.late, k.returned) == (3, 8, 8, 0, 3)
        @test k.stops_per_van == 8 / 3
        # Vehicle-km: every link entered is 200 m.
        nenter = count(e -> e isa LinkEnter && e.vehicle in vans, log.events)
        @test k.vehicle_km ≈ 0.2 * nenter
        @test length(controller_events(log, :delivery)) == 8
    end

    @testset "late delivery, waiting for the window, double parking" begin
        net = svc_grid(4, 1)
        a, b, c = gl(net, "1_1", "2_1"), gl(net, "2_1", "3_1"), gl(net, "3_1", "4_1")
        dep = FreightDepot("d", a; vans = 1, open = 0.0, close = 3600.0)
        # Stop 1 on b opens at 100 (van arrives at 20, waits); stop 2 on c closed at 150 (served at 220: late 70 s).
        demands = [FreightDemand(1, b, 1.0; open = 100, close = 500, service_s = 100),
                   FreightDemand(2, c, 1.0; open = 0, close = 150, service_s = 60)]
        tour = FreightTour(1, Int32[1, 2], [100.0, 220.0], 0.0, 2.0, 0.0)
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = FreightFleet(net, [dep], demands, [tour]; double_parking = true, double_parking_factor = 0.5)
        add_freight_vans!(sim, fleet)
        headways = Float64[]
        run!(sim; until = 150)
        push!(headways, sim.queues[b].headway)
        run!(sim; until = 250)
        push!(headways, sim.queues[b].headway, sim.queues[c].headway)
        run!(sim; until = 3600)
        @test fleet.arrival == [20.0, 220.0]
        @test fleet.service_start == [100.0, 220.0]
        @test headways == [4.0, 2.0, 4.0]      # 1800 veh/h → 2 s; halved capacity → 4 s
        @test sim.queues[c].headway == 2.0
        k = freight_kpis(fleet)
        @test (k.delivered, k.on_time, k.late) == (2, 1, 1)
        @test k.mean_late_min ≈ 70 / 60
        @test [e.data.late_s for e in controller_events(log, :delivery)] == [0.0, 70.0]
    end
end

@testset "taxi" begin
    @testset "nearest idle matches brute force" begin
        net = svc_grid()
        rng = StableRNG(21)
        for trial in 1:15
            starts = rand(rng, 1:num_links(net), 6)
            pick, drop = rand(rng, 1:num_links(net), 2)
            sim = QSim(net, Population())
            log = subscribe!(sim.bus, EventLog())
            fleet = TaxiFleet(net, [RideRequest(1, 0.0, pick, drop)])
            vs = add_taxis!(sim, fleet, starts)
            run!(sim; until = 1)
            e = only(controller_events(log, :ride_assigned))
            etas = [brute_eta(net, s, pick) for s in starts]
            @test e.vehicle == vs[argmin(etas)]
            @test e.data.eta == minimum(etas)
        end
    end

    @testset "wait equals ETA with enough idle cars; hand timeline" begin
        net = svc_grid()
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = TaxiFleet(net, [RideRequest(1, 0.0, gl(net, "3_1", "4_1"), gl(net, "4_1", "4_2"))])
        add_taxis!(sim, fleet, [gl(net, "1_1", "2_1")])
        run!(sim; until = 600)
        # 2 links to the pickup (40 s), board 60 s, 1 link (20 s), alight 60 s.
        @test only(controller_events(log, :ride_pickup)).time == 40.0
        @test only(controller_events(log, :ride_pickup)).data.wait == 40.0
        @test only(controller_events(log, :ride_dropoff)).time == 180.0
        @test fleet.km_empty == [0.4] && fleet.km_loaded == [0.2]

        net = svc_grid(; capacity_vph = 1e6)   # no outflow wait when two cars leave a link together
        rng = StableRNG(4)
        reqs = [RideRequest(k, 30.0 * (k - 1), rand(rng, 1:num_links(net)), rand(rng, 1:num_links(net)))
                for k in 1:20]
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = TaxiFleet(net, reqs; interval = 30)
        add_taxis!(sim, fleet, rand(rng, 1:num_links(net), 25))
        run!(sim; until = 3600)
        assigned = Dict(e.data.request => e.data.eta for e in controller_events(log, :ride_assigned))
        picked = Dict(e.data.request => e.data.wait for e in controller_events(log, :ride_pickup))
        @test length(picked) == 20
        @test all(picked[r] == assigned[r] for r in keys(picked))
        @test taxi_kpis(fleet; until = 3600).served == 20
    end

    @testset "requests queue FIFO while the fleet is busy" begin
        net = svc_grid()
        reqs = [RideRequest(1, 0.0, gl(net, "2_1", "3_1"), gl(net, "3_1", "4_1")),
                RideRequest(2, 10.0, gl(net, "4_1", "4_2"), gl(net, "4_2", "4_3")),
                RideRequest(3, 20.0, gl(net, "4_3", "4_4"), gl(net, "4_4", "4_5")),
                RideRequest(4, 1000.0, gl(net, "4_5", "3_5"), gl(net, "3_5", "2_5"))]
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = TaxiFleet(net, reqs; max_wait = 1000)
        add_taxis!(sim, fleet, [gl(net, "1_1", "2_1")])
        run!(sim; until = 2000)
        # r1: pickup 20, dropoff ends 160; r2 taken at 160, pickup 180, ends 320; r3 pickup 340.
        # r4 finds the car idle and is dispatched at the 1020 s tick, 1 link away.
        @test [(e.data.request, e.time) for e in controller_events(log, :ride_pickup)] ==
              [(1, 20.0), (2, 180.0), (3, 340.0), (4, 1040.0)]
        @test [e.data.wait for e in controller_events(log, :ride_pickup)] == [20.0, 170.0, 320.0, 40.0]
        @test [e.time for e in controller_events(log, :ride_assigned)] == [0.0, 160.0, 320.0, 1020.0]
        # With max_wait 250 s, r3 (unassigned at the 300 s tick: 280 s old) is rejected.
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = TaxiFleet(net, reqs; max_wait = 250)
        add_taxis!(sim, fleet, [gl(net, "1_1", "2_1")])
        run!(sim; until = 2000)
        @test [(e.data.request, e.time) for e in controller_events(log, :ride_rejected)] == [(3, 300.0)]
        @test ride_status(fleet) == [:served, :served, :rejected, :served]
    end

    @testset "batch assignment takes the smallest ETA first" begin
        net = svc_grid(6, 2)
        # Car A at node 3_1, car B at node 6_1. r1 (older) at the end of 2_1>1_1: A 40 s, B 100 s.
        # r2 at the end of 3_1>4_1: A 20 s, B 80 s. FIFO nearest gives r1→A; batch gives r2→A.
        reqs = [RideRequest(1, 0.0, gl(net, "2_1", "1_1"), gl(net, "1_1", "1_2")),
                RideRequest(2, 0.0, gl(net, "3_1", "4_1"), gl(net, "4_1", "5_1"))]
        starts = [gl(net, "2_1", "3_1"), gl(net, "5_1", "6_1")]
        for (disp, want) in ((:nearest_idle, [(1, 1, 40.0), (2, 2, 80.0)]), (:batch, [(2, 1, 20.0), (1, 2, 100.0)]))
            sim = QSim(net, Population())
            log = subscribe!(sim.bus, EventLog())
            fleet = TaxiFleet(net, reqs; dispatcher = disp)
            vs = add_taxis!(sim, fleet, starts)
            run!(sim; until = 1)
            got = [(e.data.request, findfirst(==(e.vehicle), vs), e.data.eta) for e in controller_events(log, :ride_assigned)]
            @test got == want
        end
    end

    @testset "conservation and rebalancing" begin
        net = svc_grid(6, 6)
        rng = StableRNG(9)
        reqs = [RideRequest(k, rand(rng) * 7200, rand(rng, 1:num_links(net)), rand(rng, 1:num_links(net)))
                for k in 1:150]
        stands = [gl(net, "2_2", "3_2"), gl(net, "5_5", "4_5")]
        sim = QSim(net, Population())
        fleet = TaxiFleet(net, reqs; max_wait = 300, rebalance = true, stands, rebalance_interval = 300)
        add_taxis!(sim, fleet, rand(rng, 1:num_links(net), 4))
        run!(sim; until = 5400)
        k = taxi_kpis(fleet; until = 5400)
        st = ride_status(fleet)
        @test k.generated == count(r -> r.time <= 5400, reqs)
        @test k.served + k.rejected + k.pending == k.generated
        released_later = count(i -> st[i] === :future && fleet.requests[i].time <= 5400, eachindex(st))
        @test k.pending == count(in((:open, :assigned, :onboard)), st) + released_later
        @test k.served > 0 && k.rejected > 0
        @test 0 < k.utilisation <= 1
        @test k.empty_km_share + k.occupancy ≈ 1

        # Four idle cars by stand 1 and none by stand 2 (equal weights): one car moves.
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        fleet = TaxiFleet(net, RideRequest[]; rebalance = true, stands, rebalance_interval = 300,
                          rebalance_min_idle = 600)
        vs = add_taxis!(sim, fleet, fill(stands[1], 4))
        run!(sim; until = 1200)
        reb = controller_events(log, :rebalance)
        @test length(reb) == 1 && reb[1].time == 600.0 && reb[1].data.to == stands[2]
        @test count(v -> vehicle_link(sim, v) == stands[2], vs) == 1
    end

    @testset "persons' taxi legs through the departure hook" begin
        net = svc_grid()
        L1, L2 = gl(net, "2_1", "3_1"), gl(net, "3_1", "4_1")
        mkpop() = (pop = Population();
                   add_person!(pop, "a"; plans = [Plan([Activity(:home, L1; end_time = 30), Leg(:taxi),
                                                        Activity(:work, L2; end_time = 1000), Leg(:walk),
                                                        Activity(:home, L1)])]); pop)
        # Departs at 30 (after that tick), dispatched at 60, 1 link to the pickup (80, wait 50),
        # board until 140, 1 link (160), alight until 220: the person starts work at 220.
        sim = QSim(net, mkpop())
        log = subscribe!(sim.bus, EventLog())
        fleet = connect_persons!(sim, TaxiFleet(net, RideRequest[]))
        add_taxis!(sim, fleet, [gl(net, "1_1", "2_1")])
        run!(sim; until = 3000)
        @test [e.time for e in log.events if e isa ActivityStart && e.acttype === :work] == [220.0]
        @test only(controller_events(log, :ride_pickup)).data.wait == 50.0
        @test only(fleet.requests).person == 1 && ride_status(fleet) == [:served]
        @test agent_state(sim, 1) == DONE
        # No car: rejected at the 120 s tick (90 s > max_wait 60), then teleported:
        # 200 m beeline × 1.3 / 4 m/s = 65 s, due at 185 and resumed at the 210 s tick.
        sim = QSim(net, mkpop())
        log = subscribe!(sim.bus, EventLog())
        fleet = connect_persons!(sim, TaxiFleet(net, RideRequest[]; max_wait = 60))
        add_controller!(sim, fleet)
        run!(sim; until = 3000)
        @test [e.time for e in controller_events(log, :ride_rejected)] == [120.0]
        @test [e.time for e in log.events if e isa ActivityStart && e.acttype === :work] == [210.0]
        @test agent_state(sim, 1) == DONE
    end

    @testset "requests from persons' plans" begin
        net = svc_grid()
        pop = Population()
        add_person!(pop, "a"; plans = [Plan([Activity(:home, 1; end_time = 900), Leg(:taxi), Activity(:work, 5;
                                             end_time = 2000), Leg(:walk), Activity(:home, 1)])])
        add_person!(pop, "b"; plans = [Plan([Activity(:home, 2; end_time = 100), Leg(:taxi; departure_time = 50),
                                             Activity(:shop, 7)])])
        rs = ride_requests(pop)
        @test [(r.id, r.time, r.from, r.to, r.person) for r in rs] == [(1, 50.0, 2, 7, 2), (2, 900.0, 1, 5, 1)]
    end
end

@testset "emergency" begin
    @testset "Poisson incidents" begin
        z = Zone("z"; population = 100_000, workers = 0, home_links = [1, 2, 3])
        cfg = IncidentConfig(medical_per_1000_day = 1.0, fire_per_1000_day = 0.0)
        rng = StableRNG(17)
        counts = [length(poisson_incidents([z]; config = cfg, rng)) for _ in 1:400]
        m = sum(counts) / 400
        v = sum((counts .- m) .^ 2) / 399
        @test abs(m - 100) < 4 * sqrt(100 / 400)
        @test 75 < v < 125
        half = [length(poisson_incidents([z]; config = cfg, t1 = 43200, rng)) for _ in 1:400]
        @test abs(sum(half) / 400 - 50) < 4 * sqrt(50 / 400)
        inc = poisson_incidents([z]; config = cfg, rng)
        @test issorted([i.time for i in inc]) && all(0 <= i.time < 86400 for i in inc)
        @test [i.id for i in inc] == 1:length(inc)
        prof = zeros(24); prof[9] = 1.0
        inc = poisson_incidents([z]; config = IncidentConfig(medical_per_1000_day = 1.0, profile = prof), rng)
        @test all(8 * 3600 <= i.time < 9 * 3600 for i in inc)
        @test 60 < length(inc) < 140
    end

    @testset "priority vs normal on a congested corridor" begin
        # 30 cars enter the bottleneck (100 s, one car per 10 s) at t = 0 and leave it at 100, 110, …, 390.
        # The unit is dispatched at 60 from "in" to "out". Normal: leaves the bottleneck at 400 (behind
        # the 30th car), reaches the end of "out" at 450, response 390 s. Priority: 60 + 100 + 50 = 210, 150 s.
        resp = Dict{Bool,Float64}()
        for prio in (false, true)
            net = bottleneck_network(; capacity_vph = 360)
            pop = Population()
            add_trips!(pop, net, 30; route = ["in", "bottleneck", "out"])
            sim = QSim(net, pop)
            inc = [Incident(1, 60.0, link_id(net, "out"), :medical)]
            svc = EmergencyService(net, [EmergencyStation("s", link_id(net, "in"))], inc; interval = 60)
            add_emergency_units!(sim, svc; priority = prio)
            run!(sim; until = 500)
            resp[prio] = only(response_times(svc))
        end
        @test resp[false] == 390.0
        @test resp[true] == 150.0
        @test resp[false] - resp[true] == 10 * 30 - 60
    end

    @testset "nearest unit, transport to the nearest ED, return to station" begin
        net = svc_grid()
        st1, st2 = gl(net, "5_5", "4_5"), gl(net, "1_1", "2_1")
        scene = gl(net, "3_1", "4_1")
        ed_near, ed_far = gl(net, "4_1", "4_2"), gl(net, "1_4", "1_3")
        inc = [Incident(1, 0.0, scene, :medical; on_scene_s = 600, transport = true),
               Incident(2, 5000.0, scene, :fire; on_scene_s = 300)]
        stations = [EmergencyStation("far", st1; ambulances = 1), EmergencyStation("near", st2; ambulances = 1, engines = 1)]
        sim = QSim(net, Population())
        log = subscribe!(sim.bus, EventLog())
        svc = EmergencyService(net, stations, inc; eds = [ed_far, ed_near], interval = 10)
        units = add_emergency_units!(sim, svc)
        run!(sim; until = 7200)
        # Station "near" ends at node 2_1: 2 links to the scene (40 s); 1 link to ed_near (20 s);
        # back from node 4_2 to node 1_1 and along 1_1>2_1: 5 links (100 s).
        ev(kind) = [(e.time, e.vehicle) for e in controller_events(log, kind)]
        amb = units[2]
        @test ev(:dispatch)[1] == (0.0, amb)
        @test ev(:on_scene)[1] == (40.0, amb)
        @test ev(:at_ed) == [(660.0, amb)]
        @test ev(:cleared)[1] == (1560.0, amb)
        @test ev(:at_station)[1] == (1660.0, amb)
        @test all(svc.ustatus .=== :at_station)
        @test [vehicle_link(sim, u) for u in units] == [st1, st2, st2]
        engine = units[3]
        @test ev(:dispatch)[2] == (5000.0, engine) && ev(:on_scene)[2] == (5040.0, engine)
        k = emergency_kpis(svc; until = 7200)
        @test (k.generated, k.reached, k.cleared, k.pending, k.transports) == (2, 2, 2, 0, 1)
        @test k.response_mean_min ≈ 40 / 60 && k.within_8min == 1.0
        @test k.utilisation_ambulance ≈ 1660 / (2 * 7200)
        # Engine: 40 s out, 300 s on scene, back to node 1_1 (3_1 → 4_1 → ... ) and along 1_1>2_1.
        back = ev(:at_station)[2][1] - 5340.0
        @test back == brute_eta(net, scene, st2)
        @test k.utilisation_engine ≈ (340 + back) / 7200
    end

    @testset "busy units: incidents wait in FIFO order" begin
        net = svc_grid()
        st = gl(net, "1_1", "2_1")
        inc = [Incident(1, 0.0, gl(net, "2_1", "3_1"), :fire; on_scene_s = 100),
               Incident(2, 1.0, gl(net, "3_1", "4_1"), :fire; on_scene_s = 100),
               Incident(3, 2.0, gl(net, "4_1", "5_1"), :fire; on_scene_s = 100)]
        sim = QSim(net, Population())
        svc = EmergencyService(net, [EmergencyStation("s", st; ambulances = 0, engines = 1)], inc; interval = 10)
        add_emergency_units!(sim, svc)
        run!(sim; until = 3600)
        @test issorted([s.dispatched for s in svc.istate])
        @test all(s.status === :cleared for s in svc.istate)
        # Incident 1: out 20 s, on scene until 120. The stop ends after the 120 s tick, so the 130 s
        # tick redirects the returning engine: it finishes 3_1>2_1 at 140, then 2 links to the scene.
        @test svc.istate[2].dispatched == 130.0
        @test svc.istate[2].on_scene == 180.0
    end
end

@testset "determinism with seed" begin
    function run_all(seed)
        net = svc_grid(6, 6)
        rng = StableRNG(seed)
        L = num_links(net)
        pop = Population()
        for k in 1:60
            a, b = rand(rng, 1:L), rand(rng, 1:L)
            add_person!(pop, "p$k"; plans = [Plan([Activity(:home, a; end_time = rand(rng) * 3600), Leg(:car),
                                                   Activity(:work, b)])])
        end
        route!(pop, net; threaded = false)
        sim = QSim(net, pop; rng = StableRNG(seed))
        log = subscribe!(sim.bus, EventLog())
        dep = FreightDepot("d", rand(rng, 1:L); vans = 3, payload_kg = 100, open = 0.0, close = 7200.0)
        dem = [FreightDemand(i, rand(rng, 1:L), 10.0; service_s = 60) for i in 1:12]
        tours, _ = plan_freight_tours(net, [dep], dem)
        add_freight_vans!(sim, FreightFleet(net, [dep], dem, tours; double_parking = true))
        reqs = [RideRequest(k, rand(rng) * 3600, rand(rng, 1:L), rand(rng, 1:L)) for k in 1:40]
        add_taxis!(sim, TaxiFleet(net, reqs; dispatcher = :batch), rand(rng, 1:L, 5))
        z = Zone("z"; population = 200_000, workers = 0, home_links = collect(1:L))
        inc = poisson_incidents([z]; config = IncidentConfig(medical_per_1000_day = 0.1, fire_per_1000_day = 0.05,
                                                              transport_prob = 0.5), t1 = 3600, rng)
        add_emergency_units!(sim, EmergencyService(net, [EmergencyStation("s", rand(rng, 1:L); engines = 1)], inc;
                                                   eds = [rand(rng, 1:L)]))
        run!(sim; until = 3 * 3600)
        return log.events
    end
    a, b = run_all(1), run_all(1)
    @test length(a) > 1000
    @test a == b
    @test run_all(2) != a
end

end
