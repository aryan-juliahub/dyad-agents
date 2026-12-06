function random_grid(n; rng)
    net = Network(; name = "rgrid")
    for j in 1:n, i in 1:n
        add_node!(net, "$(i)_$(j)", 100.0 * i, 100.0 * j)
    end
    for j in 1:n, i in 1:n, (di, dj) in ((1, 0), (0, 1), (-1, 0), (0, -1))
        k, l = i + di, j + dj
        (1 <= k <= n && 1 <= l <= n) || continue
        add_link!(net, "$(i)_$(j)>$(k)_$(l)", "$(i)_$(j)", "$(k)_$(l)";
                  length_m = 100 * (1 + rand(rng)), freespeed_mps = 5 + 20 * rand(rng), capacity_vph = 1000)
    end
    return net
end

carleg_of(p) = selected_plan(p).elements[2].route
is_connected_route(net, r) = all(k -> net.links[r[k-1]].to == net.links[r[k]].from, 2:length(r))

@testset "shortest_path matches Graphs.jl at free flow" begin
    rng = StableRNG(7)
    net = random_grid(12; rng)
    nn = num_nodes(net)
    W = zeros(nn, nn)
    for l in net.links
        W[l.from, l.to] = freeflow_time(l)
    end
    r = Router(net)
    nchecked = 0
    for _ in 1:200
        a, b = rand(rng, 1:num_links(net)), rand(rng, 1:num_links(net))
        src, dst = net.links[a].to, net.links[b].from
        expected = dijkstra_shortest_paths(net.graph, src, W).dists[dst] + freeflow_time(net.links[b])
        a == b && (expected = 0.0)
        for astar in (true, false)
            route = shortest_path(r, a, b, 3600.0; astar)
            @test route[1] == a && route[end] == b
            @test is_connected_route(net, route)
            @test route_travel_time(net, route, 3600.0) ≈ expected rtol = 1e-12
        end
        nchecked += 1
    end
    @test nchecked == 200
    @test shortest_path(net, "1_1>2_1", "2_1>3_1", 0.0) == Int32[link_id(net, "1_1>2_1"), link_id(net, "2_1>3_1")]
    @test shortest_path(net, "1_1>2_1", "1_1>2_1", 0.0) == Int32[link_id(net, "1_1>2_1")]
end

@testset "time-dependent shortest path" begin
    net = pigou_network()
    orig, top1, top2, bot1, bot2, dest = (link_id(net, s) for s in ("orig", "top1", "top2", "bot1", "bot2", "dest"))
    tt = TravelTimes(net; bin = 900.0)
    @test size(tt.times) == (120, num_links(net))
    @test link_travel_time(tt, top1, 8 * 3600.0) == 50.0
    tt.times[33, top1] = 500.0
    top, bot = Int32[orig, top1, top2, dest], Int32[orig, bot1, bot2, dest]
    @test shortest_path(net, orig, dest, 7 * 3600.0; tt) == top
    @test shortest_path(net, orig, dest, 8 * 3600.0; tt) == bot
    @test shortest_path(net, orig, dest, 8 * 3600.0; tt, astar = false) == bot
    @test shortest_path(net, orig, dest, 8 * 3600.0 - 1; tt) == top
    @test shortest_path(net, orig, dest, 8 * 3600.0) == top
    @test route_travel_time(net, bot, 8 * 3600.0; tt) == 150.0 + 150.0 + 5.0
    @test route_travel_time(net, top, 8 * 3600.0; tt) == 500.0 + 50.0 + 5.0
    @test link_travel_time(tt, top1, -10.0) == 50.0
    @test link_travel_time(tt, top1, 1e6) == 50.0
end

@testset "mode filter and unreachable targets" begin
    net = Network()
    for (i, x) in enumerate((0.0, 100.0, 1100.0, 1200.0))
        add_node!(net, string(i), x, 0.0)
    end
    add_link!(net, "orig", "1", "2"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000, modes = (:car, :walk))
    add_link!(net, "path", "2", "3"; length_m = 1000, freespeed_mps = 10, capacity_vph = 1000, modes = (:walk,))
    add_link!(net, "road", "2", "3"; length_m = 3000, freespeed_mps = 10, capacity_vph = 1000, modes = (:car,))
    add_link!(net, "dest", "3", "4"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000, modes = (:car, :walk))
    add_link!(net, "back", "4", "1"; length_m = 1300, freespeed_mps = 10, capacity_vph = 1000, modes = (:bike,))
    r = Router(net)
    @test shortest_path(r, 1, 4, 0.0; mode = :car) == Int32[1, 3, 4]
    @test shortest_path(r, 1, 4, 0.0; mode = :walk) == Int32[1, 2, 4]
    @test shortest_path(r, 4, 1, 0.0; mode = :car) == Int32[]
    @test shortest_path(r, 4, 2, 0.0; mode = :bike) == Int32[]
    @test shortest_path(r, 4, 1, 0.0; mode = :bike) == Int32[4, 5, 1]
end

@testset "route! fills network legs only" begin
    net = pigou_network()
    orig, top1, bot1, dest = (link_id(net, s) for s in ("orig", "top1", "bot1", "dest"))
    tt = TravelTimes(net)
    tt.times[33, top1] = 500.0
    pop = Population()
    # The car leg leaves when the second activity ends: 07:00 + walk + 0 s.
    for (name, walk) in (("late", 3600.0), ("early", 1800.0))
        add_person!(pop, name; plans = [Plan([Activity(:home, orig; end_time = 7 * 3600.0),
                                              Leg(:walk; travel_time = walk),
                                              Activity(:shop, orig; max_duration = 0.0),
                                              Leg(:car),
                                              Activity(:work, dest)])])
    end
    add_person!(pop, "fixed"; plans = [Plan([Activity(:home, orig; end_time = 8 * 3600.0),
                                             Leg(:car; route = [orig, top1, link_id(net, "top2"), dest]),
                                             Activity(:work, dest)])])
    route!(pop, net; tt)
    carleg(p) = selected_plan(pop.persons[p]).elements[end-1]
    @test carleg(1).route[2] == bot1
    @test carleg(2).route[2] == top1
    @test isempty(selected_plan(pop.persons[1]).elements[2].route)
    @test carleg(3).route[2] == top1
    route!(pop, net; tt, reroute = true)
    @test carleg(3).route[2] == bot1
    for p in pop.persons
        validate_plan(selected_plan(p), net)
    end
    unreachable = Population()
    add_person!(unreachable, "u"; plans = [Plan([Activity(:home, dest; end_time = 0.0), Leg(:car),
                                                 Activity(:work, orig)])])
    @test_throws ArgumentError route!(unreachable, net)

    grid = grid_network(6, 6)
    big = Population()
    rng = StableRNG(3)
    for k in 1:300
        add_person!(big, "g$k"; plans = [Plan([Activity(:home, rand(rng, 1:num_links(grid)); end_time = 3600.0 * k / 50),
                                              Leg(:car), Activity(:work, rand(rng, 1:num_links(grid)))])])
    end
    serial = deepcopy(big)
    route!(serial, grid; threaded = false)
    route!(big, grid; threaded = true)
    @test [carleg_of(p) for p in big.persons] == [carleg_of(p) for p in serial.persons]
end

@testset "TravelTimeCollector and the Pigou route switch" begin
    net = pigou_network()
    orig, top1, top2, bot1, dest = (link_id(net, s) for s in ("orig", "top1", "top2", "bot1", "dest"))
    N = 600
    pop = Population()
    for k in 1:N
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, orig; end_time = 8 * 3600.0), Leg(:car),
                                               Activity(:work, dest)])])
    end
    route!(pop, net)
    @test all(p -> carleg_of(p)[2] == top1, pop.persons)

    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    ttc = subscribe!(sim.bus, TravelTimeCollector(net))
    log = subscribe!(sim.bus, EventLog())
    run!(sim)
    # All 600 enter top1 at 08:00 (bin 33); they leave from +50 s, one per 2 s.
    @test ttc.count[33, top1] == N
    @test ttc.sum[33, top1] / N ≈ 50 + 2 * (N - 1) / 2
    @test ttc.count[33, orig] == 0 && ttc.count[33, dest] == 0
    @test sum(ttc.count) == 2N

    tt = update!(TravelTimes(net), ttc)
    @test tt.times[33, top1] ≈ 649.0
    @test tt.times[33, top2] == 50.0
    @test tt.times[32, top1] == 50.0 && tt.times[34, top1] == 50.0
    @test update!(TravelTimes(net), log).times == tt.times
    half = update!(TravelTimes(net), ttc; alpha = 0.5)
    @test half.times[33, top1] ≈ (50.0 + 649.0) / 2
    @test update!(deepcopy(half), TravelTimeCollector(net; alpha = 0.5)).times[33, top1] ≈ (349.5 + 50.0) / 2
    @test update!(deepcopy(half), TravelTimeCollector(net)).times[33, top1] == 50.0

    route!(pop, net; tt, reroute = true)
    @test all(p -> carleg_of(p)[2] == bot1, pop.persons)
    @test_throws ArgumentError update!(TravelTimes(net; bin = 600.0), ttc)

    reset!(ttc)
    @test sum(ttc.count) == 0
end
