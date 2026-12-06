const TICK = 1.0

function random_walk_route(net, rng, start, steps)
    r = Int32[start]
    for _ in 1:steps
        last = net.links[r[end]]
        nexts = [l for l in outlinks(net, last.to) if net.links[l].to != last.from]
        push!(r, rand(rng, nexts))
    end
    return r
end

# Commuters on random grid routes: car out, then car or walk back.
function grid_demand(net, n; rng, t0 = 7 * 3600.0, spread = 1800.0)
    pop = Population()
    for k in 1:n
        out = random_walk_route(net, rng, rand(rng, 1:num_links(net)), rand(rng, 1:8))
        back = random_walk_route(net, rng, out[end], rand(rng, 1:8))
        home2 = back[end]
        backleg = rand(rng) < 0.3 ? Leg(:walk) : Leg(:car; route = back)
        plan = Plan([Activity(:home, out[1]; end_time = t0 + spread * rand(rng)),
                     Leg(:car; route = out),
                     Activity(:work, out[end]; max_duration = 600 + 1800 * rand(rng)),
                     backleg,
                     Activity(:home, home2)])
        add_person!(pop, "p$k"; plans = [plan])
    end
    return pop
end

leave_times(log, link) = [e.time for e in log.events if e isa LinkLeave && e.link == link]

@testset "bottleneck throughput" begin
    for (C, ff) in ((1800.0, 1.0), (1000.0, 1.0), (7200.0, 1.0), (5000.0, 1.0), (3600.0, 0.25))
        N = 1200
        net = bottleneck_network(; capacity_vph = C, lanes = 1000)
        pop = Population()
        add_trips!(pop, net, N; route = ["in", "bottleneck", "out"], departure = 8 * 3600.0)
        sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf, flow_capacity_factor = ff))
        log = subscribe!(sim.bus, EventLog())
        run!(sim)
        bn = link_id(net, "bottleneck")
        ex = leave_times(log, bn)
        Ceff = C * ff
        h = 3600 / Ceff
        @test length(ex) == N
        @test ex[1] == 8 * 3600.0 + freeflow_time(net.links[bn])
        @test abs((ex[end] - ex[1]) - (N - 1) * h) <= TICK
        @test abs((ex[end] - 8 * 3600.0 - freeflow_time(net.links[bn])) - N * 3600 / Ceff) <= h + TICK
        window = min(3600.0, (ex[end] - ex[1]) / 2)
        n_in = count(t -> ex[1] <= t < ex[1] + window, ex)
        @test abs(n_in / window * 3600 - Ceff) <= 3600 / window + 1e-9
        @test is_finished(sim)
        @test all(agent_state(sim, p) == DONE for p in 1:N)
    end
end

@testset "spillback" begin
    net = chain_network(; down_length_m = 37.5, down_capacity_vph = 360)
    up, down = link_id(net, "up"), link_id(net, "down")
    pop = Population()
    add_trips!(pop, net, 30; route = ["start", "up", "down", "end"], departure = 0.0)
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    log = subscribe!(sim.bus, EventLog())
    @test link_storage(sim, down) == 5.0
    maxocc = 0.0
    held_upstream = false
    while !is_finished(sim) && sim_time(sim) < 30 * 3600
        step!(sim, TICK)
        maxocc = max(maxocc, link_occupancy(sim, down))
        t = sim_time(sim)
        if link_occupancy(sim, down) >= 5 && t > freeflow_time(net.links[up]) + 1 && link_vehicle_count(sim, up) > 0
            held_upstream = true
        end
    end
    @test maxocc == 5.0
    @test held_upstream
    lv = leave_times(log, up)
    @test count(==(100.0), lv) == 5
    # Space freed downstream is seen upstream in the same tick or the next,
    # depending on the shuffled link order, so single gaps vary by one tick.
    @test all(d -> abs(d - 10.0) <= TICK, diff(lv[6:end]))
    @test abs((lv[end] - lv[6]) - 10.0 * (length(lv) - 6)) <= TICK
    @test diff(leave_times(log, down)) == fill(10.0, 29)

    roomy = chain_network(; down_length_m = 1000, down_capacity_vph = 360)
    pop2 = Population()
    add_trips!(pop2, roomy, 30; route = ["start", "up", "down", "end"])
    sim2 = QSim(roomy, pop2; config = SimConfig(; stuck_time = Inf))
    log2 = subscribe!(sim2.bus, EventLog())
    run!(sim2)
    @test all(==(100.0), leave_times(log2, up))
end

@testset "stuck vehicles" begin
    net = chain_network(; down_length_m = 37.5, down_capacity_vph = 120)
    down = link_id(net, "down")
    for remove in (true, false)
        pop = Population()
        add_trips!(pop, net, 30; route = ["start", "up", "down", "end"])
        sim = QSim(net, pop; config = SimConfig(; stuck_time = 10.0, remove_stuck = remove))
        trips = subscribe!(sim.bus, TripCounter())
        maxocc = 0.0
        while !is_finished(sim) && sim_time(sim) < 30 * 3600
            step!(sim, TICK)
            maxocc = max(maxocc, link_occupancy(sim, down))
        end
        @test departed(trips) == arrived(trips) + stuck(trips) == 30
        if remove
            @test stuck(trips) > 0
            @test maxocc <= 5
            @test count(p -> agent_state(sim, p) == ABORTED, 1:30) == stuck(trips)
        else
            @test stuck(trips) == 0
            @test maxocc > 5
        end
    end
end

@testset "conservation" begin
    net = grid_network(5, 5; capacity_vph = 600)
    pop = grid_demand(net, 400; rng = StableRNG(1))
    sim = QSim(net, pop; config = SimConfig(; stuck_time = 30.0), rng = StableRNG(2))
    trips = subscribe!(sim.bus, TripCounter())
    ok = true
    nchecks = 0
    while !is_finished(sim) && sim_time(sim) < 30 * 3600
        step!(sim, TICK)
        on_links = sum(l -> link_vehicle_count(sim, l), 1:num_links(net))
        ok &= departed(trips) == arrived(trips) + stuck(trips) + agents_en_route(sim)
        ok &= agents_en_route(sim) == on_links + sim.n_teleporting
        ok &= en_route(trips) == agents_en_route(sim)
        nchecks += 1
    end
    @test ok
    @test nchecks > 1000
    @test departed(trips) == 2 * num_persons(pop)
    @test arrived(trips) + stuck(trips) == departed(trips)
    @test departed(trips, :walk) > 0
end

@testset "event stream determinism" begin
    function run_log(seed)
        net = grid_network(4, 4; capacity_vph = 400)
        pop = grid_demand(net, 300; rng = StableRNG(11), spread = 600.0)
        sim = QSim(net, pop; config = SimConfig(; stuck_time = 20.0), rng = StableRNG(seed))
        log = subscribe!(sim.bus, EventLog())
        run!(sim)
        return log.events
    end
    a, b, c = run_log(42), run_log(42), run_log(43)
    @test length(a) > 3000
    @test a == b
    @test a != c
    @test issorted(event_time.(a))
end

@testset "plans, teleports and timing" begin
    net = bottleneck_network()
    l_in, bn, l_out = link_id(net, "in"), link_id(net, "bottleneck"), link_id(net, "out")
    pop = Population()
    plan = Plan([Activity(:home, l_in; end_time = 100.0),
                 Leg(:car; route = [l_in, bn, l_out]),
                 Activity(:work, l_out; max_duration = 1000.0),
                 Leg(:walk; travel_time = 250.0),
                 Activity(:shop, l_out; end_time = 2000.0),
                 Leg(:bike),
                 Activity(:home, l_in)])
    add_person!(pop, "a"; plans = [plan])
    add_person!(pop, "b"; plans = [Plan([Activity(:home, bn; end_time = 50.0), Leg(:car; route = [bn]),
                                         Activity(:work, bn)])])
    sim = QSim(net, pop)
    log = subscribe!(sim.bus, EventLog())
    run!(sim)
    ev(T, p) = [e for e in log.events if e isa T && e.person == p]
    arr = ev(PersonArrival, 1)
    @test arr[1].time == 100.0 + 100.0 + 50.0
    @test ev(ActivityEnd, 1)[2].time == arr[1].time + 1000.0
    @test arr[2].time == ev(ActivityEnd, 1)[2].time + 250.0
    @test [e.acttype for e in ev(ActivityStart, 1)] == [:work, :shop, :home]
    bike_dist = hypot(500 - 2500, 0) * 1.3
    @test 0 <= arr[3].time - (2000.0 + bike_dist / 4.17) < TICK
    @test map(e -> e.link, filter(e -> e isa LinkEnter, log.events)) == [bn, l_out]
    @test [typeof(e) for e in log.events if e isa Union{PersonDeparture,PersonArrival} && e.person == 2] ==
          [PersonDeparture, PersonArrival]
    @test ev(PersonArrival, 2)[1].time == 50.0
    @test all(p -> agent_state(sim, p) == DONE, 1:2)

    bad = Population()
    add_person!(bad, "x"; plans = [Plan([Activity(:home, l_in), Leg(:car), Activity(:work, l_out)])])
    @test_throws ArgumentError QSim(net, bad)
end

@testset "step! and capacity changes" begin
    net = bottleneck_network(; capacity_vph = 3600, lanes = 1000)
    bn = link_id(net, "bottleneck")
    pop = Population()
    add_trips!(pop, net, 600; route = ["in", "bottleneck", "out"])
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    log = subscribe!(sim.bus, EventLog())
    step!(sim, 200)
    @test sim_time(sim) == 200.0
    set_link_capacity!(sim, bn, 1200)
    step!(sim, 300)
    @test sim_time(sim) == 500.0
    run!(sim)
    ex = leave_times(log, bn)
    @test count(<(200), ex) == 100
    @test all(≈(3.0), diff(ex[102:end]))
end

@testset "capacity-weighted merge" begin
    net = Network()
    for (name, x, y) in (("a0", -2000.0, 1000.0), ("a", -1000.0, 1000.0), ("b0", -2000.0, -1000.0),
                         ("b", -1000.0, -1000.0), ("m", 0.0, 0.0), ("n", 75.0, 0.0), ("e", 1075.0, 0.0))
        add_node!(net, name, x, y)
    end
    big = (capacity_vph = 1.0e7, lanes = 100)
    add_link!(net, "srcA", "a0", "a"; length_m = 100, freespeed_mps = 10, big...)
    add_link!(net, "srcB", "b0", "b"; length_m = 100, freespeed_mps = 10, big...)
    add_link!(net, "A", "a", "m"; length_m = 1000, freespeed_mps = 10, capacity_vph = 7200, lanes = 20)
    add_link!(net, "B", "b", "m"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600, lanes = 20)
    add_link!(net, "bn", "m", "n"; length_m = 75, freespeed_mps = 10, capacity_vph = 900)
    add_link!(net, "out", "n", "e"; length_m = 1000, freespeed_mps = 10, big...)
    pop = Population()
    add_trips!(pop, net, 2000; route = ["srcA", "A", "bn", "out"], prefix = "a")
    add_trips!(pop, net, 2000; route = ["srcB", "B", "bn", "out"], prefix = "b")
    A, B, bn = link_id(net, "A"), link_id(net, "B"), link_id(net, "bn")
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf), rng = StableRNG(5))
    entered_from = Int32[]
    subscribe!(sim.bus, e -> e isa LinkLeave && e.link in (A, B) && push!(entered_from, e.link))
    run!(sim)
    # While both approaches are queued, each bottleneck slot goes to A with
    # probability 7200 / (7200 + 3600).
    first_n = entered_from[1:2400]
    share_A = count(==(A), first_n) / length(first_n)
    @test abs(share_A - 2 / 3) <= 0.03
    @test length(entered_from) == 4000
end

@testset "teleport time from beeline distance" begin
    net = bottleneck_network()
    l_in, l_out = link_id(net, "in"), link_id(net, "out")
    pop = Population()
    add_person!(pop, "w"; plans = [Plan([Activity(:home, l_in; x = 0.0, y = 0.0, end_time = 100.0), Leg(:walk),
                                         Activity(:work, l_out; x = 300.0, y = 400.0, max_duration = 60.0),
                                         Leg(:bike), Activity(:home, l_in; x = 0.0, y = 0.0)])])
    for bf in (1.3, 1.0)
        sim = QSim(net, pop; config = SimConfig(; beeline_factor = bf))
        log = subscribe!(sim.bus, EventLog())
        run!(sim)
        arr = [e.time for e in log.events if e isa PersonArrival]
        walk_t = 500 * bf / 1.34
        @test 0 <= arr[1] - (100.0 + walk_t) < TICK
        @test 0 <= arr[2] - (arr[1] + 60.0 + 500 * bf / 4.17) < TICK + 1e-9
    end
end
