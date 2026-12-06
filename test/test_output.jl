using DyadAgents, Test, StableRNGs

out_fam(s) = DyadAgents.family_code(s)
out_rows(P, keep) = [i for i in eachindex(P.t) if keep(i)]

# Rail line S1 (x = 0) — S2 (5 km) — S3 (10 km) at 20 m/s, a run every 10 min from 06:00.
function out_line()
    net = Network(; name = "line")
    for (n, x) in (("r0", -100), ("r1", 0), ("r2", 5000), ("r3", 10000))
        add_node!(net, n, x, 0)
    end
    for (a, b) in (("r0", "r1"), ("r1", "r2"), ("r2", "r3"))
        L = abs(net.nodes[node_id(net, a)].x - net.nodes[node_id(net, b)].x)
        add_link!(net, "$a>$b", a, b; length_m = L, freespeed_mps = 20, capacity_vph = 3600, modes = (:rail,))
    end
    l(n) = link_id(net, n)
    s = TransitSchedule()
    for (i, x) in enumerate((0, 5000, 10000))
        add_stop!(s, "S$i", x, 0; node = node_id(net, "r$i"))
    end
    add_line!(s, "M"; mode = :rail)
    add_route!(s, "M", "fwd"; stops = [1, 2, 3], links = [l("r0>r1"), l("r1>r2"), l("r2>r3")], stop_index = [1, 2, 3],
               arrival_offsets = [0, 250, 510], departure_offsets = [0, 260, 510],
               departures = [Departure(t, "f$i", "f$i") for (i, t) in enumerate(21600.0:600.0:32400.0)])
    return net, s
end

@testset "PositionSampler" begin
    @testset "free flow: interpolate along the link by elapsed free-flow time" begin
        # "in" 1000 m @ 20 m/s, "bottleneck" 1000 m @ 10 m/s (100 s), "out" 1000 m @ 20 m/s (50 s).
        net = bottleneck_network()
        pop = Population()
        add_trips!(pop, net, 1; route = ["in", "bottleneck", "out"], departure = 0.0)
        sim = QSim(net, pop)
        s = PositionSampler(sim; every = 25)
        run!(sim; until = 300)
        P = positions(s)
        @test all(==(out_fam(:car)), P.family)
        xy = Dict(P.t[i] => (P.x[i], P.y[i]) for i in eachindex(P.t))
        @test !haskey(xy, 0f0)                 # departs in the tick after the sample
        @test xy[25f0] == (1250f0, 0f0)        # a quarter of the bottleneck's 100 s
        @test xy[50f0] == (1500f0, 0f0)        # half free-flow time: the midpoint
        @test xy[75f0] == (1750f0, 0f0)
        @test xy[100f0] == (2000f0, 0f0)
        @test xy[125f0] == (2500f0, 0f0)       # half of out's 50 s
        @test !haskey(xy, 175f0)
        @test s.sample_times == collect(0.0:25.0:275.0)
    end

    @testset "queued vehicles line up behind each other" begin
        # "down": 37.5 m, storage 5 PCE, 360 veh/h, drawn from x = 2000 to 3000.
        # A full link holds its vehicles at 1, 0.8, …, 0.2 of the way along.
        net = chain_network()
        pop = Population()
        add_trips!(pop, net, 60; route = ["start", "up", "down", "end"], departure = 0.0)
        sim = QSim(net, pop)
        s = PositionSampler(sim; every = 1)
        down = link_id(net, "down")
        T = 300.0
        run!(sim; until = T)
        @test link_vehicle_count(sim, down) == 5
        run!(sim; until = T + 1)
        P = positions(s)
        on_down = sort([P.x[i] for i in out_rows(P, i -> P.t[i] == T && 2000 < P.x[i] <= 3000)])
        @test on_down ≈ 2000 .+ 1000 .* [0.2, 0.4, 0.6, 0.8, 1.0]
    end

    @testset "teleported persons move on the line between activities" begin
        net = bottleneck_network()
        pop = Population()
        l = link_id(net, "in")
        add_person!(pop, "w"; plans = [Plan([Activity(:home, l; x = 0.0, y = 0.0, end_time = 100.0),
                                             Leg(:walk; travel_time = 1000.0),
                                             Activity(:work, l; x = 1000.0, y = 400.0)])])
        sim = QSim(net, pop)
        s = PositionSampler(sim; every = 100)
        run!(sim; until = 2000)
        P = positions(s)
        @test all(==(out_fam(:walk)), P.family)
        @test all(==(Int32(-1)), P.id)
        k = findfirst(==(600f0), P.t)
        @test (P.x[k], P.y[k]) == (500f0, 200f0)
        @test P.t[1] == 200f0 && P.t[end] == 1100f0     # samples run before the step's departures and arrivals
    end

    @testset "counts per family match the trip events" begin
        net = grid_network(4, 4; spacing_m = 300, capacity_vph = 600)
        pop = Population()
        r1 = ["1_1>2_1", "2_1>3_1", "3_1>4_1", "4_1>4_2", "4_2>4_3"]
        r2 = ["1_4>1_3", "1_3>1_2", "1_2>2_2", "2_2>3_2"]
        add_trips!(pop, net, 40; route = r1, headway = 7.0)
        add_trips!(pop, net, 25; route = r2, departure = 30.0, headway = 3.0)
        add_trips!(pop, net, 15; route = r2, departure = 10.0, headway = 20.0, mode = :walk)
        sim = QSim(net, pop; rng = StableRNG(3))
        log = subscribe!(sim.bus, EventLog())
        tc = subscribe!(sim.bus, TripCounter())
        s = PositionSampler(sim; every = 1)
        run!(sim; until = 4000)
        P = positions(s)
        for (mode, fam) in ((:car, :car), (:walk, :walk))
            @test length(unique(P.id[P.family .== out_fam(fam)])) == departed(tc, mode)
            for t in 0.0:50.0:1500.0
                travelling = count(e -> e isa PersonDeparture && e.mode === mode && e.time < t, log.events) -
                             count(e -> e isa PersonArrival && e.mode === mode && e.time < t, log.events)
                @test count(i -> P.t[i] == t && P.family[i] == out_fam(fam), eachindex(P.t)) == travelling
            end
        end
        @test departed(tc) == arrived(tc) == 80
    end

    @testset "transit riders sit in their train; taxis report their status" begin
        net, sched = out_line()
        pop = Population()
        add_person!(pop, "rider"; plans = [Plan([Activity(:home, 1; x = 0.0, y = 0.0, end_time = 21500.0), Leg(:pt),
                                                 Activity(:work, 1; x = 10000.0, y = 0.0)])])
        sim, eng, s = let
            sim = QSim(net, pop; config = SimConfig(network_modes = Symbol[]))
            eng = TransitEngine(sim, sched; config = TransitConfig(blocking = false, capacity_scale = 0.01))
            (sim, eng, PositionSampler(sim; every = 30))
        end
        run!(sim; until = 23000)
        P = positions(s)
        riding = out_rows(P, i -> P.family[i] == out_fam(:pt_rider) && P.state[i] == 1)
        @test !isempty(riding)
        for i in riding
            j = findfirst(k -> P.t[k] == P.t[i] && P.family[k] == out_fam(:metro) && P.id[k] > 0 &&
                                   (P.x[k], P.y[k]) == (P.x[i], P.y[i]), eachindex(P.t))
            @test P.state[j] == round(UInt8, 255 / 8)          # one of 8 places taken
        end
        @test any(i -> P.family[i] == out_fam(:pt_rider) && P.state[i] == 0, eachindex(P.t))   # walking to S1

        net = bottleneck_network()
        sim = QSim(net, Population())
        taxis = TaxiFleet(net, [RideRequest(1, 100.0, link_id(net, "bottleneck"), link_id(net, "out"))]; interval = 60)
        add_taxis!(sim, taxis, [link_id(net, "in")])
        s = PositionSampler(sim; every = 10)
        run!(sim; until = 1000)
        P = positions(s)
        @test all(==(out_fam(:taxi)), P.family)
        st = [P.state[i] for i in eachindex(P.t)]
        @test st[1] == 0 && st[end] == 0
        @test unique(st) == [0x00, 0x01, 0x02]                  # free → to pickup → with passenger → free
        @test issorted(findall(==(0x01), st)) && maximum(findall(==(0x01), st)) < minimum(findall(==(0x02), st))
        k = kpis(sim, taxis, s; until = 1000)
        @test k.taxi.served == 1
        @test k.samples == length(s.sample_times) == 100
        @test k.persons == 0
    end

    @testset "file round trip and bin fill" begin
        net = bottleneck_network()
        pop = Population()
        add_trips!(pop, net, 30; route = ["in", "bottleneck", "out"], headway = 4.0)
        path = tempname() * ".pos.gz"
        sims = [QSim(net, pop) for _ in 1:2]
        mem = PositionSampler(sims[1]; every = 15)
        disk = PositionSampler(sims[2]; every = 15, path)
        foreach(sim -> run!(sim; until = 600), sims)
        close(disk)
        A, B = positions(mem), read_positions(path)
        @test !isempty(A.t)
        @test A == B
        path2 = tempname() * ".pos.gz"
        write_positions(path2, mem)
        @test read_positions(path2) == A

        sim = QSim(net, Population())
        bins = [Bin("b1", link_id(net, "in"); fill = 66.0), Bin("b2", link_id(net, "out"); fill = 0.0)]
        sys = WasteSystem(net, bins, Truck[]; generation = ProfileGeneration(Int32[], Float64[]))
        add_waste_system!(sim, sys)
        s = PositionSampler(sim; every = 60, bin_every = 300)
        run!(sim; until = 900)
        times, F = bin_fill_table(s)
        @test times == [0.0, 300.0, 600.0]
        @test F[:, 1] == [50, 0]                                # 66 of 132 kg
        csv = tempname() * ".csv"
        write_bin_fill(csv, s, bins)
        @test readlines(csv)[1:2] == ["bin,x,y,t0,t300,t600", "b1,500.0,0.0,50,50,50"]
    end

    @testset "kpis" begin
        net = bottleneck_network()
        pop = Population()
        add_trips!(pop, net, 10; route = ["in", "bottleneck", "out"], headway = 10.0)
        add_trips!(pop, net, 4; route = ["in", "out"], mode = :walk, prefix = "w")
        sim = QSim(net, pop)
        tc = subscribe!(sim.bus, TripCounter())
        lv = subscribe!(sim.bus, LinkVolumeCounter(net))
        run!(sim; until = 3600)
        k = kpis(sim, tc, lv)
        @test k.persons == 14 && k.en_route == 0
        @test k.trips.departed == 14 && k.trips.by_mode.car.arrived == 10
        @test k.trips.mode_share.walk ≈ 4 / 14
        @test k.trips.by_mode.car.mean_travel_time_min ≈ mean_travel_time(tc, :car) / 60
        @test k.vehicle_km ≈ 10 * 2.0                          # each car enters bottleneck and out, 1 km each
        @test kpis(sim, :am => tc, :pm => tc).pm == k.trips
        @test_throws ArgumentError kpis(sim, tc, tc)
    end
end
