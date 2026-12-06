# Regression tests for the shared core: controllers, qsim capacity, routing,
# synthetic population and population I/O.

function cf_ring()
    net = Network()
    for (i, (x, y)) in enumerate(((0.0, 0.0), (1000.0, 0.0), (1000.0, 500.0), (0.0, 500.0)))
        add_node!(net, "n$i", x, y)
    end
    # Free-flow crossing times: r1 100 s, r2 50 s, r3 100 s, r4 50 s.
    for (name, a, b, len) in (("r1", 1, 2, 1000), ("r2", 2, 3, 500), ("r3", 3, 4, 1000), ("r4", 4, 1, 500))
        add_link!(net, name, "n$a", "n$b"; length_m = len, freespeed_mps = 10, capacity_vph = 1.0e6, lanes = 10)
    end
    return net
end

# Pokes itself from `on_idle` whenever it has a task to hand out.
mutable struct SelfPoker <: VehicleController
    tasks::Vector{Any}
    idle_times::Vector{Float64}
    stop_ends::Vector{Float64}
end
SelfPoker(tasks) = SelfPoker(tasks, Float64[], Float64[])
function DyadAgents.on_idle(c::SelfPoker, sim, veh, t)
    push!(c.idle_times, t)
    isempty(c.tasks) && return Wait()
    poke!(sim, veh)
    return popfirst!(c.tasks)
end
DyadAgents.on_stop_end(c::SelfPoker, sim, veh, tag, t) = push!(c.stop_ends, t)

# Pokes itself on arrival, then parks.
mutable struct ArrivePoker <: VehicleController
    to::Vector{Any}
    idle_times::Vector{Float64}
end
DyadAgents.on_arrival(c::ArrivePoker, sim, veh, link, t) = poke!(sim, veh)
function DyadAgents.on_idle(c::ArrivePoker, sim, veh, t)
    push!(c.idle_times, t)
    return isempty(c.to) ? Park() : DriveTo(popfirst!(c.to))
end

@testset "core: self-poke from on_idle" begin
    @testset "a poke from on_arrival does not undo the Park that follows" begin
        sim = QSim(cf_ring(), Population())
        c = ArrivePoker(Any["r3"], Float64[])
        v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "r1", start_time = 0.0)
        run!(sim; until = 400)
        @test vehicle_state(sim, v) == :parked
        @test c.idle_times == [0.0, 150.0]
        push!(c.to, "r1")                                  # a poke wakes a parked vehicle
        poke!(sim, v)
        run!(sim; until = 800)
        @test c.idle_times == [0.0, 150.0, 400.0, 550.0]   # r4 + r1 = 150 s
        @test vehicle_state(sim, v) == :parked
    end
    @testset "later pokes still wake the vehicle" begin
        net = cf_ring()
        sim = QSim(net, Population())
        c = SelfPoker([DriveTo("r3")])
        v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "r1", start_time = 0.0)
        run!(sim; until = 500)
        @test vehicle_state(sim, v) == :idle
        @test c.idle_times == [0.0, 150.0]          # start, arrival after r2 + r3
        push!(c.tasks, DriveTo("r1"))
        poke!(sim, v)
        run!(sim; until = 1000)
        @test c.idle_times == [0.0, 150.0, 500.0, 650.0]   # r4 + r1 = 150 s
        @test vehicle_link(sim, v) == link_id(net, "r1")
    end
    @testset "a self-poke does not cut the next stop short" begin
        sim = QSim(cf_ring(), Population())
        c = SelfPoker([Stop(100; tag = :dwell)])
        add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "r1", start_time = 10.0)
        run!(sim; until = 300)
        @test c.stop_ends == [110.0]
        @test c.idle_times == [10.0, 110.0]
    end
end

# Times at which vehicles leave `link`.
cf_leave_times(log, link) = [e.time for e in log.events if e isa LinkLeave && e.link == link]

@testset "core: stacked capacity factors" begin
    @testset "factors multiply the base capacity" begin
        net = bottleneck_network(; capacity_vph = 3600, lanes = 2)
        bn = link_id(net, "bottleneck")
        sim = QSim(net, Population(); config = SimConfig(flow_capacity_factor = 0.5))
        base_storage = link_storage(sim, bn)
        @test link_capacity(sim, bn) == 3600
        push_capacity_factor!(sim, bn, :outage, 0.5)
        push_capacity_factor!(sim, bn, :double_parking, 0.5; storage = true)
        @test link_capacity(sim, bn) == 900
        @test capacity_factors(sim, bn) == [:outage => 0.5, :double_parking => 0.5]
        @test sim.queues[bn].headway == 3600 / (900 * 0.5)
        @test link_storage(sim, bn) == base_storage / 2
        push_capacity_factor!(sim, bn, :outage, 0.25)        # same key: replaced
        @test link_capacity(sim, bn) == 450
        set_link_capacity!(sim, bn, 1200)                    # new base, factors kept
        @test link_capacity(sim, bn) == 1200 * 0.25 * 0.5
        @test pop_capacity_factor!(sim, bn, :double_parking) == 0.5
        @test link_storage(sim, bn) == base_storage
        @test pop_capacity_factor!(sim, bn, :double_parking) === nothing
        @test pop_capacity_factor!(sim, bn, :outage) == 0.25
        @test link_capacity(sim, bn) == 1200
        @test isempty(capacity_factors(sim, bn))
        @test_throws ArgumentError push_capacity_factor!(sim, bn, :x, -1)
        @test_throws ArgumentError push_capacity_factor!(sim, bn, :x, Inf)
    end
    @testset "outflow follows the stacked capacity" begin
        # 3600 veh/h halved twice: one vehicle every 4 s; a closed link lets nobody out.
        net = bottleneck_network(; capacity_vph = 3600)
        bn = link_id(net, "bottleneck")
        pop = Population()
        add_trips!(pop, net, 30; route = ["in", "bottleneck", "out"], departure = 0.0)
        sim = QSim(net, pop)
        log = subscribe!(sim.bus, EventLog())
        push_capacity_factor!(sim, bn, :outage, 0.5)
        push_capacity_factor!(sim, bn, :double_parking, 0.5)
        run!(sim; until = 200)
        ex = cf_leave_times(log, bn)
        @test length(ex) >= 10
        @test all(≈(4.0), diff(ex))
        push_capacity_factor!(sim, bn, :outage, 0.0)
        n = length(cf_leave_times(log, bn))
        run!(sim; until = 400)
        @test length(cf_leave_times(log, bn)) == n
        pop_capacity_factor!(sim, bn, :outage)
        run!(sim; until = 600)
        ex = cf_leave_times(log, bn)
        @test length(ex) == 30
        @test all(≈(2.0), diff(ex[n+1:end]))
    end
    @testset "double parking keeps an outage on the same link" begin
        net = Network()
        for i in 1:4
            add_node!(net, "n$i", 100.0 * i, 0.0)
        end
        for (name, a, b) in (("a", 1, 2), ("b", 2, 3), ("c", 3, 4), ("back", 4, 1))
            add_link!(net, name, "n$a", "n$b"; length_m = 100, freespeed_mps = 10, capacity_vph = 1800)
        end
        a, b = link_id(net, "a"), link_id(net, "b")
        dep = FreightDepot("d", a; vans = 1, open = 0.0, close = 3600.0)
        demands = [FreightDemand(1, b, 1.0; open = 0, close = 3600, service_s = 100)]
        tour = FreightTour(1, Int32[1], [10.0], 0.0, 1.0, 0.0)
        sim = QSim(net, Population())
        fleet = FreightFleet(net, [dep], demands, [tour]; double_parking = true, double_parking_factor = 0.5)
        add_freight_vans!(sim, fleet)
        push_capacity_factor!(sim, b, :outage, 0.4)
        run!(sim; until = 50)                                 # van on b from t = 10 to 110
        @test capacity_factors(sim, b) == [:outage => 0.4, :double_parking => 0.5]
        @test link_capacity(sim, b) ≈ 1800 * 0.4 * 0.5
        run!(sim; until = 3600)
        @test fleet.service_start == [10.0]
        @test capacity_factors(sim, b) == [:outage => 0.4]
        @test link_capacity(sim, b) ≈ 1800 * 0.4
    end
end

# Drives to the links queued in `to`, one per wake-up.
mutable struct CfDriver <: VehicleController
    to::Vector{Any}
end
DyadAgents.on_idle(c::CfDriver, sim, veh, t) = isempty(c.to) ? Wait() : DriveTo(popfirst!(c.to))

@testset "core: one-to-all search and time left on a link" begin
    @test endswith(string(first(functionloc(eta_to!, (ETATree, Int, Float64)))), "routing.jl")
    @test endswith(string(first(functionloc(eta, (ETATree, Int)))), "routing.jl")
    net = cf_ring()
    r1, r2, r3, r4 = (link_id(net, n) for n in ("r1", "r2", "r3", "r4"))
    sim = QSim(net, Population())
    v = add_dynamic_vehicle!(sim, CfDriver(Any["r4"]), DEFAULT_CAR; start_link = "r1", start_time = 0.0)
    @test time_left_on_link(sim, v) == 0.0                # idle before its start
    # Enters r2 at 0 (50 s), r3 at 50 (100 s), r4 at 150 (50 s).
    step!(sim, 80)
    @test vehicle_link(sim, v) == r3
    @test time_left_on_link(sim, v) == 70.0               # entered r3 at 50, 100 s to cross
    tree = ETATree(net)
    eta_to!(tree, r1, sim_time(sim))
    @test eta(tree, r3) == 150.0                          # r4 + r1
    @test eta(tree, sim, v) == 220.0
    run!(sim; until = 300)
    @test vehicle_state(sim, v) == :idle
    @test time_left_on_link(sim, v) == 0.0
    @test eta(tree, sim, v) == eta(tree, r4) == 100.0
end

# Every 60 s, hands each idle vehicle its next queued task; vehicles only
# act on tasks handed out (`ready`).
mutable struct CfDispatch{P} <: VehicleController
    queued::Dict{Int32,Vector{Any}}
    ready::Dict{Int32,Vector{Any}}
    sent::Vector{Float64}
end
CfDispatch{P}() where {P} = CfDispatch{P}(Dict{Int32,Vector{Any}}(), Dict{Int32,Vector{Any}}(), Float64[])
DyadAgents.tick_phase(::CfDispatch{P}) where {P} = P
DyadAgents.wants_tick(::CfDispatch) = true
DyadAgents.tick_interval(::CfDispatch) = 60.0
function DyadAgents.tick!(c::CfDispatch, sim, t)
    for (v, q) in c.queued
        (vehicle_state(sim, v) == :idle && isempty(c.ready[v]) && !isempty(q)) || continue
        push!(c.ready[v], popfirst!(q))
        push!(c.sent, t)
        poke!(sim, v)
    end
end
DyadAgents.on_idle(c::CfDispatch, sim, veh, t) = isempty(c.ready[veh]) ? Wait() : popfirst!(c.ready[veh])

@testset "core: tick phase" begin
    # A 120 s stop from t = 0 ends exactly on the 120 s tick.
    function dispatch_time(P)
        sim = QSim(cf_ring(), Population())
        log = subscribe!(sim.bus, EventLog())
        c = CfDispatch{P}()
        v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "r1", start_time = 0.0)
        c.ready[v] = Any[Stop(120)]
        c.queued[v] = Any[DriveTo("r3")]
        run!(sim; until = 600)
        return c.sent, [e.time for e in log.events if e isa VehicleEntersTraffic]
    end
    @test dispatch_time(:start) == ([180.0], [180.0])
    @test dispatch_time(:after_wakeups) == ([120.0], [120.0])
    @test tick_phase(every(CfDispatch{:after_wakeups}(), 30)) == :after_wakeups
    sim = QSim(cf_ring(), Population())
    @test_throws ArgumentError add_controller!(sim, CfDispatch{:later}())
end

@testset "core: services take zones typed as Zone" begin
    rng = StableRNG(1)
    net = cf_ring()
    notzones = [(id = "z", population = 10, jobs = 10.0)]
    @test_throws MethodError generate_freight_demand(notzones; rng)
    @test_throws MethodError poisson_incidents(notzones; rng)
    @test_throws MethodError synthetic_ride_requests(notzones, 1; rng, network = net)
    z = [Zone("z"; population = 10_000, jobs = 5_000, workers = 0, home_links = [1, 2, 3])]
    @test generate_freight_demand(z; rng) isa Vector{FreightDemand}
end

@testset "core: activities only on links every activity mode can use" begin
    net = Network()
    for (i, x) in enumerate((0.0, 100.0, 200.0))
        add_node!(net, "n$i", x, 0.0)
    end
    road = add_link!(net, "road", "n1", "n2"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000,
                     modes = (:car, :walk))
    rail = add_link!(net, "rail", "n2", "n3"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000,
                     modes = (:rail,))
    path = add_link!(net, "path", "n3", "n2"; length_m = 100, freespeed_mps = 10, capacity_vph = 1000,
                     modes = (:walk,))
    z = [Zone("Z"; population = 300, jobs = 100, workers = 150, home_links = [road, rail, path],
              home_weights = [1.0, 50.0, 50.0])]
    acts(pop) = [e.link for p in pop.persons for e in selected_plan(p).elements if e isa Activity]
    pop = generate_population(z, Gateway[], net, SynthPopConfig(); rng = StableRNG(5))
    @test !isempty(acts(pop))
    @test all(==(road), acts(pop))
    walkers = generate_population(z, Gateway[], net, SynthPopConfig(activity_modes = [:walk]); rng = StableRNG(5))
    @test Set(acts(walkers)) == Set([road, path])
    @test_throws ArgumentError generate_population(z, Gateway[], net, SynthPopConfig(activity_modes = [:bus]);
                                                   rng = StableRNG(5))
end

@testset "core: population JSON, gzip-compressed" begin
    net = bottleneck_network()
    pop = Population()
    add_trips!(pop, net, 3; route = ["in", "bottleneck", "out"], departure = 100.0, headway = 10.0)
    dir = mktempdir()
    gz = write_population_json(joinpath(dir, "pop.json.gz"), pop, net)
    @test read(gz)[1:2] == [0x1f, 0x8b]
    plain = write_population_json(joinpath(dir, "pop.json"), pop, net)
    @test read(plain)[1] == UInt8('{')
    a, b = read_population_json(gz, net), read_population_json(plain, net)
    @test num_persons(a) == num_persons(b) == 3
    @test [selected_plan(p).elements[1].end_time for p in a.persons] == [100.0, 110.0, 120.0]
    @test [selected_plan(p).elements[2].route for p in a.persons] == [selected_plan(p).elements[2].route for p in b.persons]
end

@testset "core: Lisbon sample has no activity off the car and walk network" begin
    dir = joinpath(@__DIR__, "..", "scenarios", "lisbon")
    gz = joinpath(dir, "population", "lisbon_10pct.json.gz")
    net = read_network_csv(joinpath(dir, "network", "nodes.csv.gz"), joinpath(dir, "network", "links.csv.gz"))
    gw = DyadAgents.CSV.File(joinpath(dir, "network", "gateways.csv"); types = String)
    gateway_links = Set(link_id(net, l) for r in gw for l in (r.entry_link, r.exit_link))
    pop = read_population_json(gz, net)
    @test num_persons(pop) == 86_821
    off = 0
    for p in pop.persons, e in selected_plan(p).elements
        e isa Activity && !(e.link in gateway_links) || continue
        l = net.links[e.link]
        off += !(hasmode(l, :car) && hasmode(l, :walk))
    end
    @test off == 0
end
