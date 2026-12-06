using DyadAgents: Every

# Plays a fixed list of tasks per vehicle, cycling when `cycle`, then retires.
mutable struct Script <: VehicleController
    tasks::Vector{Any}
    cycle::Bool
    pos::Dict{Int32,Int}
    arrivals::Vector{Tuple{Float64,Int32}}
    stop_ends::Vector{Tuple{Float64,Symbol}}
    idle_calls::Int
end
Script(tasks; cycle = false) = Script(tasks, cycle, Dict{Int32,Int}(), [], [], 0)

function DyadAgents.on_idle(c::Script, sim, veh, t)
    c.idle_calls += 1
    i = get(c.pos, veh, 0) + 1
    if i > length(c.tasks)
        c.cycle || return Retire()
        i = 1
    end
    c.pos[veh] = i
    return c.tasks[i]
end
DyadAgents.on_arrival(c::Script, sim, veh, link, t) = push!(c.arrivals, (t, link))
DyadAgents.on_stop_end(c::Script, sim, veh, tag, t) = push!(c.stop_ends, (t, tag))

function ring_network()
    net = Network()
    for (i, (x, y)) in enumerate(((0.0, 0.0), (1000.0, 0.0), (1000.0, 500.0), (0.0, 500.0)))
        add_node!(net, "n$i", x, y)
    end
    for (name, a, b, len) in (("r1", 1, 2, 1000), ("r2", 2, 3, 500), ("r3", 3, 4, 1000), ("r4", 4, 1, 500))
        add_link!(net, name, "n$a", "n$b"; length_m = len, freespeed_mps = 10, capacity_vph = 1.0e6, lanes = 10)
    end
    return net
end

ctrl_events(log, T) = [e for e in log.events if e isa T]

@testset "shuttle: free-flow times plus dwell" begin
    net = ring_network()
    r1, r3 = link_id(net, "r1"), link_id(net, "r3")
    sim = QSim(net, Population())
    log = subscribe!(sim.bus, EventLog())
    c = Script([DriveTo("r3"), Stop(60; tag = :at_b), DriveTo(r1), Stop(60; tag = :at_a)]; cycle = true)
    v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "r1", start_time = 0.0)
    @test v == 1
    @test dynamic_vehicles(sim) == [v]
    # r2 + r3 = 50 + 100 s out, r4 + r1 = 50 + 100 s back, 60 s dwell at each end.
    step!(sim, 100)
    @test vehicle_state(sim, v) == :driving
    @test vehicle_link(sim, v) == r3
    @test vehicle_route(sim, v) == [r3]
    step!(sim, 60)
    @test vehicle_state(sim, v) == :stopped
    @test vehicle_link(sim, v) == r3
    run!(sim; until = 900)
    @test c.arrivals == [(150.0, r3), (360.0, r1), (570.0, r3), (780.0, r1)]
    @test c.stop_ends == [(210.0, :at_b), (420.0, :at_a), (630.0, :at_b), (840.0, :at_a)]
    @test [(e.time, e.tag) for e in ctrl_events(log, VehicleArrivesStop)] ==
          [(150.0, :at_b), (360.0, :at_a), (570.0, :at_b), (780.0, :at_a)]
    @test [e.time for e in ctrl_events(log, VehicleDepartsStop)] == [210.0, 420.0, 630.0, 840.0]
    @test [(e.time, net.links[e.link].name) for e in ctrl_events(log, LinkEnter)][1:4] ==
          [(0.0, "r2"), (50.0, "r3"), (210.0, "r4"), (260.0, "r1")]
    @test all(e -> e.person == 0 && e.vehicle == v, ctrl_events(log, VehicleEntersTraffic))
end

@testset "a stopped vehicle does not block the lane" begin
    net = bottleneck_network(; capacity_vph = 3600, lanes = 1)
    bn = link_id(net, "bottleneck")
    pop = Population()
    add_trips!(pop, net, 20; route = ["in", "bottleneck", "out"], departure = 1.0, headway = 1.0)
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    log = subscribe!(sim.bus, EventLog())
    c = Script([DriveTo("bottleneck"), Stop(600), DriveTo("out")])
    v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "in")
    step!(sim, 300)
    @test vehicle_state(sim, v) == :stopped
    @test link_vehicle_count(sim, bn) == 0
    @test link_occupancy(sim, bn) == 0.0
    run!(sim)
    # Person k leaves at k and crosses bottleneck (100 s) and out (50 s) unhindered.
    @test [e.time for e in log.events if e isa PersonArrival] == 151.0:1.0:170.0
    @test c.arrivals == [(100.0, bn), (750.0, link_id(net, "out"))]
    @test vehicle_state(sim, v) == :retired
    @test is_finished(sim)
end

@testset "dynamic vehicles share queues with persons" begin
    net = Network()
    for (name, x, y) in (("a", -1000.0, 500.0), ("b", -1000.0, -500.0), ("m", 0.0, 0.0),
                         ("x", 1000.0, 0.0), ("y", 2000.0, 0.0))
        add_node!(net, name, x, y)
    end
    add_link!(net, "fa", "a", "m"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600)
    add_link!(net, "fb", "b", "m"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600)
    add_link!(net, "bn", "m", "x"; length_m = 1000, freespeed_mps = 10, capacity_vph = 3600, lanes = 100)
    add_link!(net, "out", "x", "y"; length_m = 1000, freespeed_mps = 10, capacity_vph = 1.0e7, lanes = 100)
    bn = link_id(net, "bn")
    pop = Population()
    add_trips!(pop, net, 50; route = ["fa", "bn", "out"])
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf), rng = StableRNG(3))
    exits = Tuple{Float64,Int32}[]
    subscribe!(sim.bus, e -> e isa LinkLeave && e.link == bn && push!(exits, (e.time, e.vehicle)))
    c = Script([DriveTo("out")])
    vs = [add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "fb") for _ in 1:50]
    @test vs == 51:100
    run!(sim)
    # Each feeder releases one vehicle per second, so the bottleneck queue
    # holds one person and one dynamic vehicle per second of arrivals.
    @test first.(exits) == 100.0:1.0:199.0
    @test all(k -> count(>(50), last.(exits[2k-1:2k])) == 1, 1:50)
    @test all(v -> vehicle_state(sim, v) == :retired, vs)

    # PCE 2 vehicles take two flow slots each.
    net2 = bottleneck_network(; capacity_vph = 3600, lanes = 1000)
    bn2 = link_id(net2, "bottleneck")
    sim2 = QSim(net2, Population(); config = SimConfig(; stuck_time = Inf))
    log2 = subscribe!(sim2.bus, EventLog())
    truck = VehicleType(:truck; pce = 2.0)
    for _ in 1:10
        add_dynamic_vehicle!(sim2, Script([DriveTo("out")]), truck; start_link = "in")
    end
    run!(sim2)
    @test [e.time for e in log2.events if e isa LinkLeave && e.link == bn2] == 100.0:2.0:118.0
end

mutable struct Dispatcher <: VehicleController
    dest::String
    go::Bool
    sent::Set{Int32}
    poke_at::Float64
    fleet::Vector{Int32}
    ticks::Vector{Float64}
end
Dispatcher(dest; poke_at = Inf) = Dispatcher(dest, false, Set{Int32}(), poke_at, Int32[], Float64[])
function DyadAgents.on_idle(c::Dispatcher, sim, veh, t)
    (c.go && !(veh in c.sent)) || return Wait()
    push!(c.sent, veh)
    return DriveTo(c.dest)
end
DyadAgents.wants_tick(c::Dispatcher) = isfinite(c.poke_at)
function DyadAgents.tick!(c::Dispatcher, sim, t)
    push!(c.ticks, t)
    if t >= c.poke_at && !c.go
        c.go = true
        foreach(v -> poke!(sim, v), c.fleet)
    end
end

@testset "poke! wakes a waiting vehicle" begin
    net = bottleneck_network()
    sim = QSim(net, Population())
    log = subscribe!(sim.bus, EventLog())
    c = Dispatcher("out")
    v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "in")
    step!(sim, 1000)
    @test sim_time(sim) == 1000.0
    @test vehicle_state(sim, v) == :idle
    @test isempty(ctrl_events(log, VehicleEntersTraffic))
    c.go = true
    poke!(sim, v)
    poke!(sim, v)
    run!(sim)
    @test [e.time for e in ctrl_events(log, VehicleEntersTraffic)] == [1000.0]
    @test [e.time for e in ctrl_events(log, VehicleLeavesTraffic)] == [1150.0]
    @test vehicle_link(sim, v) == link_id(net, "out")

    # A dispatcher's tick! pokes its fleet: they depart in that same step.
    sim2 = QSim(net, Population())
    log2 = subscribe!(sim2.bus, EventLog())
    d = every(Dispatcher("out"; poke_at = 120.0), 60.0)
    append!(d.inner.fleet, [add_dynamic_vehicle!(sim2, d, DEFAULT_CAR; start_link = "in") for _ in 1:2])
    run!(sim2; until = 1000)
    @test [e.time for e in ctrl_events(log2, VehicleEntersTraffic)] == [120.0, 120.0]
    @test vehicle_state(sim2, d.inner.fleet[1]) == :idle
end

@testset "reroute! changes the destination en route" begin
    net = Network()
    for (name, x, y) in (("z", -100.0, 0.0), ("s", 0.0, 0.0), ("m", 1000.0, 0.0), ("p", 1400.0, 300.0),
                         ("q", 1640.0, -480.0))
        add_node!(net, name, x, y)
    end
    add_link!(net, "start", "z", "s"; length_m = 100, freespeed_mps = 10, capacity_vph = 1800)
    add_link!(net, "stem", "s", "m"; length_m = 1000, freespeed_mps = 10, capacity_vph = 1800)
    add_link!(net, "left", "m", "p"; length_m = 500, freespeed_mps = 10, capacity_vph = 1800)
    add_link!(net, "right", "m", "q"; length_m = 800, freespeed_mps = 10, capacity_vph = 1800)
    stem, left, right = link_id(net, "stem"), link_id(net, "left"), link_id(net, "right")
    for (target, arrival) in (("right", (180.0, right)), ("stem", (100.0, stem)), (nothing, (150.0, left)))
        sim = QSim(net, Population())
        c = Script([DriveTo("left")])
        v = add_dynamic_vehicle!(sim, c, DEFAULT_CAR; start_link = "start")
        step!(sim, 50)
        @test vehicle_route(sim, v) == [stem, left]
        if target !== nothing
            reroute!(sim, v, target)
            @test vehicle_route(sim, v)[end] == link_id(net, target)
        end
        run!(sim)
        @test c.arrivals == [arrival]
    end
    sim = QSim(net, Population())
    v = add_dynamic_vehicle!(sim, Script([DriveTo("left")]), DEFAULT_CAR; start_link = "start")
    @test_throws ArgumentError reroute!(sim, v, "right")
    step!(sim, 10)
    @test_throws ArgumentError reroute!(sim, v, "right"; route = [left, right])
    @test_throws ArgumentError reroute!(sim, v, "start")
end

@testset "priority vehicles bypass the queue" begin
    net = bottleneck_network(; capacity_vph = 3600, lanes = 1000)
    bn = link_id(net, "bottleneck")
    pop = Population()
    add_trips!(pop, net, 200; route = ["in", "bottleneck", "out"])
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    log = subscribe!(sim.bus, EventLog())
    amb = add_dynamic_vehicle!(sim, Script([DriveTo("out")]), VehicleType(:ambulance; priority = true);
                               start_link = "in", start_time = 10.0)
    car = add_dynamic_vehicle!(sim, Script([DriveTo("out")]), DEFAULT_CAR; start_link = "in", start_time = 10.0)
    run!(sim)
    arr = Dict(e.vehicle => e.time for e in ctrl_events(log, VehicleLeavesTraffic) if e.vehicle in (amb, car))
    # Free flow: 100 s on the bottleneck plus 50 s on out, from t = 10.
    @test arr[amb] == 160.0
    # Behind 200 persons draining at 1 per second from t = 100.
    @test arr[car] == 350.0
    leaves = [(e.time, e.vehicle) for e in log.events if e isa LinkLeave && e.link == bn]
    @test [t for (t, v) in leaves if v <= 200] == 100.0:1.0:299.0
    @test (110.0, amb) in leaves
    @test is_finished(sim)
end

mutable struct Ticking <: VehicleController
    on::Bool
    times::Vector{Float64}
end
DyadAgents.wants_tick(c::Ticking) = c.on
DyadAgents.tick!(c::Ticking, sim, t) = push!(c.times, t)

@testset "tick! only when opted in" begin
    net = bottleneck_network()
    sim = QSim(net, Population())
    minute = every(Ticking(true, Float64[]), 60.0)
    @test minute isa Every
    always = Ticking(true, Float64[])
    never = Ticking(false, Float64[])
    add_dynamic_vehicle!(sim, minute, DEFAULT_CAR; start_link = "in")
    add_dynamic_vehicle!(sim, minute, DEFAULT_CAR; start_link = "in")
    add_dynamic_vehicle!(sim, never, DEFAULT_CAR; start_link = "in")
    run!(sim; until = 600)
    @test minute.inner.times == 0.0:60.0:540.0
    @test isempty(never.times)
    add_controller!(sim, always)
    add_controller!(sim, always)
    run!(sim; until = 700)
    @test always.times == 600.0:1.0:699.0
    @test minute.inner.times == 0.0:60.0:660.0
    @test length(sim.tickers) == 2

    plain = QSim(net, Population())
    add_dynamic_vehicle!(plain, Ticking(false, Float64[]), DEFAULT_CAR; start_link = "in")
    @test isempty(plain.tickers)
end

# Random destinations with stops; reports each stop end as a domain event.
struct Rover <: VehicleController
    rng::StableRNG
    nlinks::Int
    legs::Dict{Int32,Int}
end
function DyadAgents.on_idle(c::Rover, sim, veh, t)
    n = get(c.legs, veh, 0)
    n >= 8 && return Park()
    c.legs[veh] = n + 1
    return isodd(n) ? Stop(rand(c.rng, 10:60); tag = :service) : DriveTo(rand(c.rng, 1:c.nlinks))
end
DyadAgents.on_stop_end(c::Rover, sim, veh, tag, t) =
    emit!(sim, ControllerEvent(t, veh, :served, (n = c.legs[veh], link = vehicle_link(sim, veh))))

@testset "determinism with dynamic vehicles" begin
    function run_log(seed)
        net = grid_network(4, 4; capacity_vph = 400)
        pop = grid_demand(net, 200; rng = StableRNG(11), spread = 600.0)
        sim = QSim(net, pop; config = SimConfig(; stuck_time = 20.0), rng = StableRNG(seed))
        log = subscribe!(sim.bus, EventLog())
        rover = Rover(StableRNG(7), num_links(net), Dict{Int32,Int}())
        for k in 1:30
            add_dynamic_vehicle!(sim, rover, DEFAULT_CAR; start_link = k, start_time = 7 * 3600.0 + 20k)
        end
        run!(sim)
        return sim, log
    end
    (s1, a), (_, b), (_, c) = run_log(42), run_log(42), run_log(43)
    @test a.events == b.events
    @test a.events != c.events
    @test count(e -> e isa ControllerEvent && e.kind === :served, a.events) == 30 * 4
    @test all(v -> vehicle_state(s1, v) == :parked, dynamic_vehicles(s1))
    @test issorted(event_time.(a.events))
    io = IOBuffer()
    write_events_csv(io, a; network = s1.network, population = s1.population)
    @test occursin("kind=served", String(take!(io)))
end

@testset "controller argument checks" begin
    net = bottleneck_network()
    @test_throws ArgumentError Stop(Inf)
    @test_throws ArgumentError Stop(-1)
    @test_throws ArgumentError every(Ticking(true, Float64[]), 0)
    sim = QSim(net, Population())
    bad = Script([DriveTo("out"; route = [1, 3])])
    add_dynamic_vehicle!(sim, bad, DEFAULT_CAR; start_link = "in")
    @test_throws ArgumentError run!(sim)
    sim = QSim(net, Population())
    @test_throws ArgumentError add_dynamic_vehicle!(sim, bad, :bus; start_link = "in")
    loop = Script([DriveTo("in")]; cycle = true)
    add_dynamic_vehicle!(sim, loop, DEFAULT_CAR; start_link = "in")
    @test_throws ErrorException run!(sim)
end

@testset "plan-only runs keep their speed" begin
    function bottleneck_time(n)
        net = bottleneck_network(; capacity_vph = 36_000, lanes = 1000)
        pop = Population()
        add_trips!(pop, net, n; route = ["in", "bottleneck", "out"])
        sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
        trips = subscribe!(sim.bus, TripCounter())
        t = @elapsed run!(sim)
        return t, arrived(trips)
    end
    bottleneck_time(1000)
    t, n = bottleneck_time(100_000)
    @test n == 100_000
    @test t < 0.5
end

# The worked example of docs/controllers.md.
struct Request
    time::Float64   # when the customer calls
    from::String    # pickup link
    to::String      # drop-off link
end

mutable struct TaxiDispatch <: VehicleController
    requests::Vector{Request}               # future calls, sorted by time
    open::Vector{Request}                   # called, not yet assigned
    tasks::Dict{Int32,Vector{VehicleTask}}  # vehicle => its remaining tasks
    fleet::Vector{Int32}
end
TaxiDispatch(requests) = TaxiDispatch(requests, Request[], Dict(), Int32[])

# Every minute: collect new calls and hand each to an idle taxi.
function DyadAgents.tick!(c::TaxiDispatch, sim, t)
    while !isempty(c.requests) && c.requests[1].time <= t
        push!(c.open, popfirst!(c.requests))
    end
    for v in c.fleet
        isempty(c.open) && break
        vehicle_state(sim, v) == :idle && isempty(get(c.tasks, v, VehicleTask[])) || continue
        r = popfirst!(c.open)
        c.tasks[v] = [DriveTo(r.from), Stop(30; tag = :pickup), DriveTo(r.to), Stop(30; tag = :dropoff)]
        emit!(sim, ControllerEvent(t, v, :assigned, (called = r.time,)))
        poke!(sim, v)
    end
end

DyadAgents.on_idle(c::TaxiDispatch, sim, v, t) =
    isempty(get(c.tasks, v, VehicleTask[])) ? Wait() : popfirst!(c.tasks[v])

DyadAgents.on_stop_end(c::TaxiDispatch, sim, v, tag, t) =
    emit!(sim, ControllerEvent(t, v, tag, (link = vehicle_link(sim, v),)))

@testset "docs example: taxi dispatch" begin
    net = bottleneck_network()
    sim = QSim(net, Population())
    log = subscribe!(sim.bus, EventLog())
    taxis = every(TaxiDispatch([Request(100.0, "bottleneck", "out")]), 60.0)
    push!(taxis.inner.fleet, add_dynamic_vehicle!(sim, taxis, DEFAULT_CAR; start_link = "in"))
    run!(sim; until = 3600)
    @test [(e.time, e.kind) for e in log.events if e isa ControllerEvent] ==
          [(120.0, :assigned), (250.0, :pickup), (330.0, :dropoff)]
    @test [e.time for e in log.events if e isa VehicleArrivesStop] == [220.0, 300.0]
    @test vehicle_state(sim, taxis.inner.fleet[1]) == :idle
end
