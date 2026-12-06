using DyadAgents: VehicleController

# Emits a ControllerEvent `kind` with `(kg = …)` at each given time.
mutable struct ScriptedEmitter <: VehicleController
    times::Vector{Float64}
    kgs::Vector{Float64}
    kind::Symbol
end
DyadAgents.wants_tick(::ScriptedEmitter) = true
function DyadAgents.tick!(e::ScriptedEmitter, sim, t)
    while !isempty(e.times) && e.times[1] <= t
        popfirst!(e.times)
        emit!(sim, ControllerEvent(t, 0, e.kind, (kg = popfirst!(e.kgs),)))
    end
end

# Physics whose readback "y" is the input "u" it last stepped with.
echo_physics() = MockPhysics((out, inp, t, Δt) -> (out["y"] = get(inp, "u", -1.0)); outputs = Dict("y" => 0.0))

# Two persons on the bottleneck corridor; zones: "in" = 1, "out" = 2, "bottleneck" outside.
function two_walkers()
    net = bottleneck_network()
    pop = Population()
    i, b, o = link_id(net, "in"), link_id(net, "bottleneck"), link_id(net, "out")
    add_person!(pop, "a"; plans = [Plan([Activity(:home, i; end_time = 100.0), Leg(:walk; travel_time = 50.0),
                                         Activity(:work, o; max_duration = 200.0), Leg(:walk; travel_time = 200.0),
                                         Activity(:home, i)])])
    add_person!(pop, "b"; plans = [Plan([Activity(:home, b)])])
    zone = zeros(Int, num_links(net)); zone[i] = 1; zone[o] = 2
    return net, pop, zone
end

# Commuters between random grid links, car out and car or walk back.
function grid_commuters(net, n; rng)
    pop = Population()
    nl = num_links(net)
    for k in 1:n
        r1 = Int32[rand(rng, 1:nl)]
        for _ in 1:rand(rng, 2:6)
            l = net.links[r1[end]]
            push!(r1, rand(rng, [m for m in outlinks(net, l.to) if net.links[m].to != l.from]))
        end
        back = rand(rng) < 0.4 ? Leg(:walk) : Leg(:car; route = vcat(r1[end], reverse_route(net, r1)))
        plan = Plan([Activity(:home, r1[1]; end_time = 7 * 3600 + 3600 * rand(rng)), Leg(:car; route = r1),
                     Activity(:work, r1[end]; max_duration = 1800 + 3600 * rand(rng)), back,
                     Activity(:home, back.mode === :walk ? r1[1] : back.route[end])])
        add_person!(pop, "c$k"; plans = [plan])
    end
    return pop
end

# The reverse of a grid route: the opposite link of each, in reverse order.
reverse_route(net, r) = Int32[link_between(net, net.links[l].to, net.links[l].from) for l in reverse(r)]

# Zone of each grid link by its upstream node: x < 400 m is zone 1, else 2.
grid_zones(net) = [net.nodes[l.from].x < 400 ? 1 : 2 for l in net.links]

# Independent recount from the simulation's agent states (where in its plan each agent is).
function recount(sim, zone, nz; travellers)
    c = zeros(Int, nz)
    for p in sim.population.persons
        isempty(p.plans) && continue
        a = sim.agents[p.id]
        els = selected_plan(p).elements
        st = agent_state(sim, p.id)
        e = els[a.elem]
        if e isa Activity
            z = zone[e.link]
        elseif travellers === :origin
            z = zone[els[a.elem-1].link]
        else
            z = 0
        end
        z > 0 && (c[z] += 1)
    end
    return c
end

@testset "coupling: exchange order and lag" begin
    net = bottleneck_network()
    sim = QSim(net, Population())
    seen = Tuple{Float64,Float64}[]          # (t at readback, value read)
    calls = Tuple{Float64,Float64}[]         # (t0, t1) given to the getter
    spec = CouplingSpec(inputs = [CouplingInput("u", (s, t0, t1) -> (push!(calls, (t0, t1)); t1 / 100))],
                        readbacks = [CouplingReadback("y", (s, v, t) -> push!(seen, (t, v)))])
    phys = echo_physics()
    c = run_cosim!(Cosim(sim, spec; Δt = 300), phys; until = 1000)
    @test length(c.log) == 4
    @test c.log.t == [0.0, 300.0, 600.0, 900.0]
    @test calls == [(0.0, 300.0), (300.0, 600.0), (600.0, 900.0), (900.0, 1000.0)]
    # read, write, step, at the physics time of the exchange start
    @test phys.calls == [(op, t) for t in (0.0, 300.0, 600.0, 900.0) for op in (:read, :write, :step)]
    @test phys.t == 1000.0
    # the readback at an exchange is the input the physics stepped with just before
    @test seen == [(0.0, 0.0), (300.0, 3.0), (600.0, 6.0), (900.0, 9.0)]
    @test cosim_series(c.log, "u") == [3.0, 6.0, 9.0, 10.0]
    @test cosim_series(c.log, "y") == [0.0, 3.0, 6.0, 9.0]
    @test all(>=(0), c.log.wall_agents) && all(>=(0), c.log.wall_physics)
    io = IOBuffer(); write_cosim_csv(io, c.log)
    lines = split(String(take!(io)), '\n'; keepempty = false)
    @test lines[1] == "t,wall_agents,wall_physics,y,u" && length(lines) == 5
    @test_throws ArgumentError Cosim(sim, spec; Δt = 0)
end

@testset "coupling: interval averages" begin
    # event rate: 600 + 1200 kg in [0, 300), 300 kg in [300, 600), nothing after
    net, pop, zone = two_walkers()
    sim = QSim(net, pop)
    add_controller!(sim, ScriptedEmitter([100.0, 250.0, 400.0], [600.0, 1200.0, 300.0], :truck_unload))
    sub(x) = subscribe!(sim.bus, x)
    kg = sub(EventRate(:truck_unload, :kg))
    n = sub(EventRate(:truck_unload))
    pc_o = sub(PresenceCounter(pop, zone, 2; travellers = :origin))
    pc_n = sub(PresenceCounter(pop, zone, 2; travellers = :none))
    spec = CouplingSpec(inputs = [CouplingInput("m", (s, a, b) -> rate!(kg, a, b)),
                                  CouplingInput("n", (s, a, b) -> rate!(n, a, b)),
                                  CouplingInput("N_origin", (s, a, b) -> mean_presence!(pc_o, a, b)),
                                  CouplingInput("N_none", (s, a, b) -> mean_presence!(pc_n, a, b))])
    c = run_cosim!(Cosim(sim, spec; Δt = 300), MockPhysics((o, i, t, d) -> nothing); until = 900)
    @test cosim_series(c.log, "m") ≈ [6.0, 1.0, 0.0]
    @test cosim_series(c.log, "n") ≈ [2 / 300, 1 / 300, 0.0]
    @test kg.total == 2100.0
    # a: home (zone 1) until 100, walks 50 s, work (zone 2) 150–350, walks 200 s, home from 550
    @test cosim_series(c.log, "N_origin") ≈ [[150, 150] ./ 300, [50, 250] ./ 300, [1.0, 0.0]]
    @test cosim_series(c.log, "N_none") ≈ [[100, 150] ./ 300, [50, 50] ./ 300, [1.0, 0.0]]
    @test people_accounted(pc_o) == (zones = 1, outside = 1, travelling = 0, lost = 0, total = 2)
end

@testset "coupling: interval sampler" begin
    sim = QSim(bottleneck_network(), Population())
    s = add_controller!(sim, IntervalSampler((sim, t) -> [t, 1.0], 60.0))
    step!(sim, 300)
    @test mean_sample!(s, [0.0, 0.0]) == [120.0, 1.0]     # samples at 0, 60, …, 240
    @test mean_sample!(s, [0.0, 0.0]) == [0.0, 0.0]
end

@testset "coupling: zone capacity rule (outage push/pop)" begin
    net = grid_network(4, 2; spacing_m = 200)
    sim = QSim(net, Population())
    zone = grid_zones(net)
    links = [findall(==(z), zone) for z in 1:2]
    log = subscribe!(sim.bus, EventLog())
    l1 = links[1][1]
    push_capacity_factor!(sim, l1, :double_parking, 0.5)
    rule = ZoneCapacityRule(links, l -> 0.25; key = :outage, trigger = v -> v < 9000)
    base = [net.links[l].capacity_vph for l in 1:num_links(net)]

    @test apply_rule!(rule, sim, [8000.0, 9800.0], 0.0) == [1]
    @test apply_rule!(rule, sim, [8500.0, 9800.0], 300.0) == Int[]      # no change: idempotent
    @test capacity_factors(sim, l1) == [:double_parking => 0.5, :outage => 0.25]
    @test all(link_capacity(sim, l) ≈ 0.25 * base[l] for l in links[1] if l != l1)
    @test all(link_capacity(sim, l) == base[l] for l in links[2])
    @test active_zones(rule) == [1]

    @test apply_rule!(rule, sim, [9500.0, 8000.0], 600.0) == [1, 2]
    @test capacity_factors(sim, l1) == [:double_parking => 0.5]
    @test all(link_capacity(sim, l) == base[l] for l in links[1] if l != l1)
    @test all(capacity_factors(sim, l) == [:outage => 0.25] for l in links[2])
    @test apply_rule!(rule, sim, [9500.0, 9500.0], 900.0) == [2]
    @test all(isempty(capacity_factors(sim, l)) for l in links[2])
    @test rule.changes == [(0.0, 1, true), (600.0, 1, false), (600.0, 2, true), (900.0, 2, false)]
    kinds = [(e.kind, e.data.zone) for e in log.events if e isa ControllerEvent]
    @test kinds == [(:outage_start, 1), (:outage_end, 1), (:outage_start, 2), (:outage_end, 2)]
    @test_throws DimensionMismatch apply_rule!(rule, sim, [1.0], 0.0)

    # driven by a physics readback through the loop: dip below threshold in [600, 1500)
    sim2 = QSim(net, Population())
    rule2 = ZoneCapacityRule(links, l -> 0.5; trigger = v -> v < 9000)
    volt = MockPhysics((o, i, t, Δt) -> (o["v"] = 600 <= t + Δt < 1500 ? [8000.0, 9900.0] : [9900.0, 9900.0]);
                       outputs = Dict("v" => [9900.0, 9900.0]))
    active = Bool[]
    spec = CouplingSpec(inputs = [CouplingInput("probe", (s, a, b) -> (push!(active, !isempty(capacity_factors(s, l1))); 0.0))],
                        readbacks = [CouplingReadback("v", rule2)])
    run_cosim!(Cosim(sim2, spec; Δt = 300), volt; until = 2400)
    @test active == [false, false, true, true, true, false, false, false]
    @test rule2.changes == [(600.0, 1, true), (1500.0, 1, false)]
end

@testset "coupling: presence on a toy population, conservation" begin
    net = grid_network(4, 4; spacing_m = 200, capacity_vph = 600)
    pop = grid_commuters(net, 300; rng = StableRNG(5))
    zone = grid_zones(net)
    for travellers in (:origin, :none)
        sim = QSim(net, pop; rng = StableRNG(1))
        pc = subscribe!(sim.bus, PresenceCounter(pop, zone, 2; travellers))
        snaps = Tuple{Vector{Int},Vector{Int},NamedTuple,Int}[]
        spec = CouplingSpec(inputs = [CouplingInput("N", (s, a, b) -> mean_presence!(pc, a, b)),
                                      CouplingInput("snap", function (s, a, b)
                                          push!(snaps, (presence(pc), recount(s, zone, 2; travellers), people_accounted(pc),
                                                        agents_en_route(s)))
                                          return sum(presence(pc))
                                      end)])
        run_cosim!(Cosim(sim, spec; Δt = 300), MockPhysics((o, i, t, d) -> nothing); until = 14 * 3600)
        @test all(s[1] == s[2] for s in snaps)                         # matches the agents' own state
        @test all(s[3].total == 300 for s in snaps)                    # nobody created or lost
        if travellers === :origin
            @test all(s[3].travelling == 0 && s[3].zones + s[3].outside == 300 for s in snaps)
        else
            @test all(s[3].travelling == s[4] for s in snaps)          # travellers = agents en route
            @test maximum(s[4] for s in snaps) > 0
        end
        @test is_finished(sim)
        final = zeros(Int, 2)
        for p in pop.persons
            z = zone[selected_plan(p).elements[end].link]
            final[z] += 1
        end
        @test presence(pc) == final
    end
end

@testset "coupling: averaged presence conserves people-seconds" begin
    net = grid_network(4, 4; spacing_m = 200, capacity_vph = 600)
    pop = grid_commuters(net, 200; rng = StableRNG(9))
    zone = grid_zones(net)
    sim = QSim(net, pop; rng = StableRNG(2))
    pc = subscribe!(sim.bus, PresenceCounter(pop, zone, 2))
    spec = CouplingSpec(inputs = [CouplingInput("N", (s, a, b) -> mean_presence!(pc, a, b))])
    c = run_cosim!(Cosim(sim, spec; Δt = 600), MockPhysics((o, i, t, d) -> nothing); until = 12 * 3600)
    # with travellers counted at their origin every person is in a zone or outside, all the time
    outside = count(p -> zone[selected_plan(p).elements[1].link] == 0, pop.persons)
    @test outside == 0
    @test all(sum(N) ≈ 200 for N in cosim_series(c.log, "N"))
end

@testset "coupling: determinism" begin
    function run_once()
        net = grid_network(4, 4; spacing_m = 200, capacity_vph = 600)
        pop = grid_commuters(net, 200; rng = StableRNG(3))
        zone = grid_zones(net)
        sim = QSim(net, pop; rng = StableRNG(4))
        pc = subscribe!(sim.bus, PresenceCounter(pop, zone, 2; travellers = :none))
        links = [findall(==(z), zone) for z in 1:2]
        rule = ZoneCapacityRule(links, l -> 0.3; trigger = v -> v < 9000)
        phys = MockPhysics((o, i, t, Δt) -> (o["v"] = 10000 .- 10 .* i["N"]); outputs = Dict("v" => [1e4, 1e4]))
        spec = CouplingSpec(inputs = [CouplingInput("N", (s, a, b) -> mean_presence!(pc, a, b))],
                            readbacks = [CouplingReadback("v", rule)])
        c = run_cosim!(Cosim(sim, spec; Δt = 300), phys; until = 12 * 3600)
        return c.log.inputs, c.log.readbacks, rule.changes
    end
    a, b = run_once(), run_once()
    @test a == b
    @test !isempty(a[3])        # the feedback did trip the rule
end
