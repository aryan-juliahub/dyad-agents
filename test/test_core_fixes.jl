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

@testset "core: self-poke from on_idle" begin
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
