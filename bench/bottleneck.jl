# 100k vehicles through one bottleneck: julia --project=. bench/bottleneck.jl
using DyadAgents

function bottleneck_run(n)
    net = bottleneck_network(; capacity_vph = 36_000, lanes = 1000)
    pop = Population()
    add_trips!(pop, net, n; route = ["in", "bottleneck", "out"], departure = 0.0)
    sim = QSim(net, pop; config = SimConfig(; stuck_time = Inf))
    trips = subscribe!(sim.bus, TripCounter())
    t = @elapsed run!(sim)
    return t, arrived(trips)
end

bottleneck_run(1000)
t, n = bottleneck_run(100_000)
println("bottleneck, $n vehicles: ", round(t; digits = 3), " s")
