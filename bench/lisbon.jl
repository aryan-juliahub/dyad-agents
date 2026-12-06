# Routing and simulation timings on the Lisbon drive network.
# Usage: DYADAGENTS_LISBON_DATA=/path/to/agents-data julia --project=. bench/lisbon.jl [ntrips]
# The folder must hold nodes.csv and links.csv (OSM-derived, not in the repo).

using DyadAgents
using StableRNGs
using Random

dir = get(ENV, "DYADAGENTS_LISBON_DATA", "")
isdir(dir) || error("set DYADAGENTS_LISBON_DATA to the folder with nodes.csv and links.csv")
ntrips = length(ARGS) >= 1 ? parse(Int, ARGS[1]) : 50_000

net = read_network_csv(dir; crs = "EPSG:3763")
println(net)
car = [l.id for l in net.links if hasmode(l, :car)]

# Departures: half around 08:00, half around 18:00 (σ = 1 h).
function random_trips(net, n; rng)
    pop = Population()
    for k in 1:n
        from, to = rand(rng, car), rand(rng, car)
        dep = (isodd(k) ? 8.0 : 18.0) * 3600 + 3600 * randn(rng)
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, from; end_time = dep), Leg(:car),
                                               Activity(:work, to)])])
    end
    return pop
end

r = Router(net)
rng = StableRNG(1)
qs = [(rand(rng, car), rand(rng, car)) for _ in 1:2000]
for astar in (false, true)
    shortest_path(r, qs[1]..., 0.0; astar)
    t = @elapsed for (a, b) in qs
        shortest_path(r, a, b, 8 * 3600.0; astar)
    end
    println("shortest_path astar=$astar: ", round(length(qs) / t; digits = 0), " queries/s")
end
tt = TravelTimes(net)
t = @elapsed for (a, b) in qs
    shortest_path(r, a, b, 8 * 3600.0; tt)
end
println("shortest_path with TravelTimes: ", round(length(qs) / t; digits = 0), " queries/s")

pop = random_trips(net, ntrips; rng = StableRNG(2))
t = @elapsed route!(pop, net; threaded = false)
println("route! $(ntrips) trips, 1 thread: ", round(t; digits = 2), " s")
if Threads.nthreads() > 1
    pop2 = random_trips(net, ntrips; rng = StableRNG(2))
    t = @elapsed route!(pop2, net; threaded = true)
    println("route! $(ntrips) trips, $(Threads.nthreads()) threads: ", round(t; digits = 2), " s")
end

sim = QSim(net, pop; config = SimConfig(; end_time = 30 * 3600.0), rng = StableRNG(3))
trips = subscribe!(sim.bus, TripCounter())
ttc = subscribe!(sim.bus, TravelTimeCollector(net))
t = @elapsed run!(sim)
println("QSim day, $(ntrips) trips: ", round(t; digits = 2), " s (", sim.ticks, " ticks); ",
        "arrived ", arrived(trips), ", stuck ", stuck(trips), ", en route ", agents_en_route(sim),
        ", mean car time ", round(mean_travel_time(trips, :car) / 60; digits = 1), " min")
t = @elapsed update!(tt, ttc)
println("update! TravelTimes: ", round(t; digits = 3), " s")
