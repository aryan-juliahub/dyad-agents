# Metro day for the 10 % Lisbon population: every :pt leg is planned on the
# Metro timetable (walking to and from stations), the trains run on the rail
# links, and boardings are compared with Metro's published daily ridership.
#
#   julia scenarios/lisbon/fetch_gtfs.jl metro       # once; the feed stays local
#   julia --project=. scenarios/lisbon/transit_demo.jl [yyyy-mm-dd]
#
# Legs of other modes are teleported, so only the Metro is simulated.
using DyadAgents, Dates, Printf
include(joinpath(@__DIR__, "lisbon.jl"))

const SAMPLE = 0.1
# dyad-city data/lisbon.json mobility.metro_lines (daily_ridership_est); they
# sum to Metro's 2024 calendar-day average of 484k passengers.
const DYADCITY_LINE_RIDERSHIP = Dict("Azul" => 155_571, "Amarela" => 112_357, "Verde" => 112_357, "Vermelha" => 103_714)

function read_lisbon_population(net)
    gz = joinpath(LISBON_DIR, "population", "lisbon_10pct.json.gz")
    tmp = tempname() * ".json"
    write(tmp, read(pipeline(`gzip -dc $gz`)))
    pop = read_population_json(tmp, net)
    rm(tmp)
    return pop
end

# Persons with at least one :pt leg; their other legs are teleported.
function pt_population(pop)
    out = Population()
    for p in pop.persons
        any(l -> l.mode === :pt, legs(selected_plan(p))) || continue
        add_person!(out, p.name; attributes = p.attributes, plans = [selected_plan(p)])
    end
    return out
end

function main(date = Date(2026, 12, 9); access_radius = 800.0)
    t_start = time()
    net = load_lisbon_network()
    metro = load_lisbon_transit(; net, service_date = date, feeds = ("metro",)).metro
    pop = pt_population(read_lisbon_population(net))
    npt = sum(count(l -> l.mode === :pt, legs(selected_plan(p))) for p in pop.persons)
    t_load = time() - t_start
    println(metro)
    println("persons with pt legs: ", length(pop.persons), ", pt legs: ", npt, " (", SAMPLE * 100, " % sample)")

    sim = QSim(net, pop; config = SimConfig(network_modes = Symbol[], flow_capacity_factor = SAMPLE,
                                            storage_capacity_factor = SAMPLE))
    stats = subscribe!(sim.bus, TransitStats(metro))
    tc = subscribe!(sim.bus, TripCounter())
    eng = TransitEngine(sim, metro; config = TransitConfig(capacity_scale = SAMPLE, pce_scale = SAMPLE),
                        router_config = TransitRouterConfig(; access_radius))
    t0 = time()
    run!(sim; until = 28 * 3600)
    t_run = time() - t0

    scale = 1 / SAMPLE
    rides = [g for p in eng.passengers for g in p.route.segments if g.mode === :ride]
    entries = Dict{Int32,Int}()   # first Metro boarding of each trip, by station
    for p in eng.passengers
        k = findfirst(g -> g.mode === :ride, p.route.segments)
        k === nothing && continue
        st = p.route.segments[k].from_stop
        entries[st] = get(entries, st, 0) + 1
    end
    ntrips = sum(values(entries); init = 0)

    @printf("\nruntime: load %.1f s, simulation %.1f s; %d trains (vehicle blocks), %d runs\n",
            t_load, t_run, length(transit_vehicles(eng)), trips_served(stats))
    c = passenger_counts(eng)
    @printf("pt legs: %d departed, %d arrived; %d used the Metro, %d walked, %d teleported (no Metro nearby)\n",
            departed(tc, :pt), arrived(tc, :pt), ntrips,
            count(p -> p.route.segments[1].mode === :walk && num_rides(p.route) == 0, eng.passengers),
            eng.n_teleported)
    @printf("still travelling at the end: %d walking, %d waiting, %d riding\n", c.walking, c.waiting, c.riding)
    @printf("mean wait %.0f s, denied boardings %d, passenger-km %.0f (x%d = %.0f)\n",
            mean_wait(stats), denied_boardings(stats), passenger_km(stats), scale, passenger_km(stats) * scale)

    println("\nMetro per line (scaled to 100 %)")
    @printf("%-10s %12s %12s %16s\n", "line", "boardings", "entries*", "dyad-city est.")
    total_b = 0
    for l in metro.lines
        b = boardings(stats; line = l.id) * scale
        e = count(p -> (k = findfirst(g -> g.mode === :ride, p.route.segments); k !== nothing &&
                        metro.routes[p.route.segments[k].route].line == l.id), eng.passengers) * scale
        total_b += b
        @printf("%-10s %12.0f %12.0f %16d\n", l.long_name, b, e, get(DYADCITY_LINE_RIDERSHIP, l.long_name, 0))
    end
    @printf("%-10s %12.0f %12.0f %16d\n", "total", total_b, ntrips * scale, sum(values(DYADCITY_LINE_RIDERSHIP)))
    println("* entries: trips by the line they enter the Metro on (transfers not counted again)")

    println("\nbusiest stations by entries (scaled to 100 %)")
    bystation = Dict{String,Int}()
    for (st, n) in entries
        t = metro.stops[st].title
        bystation[t] = get(bystation, t, 0) + n
    end
    for (t, n) in first(sort(collect(bystation); by = x -> -x[2]), 15)
        @printf("  %-28s %8.0f  %5.1f %%\n", t, n * scale, 100 * n / ntrips)
    end

    println("\nboardings by hour (scaled)")
    for h in 5:25
        b = boardings(stats; hour = h) * scale
        b > 0 && @printf("  %02d h %8.0f %s\n", h, b, repeat('#', round(Int, b / 2000)))
    end
    return (; sim, eng, stats, metro)
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(isempty(ARGS) ? Date(2026, 12, 9) : Date(ARGS[1]))
end
