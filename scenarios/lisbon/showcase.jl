# One Lisbon weekday with every agent family, sampled for the showcase
# animation and figures (scripts/make_showcase.jl).
#
#   julia scenarios/lisbon/fetch_gtfs.jl metro carris     # once; feeds stay local
#   julia -t 8 --project=. scenarios/lisbon/showcase.jl
#
# The 10 % population drives routed cars (three days of rerouting, as in
# services_demo.jl); :pt legs ride the Metro timetable; Carris buses run
# their timetable in traffic without passengers; taxis, ride-hailing,
# freight vans and emergency units work the day; waste trucks run the
# 21:00–05:00 PredictiveDispatch night shift on the containers of
# waste_demo.jl. A PositionSampler records everything every 60 s from
# 06:00 to 06:00 the next day. Then two light runs (cars + emergency only)
# give response times with priority on and off, and the Pigou network of
# the replanning tests gives a Wardrop convergence curve.
#
# Output: scenarios/lisbon/output/showcase/ (gitignored). Set GTFS_DIR to
# read the feeds from elsewhere.
using DyadAgents
using DyadAgents: CSV, CodecZlib
using Dates: Date
using StableRNGs
using Random
using Printf
include(joinpath(@__DIR__, "lisbon.jl"))

const OUT = joinpath(@__DIR__, "output", "showcase")
const GTFS_DIR = get(ENV, "GTFS_DIR", joinpath(@__DIR__, "gtfs"))
const SERVICE_DATE = Date(2026, 12, 9)
const SAMPLE = 0.1
const T0, T1 = 6 * 3600.0, 30 * 3600.0           # 06:00 → 06:00 next day
const SIM_END = T1

# services_demo.jl estimates
const TAXIS_LICENSED, RIDEHAIL_DRIVERS = 3_500, 10_000
const TAXI_ON_DUTY, RIDEHAIL_ON_DUTY = 0.5, 0.35
const TAXI_RIDES_DAY, RIDEHAIL_RIDES_DAY = 20_000, 30_000
const DEPOTS = [("Cabo Ruivo / Olivais (est.)", -9.1030, 38.7600), ("A1 / Prior Velho edge (est.)", -9.1240, 38.7800),
                ("Alcântara port (est.)", -9.1770, 38.7040), ("Benfica / IC19 edge (est.)", -9.2000, 38.7470)]
const INCIDENTS = IncidentConfig(medical_per_1000_day = 0.35, fire_per_1000_day = 0.08,
                                 profile = [3, 2.5, 2, 2, 2, 2.5, 3.5, 5, 6, 6.5, 6.5, 6.5,
                                            6.5, 6.5, 6.5, 6.5, 6.5, 6.5, 6.5, 6, 5.5, 5, 4.5, 3.5],
                                 medical_on_scene_s = 20 * 60, fire_on_scene_s = 40 * 60, transport_prob = 0.7)
# waste_demo.jl constants
const RESIDENTS, KG_PER_CAPITA_DAY = 545_796, 1.42766
const RESIDENTS_PER_CONTAINER, CONTAINER_L, DENSITY = 40, 1100.0, 0.12
const SERVICE_S, TRUCK_KG, SHIFT = 45.0, 10_000.0, (21 * 3600.0, 29 * 3600.0)
const TRANSFER_KMH, TIPPING_S = 50.0, 600.0

const TIMINGS = Pair{String,Float64}[]
macro timed_step(name, ex)
    quote
        local t0 = time()
        local r = $(esc(ex))
        push!(TIMINGS, $(esc(name)) => time() - t0)
        @printf("%-52s %7.1f s\n", $(esc(name)), time() - t0)
        r
    end
end

# --- helpers shared with services_demo.jl ---------------------------------------------

function move_off_rail!(pop, net)
    car = [l.id for l in net.links if hasmode(l, :car) && !hasmode(l, :rail)]
    cxy = [DyadAgents._link_xy(net, l) for l in car]
    for p in pop.persons, pl in p.plans, (i, e) in enumerate(pl.elements)
        (e isa Activity && !hasmode(net.links[e.link], :car)) || continue
        x, y = DyadAgents._link_xy(net, e.link)
        l = car[argmin([hypot(a - x, b - y) for (a, b) in cxy])]
        pl.elements[i] = Activity(e.type, l, e.x, e.y, e.start_time, e.end_time, e.max_duration)
    end
end

const EXCLUDED = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual", ""])
const HOME = Set(["residential", "living_street", "unclassified"])
const WORK = Set(["primary", "primary_link", "secondary", "secondary_link", "tertiary", "tertiary_link",
                  "unclassified", "service"])
const SHOP = Set(["primary", "secondary", "tertiary"])

function lisbon_zones(net, pop, parish, links_tab)
    pools = Dict{String,NamedTuple}()
    for r in links_tab
        hw = coalesce(r.highway, "")
        z = !isempty(parish[r.from]) ? parish[r.from] : parish[r.to]
        (isempty(z) || hw in EXCLUDED || !ismissing(r.crosses_boundary)) && continue
        l = link_id(net, r.id)
        hasmode(net.links[l], :car) || continue
        p = get!(() -> (home = Int32[], work = Int32[], shop = Int32[], any = Int32[]), pools, z)
        push!(p.any, l)
        hw in HOME && push!(p.home, l)
        hw in WORK && push!(p.work, l)
        hw in SHOP && push!(p.shop, l)
    end
    residents, jobs = Dict{String,Int}(), Dict{String,Int}()
    for p in pop.persons
        h = get(p.attributes, "home_zone", nothing)
        h isa AbstractString && (residents[h] = get(residents, h, 0) + 1)
        w = get(p.attributes, "work_zone", nothing)
        w isa AbstractString && (jobs[w] = get(jobs, w, 0) + 1)
    end
    len(ls) = [net.links[l].length_m for l in ls]
    return map(sort!(collect(keys(pools)))) do z
        p = pools[z]
        pick(v) = isempty(v) ? p.any : v
        h, w, s = pick(p.home), pick(p.work), pick(p.shop)
        Zone(z; population = round(Int, get(residents, z, 0) / SAMPLE), jobs = get(jobs, z, 0) / SAMPLE, workers = 0,
             home_links = h, home_weights = len(h), work_links = w, work_weights = len(w), shop_links = s,
             shop_weights = len(s), leisure_links = p.any, leisure_weights = len(p.any))
    end
end

function taxi_users!(pop, n; rng)
    k = 0
    for i in Random.shuffle(rng, collect(eachindex(pop.persons)))
        k >= n && break
        p = pop.persons[i]
        isempty(p.plans) && continue
        ls = [l for l in legs(selected_plan(p)) if l.mode === :pt]
        foreach(l -> l.mode = :taxi, ls)
        k += length(ls)
    end
    return k
end

nearest_link(net, candidates, x, y) =
    candidates[argmin([(xy = DyadAgents._link_xy(net, l); hypot(xy[1] - x, xy[2] - y)) for l in candidates])]
function nearest_link_ll(net, candidates, lon, lat)
    _, k = findmin(n -> hypot((n.lon - lon) * cosd(lat), n.lat - lat), net.nodes)
    return nearest_link(net, candidates, net.nodes[k].x, net.nodes[k].y)
end

function congested_day!(pop, net, cfg; rounds = 3, share = 0.3)
    route!(pop, net)
    tt = TravelTimes(net)
    rng = StableRNG(7)
    car = [p for p in pop.persons if !isempty(p.plans) && any(l -> l.mode === :car, legs(selected_plan(p)))]
    history = Float64[]
    for it in 1:rounds
        sim = QSim(net, pop; config = cfg, rng = StableRNG(it))
        ttc = subscribe!(sim.bus, TravelTimeCollector(net))
        trips = subscribe!(sim.bus, TripCounter())
        run!(sim)
        push!(history, mean_travel_time(trips, :car) / 60)
        update!(tt, ttc; alpha = it == 1 ? 1.0 : 0.5)
        it == rounds && break
        r = Router(net)
        for p in car
            rand(rng) < share && route_plan!(r, selected_plan(p); travel_times = tt, reroute = true)
        end
    end
    return tt, history
end

# --- waste set-up of waste_demo.jl ------------------------------------------------------

function waste_inputs(net, pop, fac, parish_of_node, highway)
    link_parish = [get(parish_of_node, net.nodes[l.from].name, "") for l in net.links]
    depot = only(r for r in fac.waste_facilities if r.facility_id == "cml_dmhu_olivais")
    plant = only(r for r in fac.waste_facilities if r.facility_id == "valorsul_ctrsu_sjt")
    near = Set(Int32[net.links[depot.link].from, net.links[depot.link].to])
    for i in [l.id for l in net.links if (l.from in near || l.to in near) && l.capacity_vph <= 300 && l.length_m <= 300]
        l = net.links[i]
        net.links[i] = Link(l.id, l.name, l.from, l.to, l.length_m, l.freespeed_mps, l.lanes, 1200.0, l.modes)
    end
    residents = Dict{String,Int}()
    for p in pop.persons
        z = get(p.attributes, "home_zone", "")
        startswith(z, "gw_") || (residents[z] = get(residents, z, 0) + 1)
    end
    excluded = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual", "subway", "footway", ""])
    counted = BitVector(link_parish[l] != "" && !(highway[l] in excluded) for l in 1:num_links(net))
    cfg0 = SimConfig(; end_time = 86400.0, flow_capacity_factor = SAMPLE, storage_capacity_factor = SAMPLE,
                     network_modes = Symbol[],
                     teleport_speed = Dict(:walk => 1.34, :bike => 4.17, :pt => 6.94, :car => 8.33, :ride => 8.33))
    gen0 = PresenceGeneration(net, pop; scale = 1 / SAMPLE, links = counted)
    sim0 = QSim(net, pop; config = cfg0)
    subscribe!(sim0.bus, gen0)
    run!(sim0; until = 86400)
    generate!((l, kg) -> nothing, gen0, 86400.0)
    rate = presence_rate(DEFAULT_ACTIVITY_WEIGHTS, copy(gen0.ps_type), RESIDENTS * KG_PER_CAPITA_DAY; scale = 1 / SAMPLE)
    link_kg_day = rate / SAMPLE .* gen0.link_ws

    parishes = sort!(collect(keys(residents)))
    ntotal = round(Int, RESIDENTS / RESIDENTS_PER_CONTAINER)
    pkg = Dict(p => sum(link_kg_day[l] for l in 1:num_links(net) if link_parish[l] == p; init = 0.0) for p in parishes)
    alloc = Dict(p => floor(Int, ntotal * pkg[p] / sum(values(pkg))) for p in parishes)
    for p in sort(parishes; by = p -> -(ntotal * pkg[p] / sum(values(pkg)) - alloc[p]))[1:ntotal-sum(values(alloc))]
        alloc[p] += 1
    end
    containers = NamedTuple[]
    for p in parishes
        cand = [l for l in 1:num_links(net) if link_parish[l] == p && counted[l] && link_kg_day[l] > 0]
        w = link_kg_day[cand]
        cum = cumsum(w)
        n = alloc[p]
        for k in 1:n
            pos = (k - 0.5) * cum[end] / n
            i = searchsortedfirst(cum, pos)
            l = net.links[cand[i]]
            f = (pos - (i == 1 ? 0.0 : cum[i-1])) / w[i]
            a, b = net.nodes[l.from], net.nodes[l.to]
            push!(containers, (name = "mx_$(p)_$k", link = l.id, parish = p, x = a.x + f * (b.x - a.x),
                               y = a.y + f * (b.y - a.y)))
        end
    end
    nb = length(containers)
    probe = WasteSystem(net, [Bin(c.name, c.link; parish = c.parish, x = c.x, y = c.y) for c in containers], Truck[];
                        generation = ProfileGeneration(Int32[], Float64[]))
    exp_kg = zeros(nb)
    for l in 1:num_links(net)
        link_kg_day[l] > 0 || continue
        near_ = DyadAgents._bins_near(probe, Int32(l), :mixed)
        exp_kg[near_] .+= link_kg_day[l] / length(near_)
    end
    cap_kg = CONTAINER_L * DENSITY
    rng = StableRNG(2026)
    init_fill = [min(0.9 * cap_kg, rand(rng) * exp_kg[i]) for i in 1:nb]
    rng = StableRNG(7)
    offsets = [3600 * rand(rng) for _ in 1:nb]
    bins = [Bin(c.name, c.link; capacity_l = CONTAINER_L, density = DENSITY, fill = init_fill[i], parish = c.parish,
                x = c.x, y = c.y, sensor = BinSensor(; period = 3600.0, noise = 0.03, step = 0.05,
                                                     fail_rate = 1 / (180 * 86400), prior_rate = exp_kg[i] / cap_kg / 86400,
                                                     offset = offsets[i]))
            for (i, c) in enumerate(containers)]
    # Fleet per parish as sized by waste_demo.jl (its RESULTS.md per-parish table).
    fleet = Dict{String,Int}()
    for line in eachline(joinpath(@__DIR__, "waste", "RESULTS.md"))
        m = match(r"^\| ([a-z_]+) \| (\d+) \| (\d+) \|", line)
        m === nothing && continue
        p, nc, nt = m[1], parse(Int, m[2]), parse(Int, m[3])
        p in parishes || continue
        nc == count(c -> c.parish == p, containers) || error("containers of $p differ from waste/RESULTS.md")
        fleet[p] = nt
    end
    Set(keys(fleet)) == Set(parishes) || error("waste/RESULTS.md lacks parishes")
    transfer_s = 2 * plant.snap_m / (TRANSFER_KMH / 3.6)
    truck_type = waste_truck_type(; pce = 2.5 * SAMPLE)
    trucks, sectors = Truck[], Sector[]
    for p in parishes
        ids = Int32[]
        for j in 1:fleet[p]
            push!(trucks, Truck("$(p)_$j"; depot = depot.link, unload = plant.link, capacity_kg = TRUCK_KG,
                                service_s = SERVICE_S, unload_s = transfer_s + TIPPING_S, unload_extra_m = 2 * plant.snap_m,
                                shifts = [SHIFT], max_shift_s = SHIFT[2] - SHIFT[1], vehicle_type = truck_type))
            push!(ids, length(trucks))
        end
        push!(sectors, Sector(p, [i for i in 1:nb if containers[i].parish == p], ids))
    end
    sys = WasteSystem(net, bins, trucks; generation = PresenceGeneration(net, pop; scale = 1 / SAMPLE, rate, links = counted),
                      strategy = PredictiveDispatch(; overflow_level = 0.95, opportunistic = 0.6), sectors,
                      update_interval = 120.0, rng = StableRNG(1), plan_bucket = 86400.0, slack = 900.0)
    return (; sys, depot, plant, containers)
end

# --- the showcase day ---------------------------------------------------------------------

# Boardings and alightings by (route, stop position), tagged with the start time of the vehicle's run.
struct StopLog
    run_start::Dict{Int32,Float64}
    rows::Vector{NamedTuple}
end
StopLog() = StopLog(Dict{Int32,Float64}(), NamedTuple[])
function DyadAgents.handle!(s::StopLog, e::ControllerEvent)
    k = e.kind
    if k === :vehicle_at_stop
        e.data.pos == 1 && (s.run_start[e.vehicle] = e.time)
        e.data.pos == 1 && push!(s.rows, (kind = :run, route = e.data.route, pos = 1, start = e.time))
    elseif k === :pt_board || k === :pt_alight
        push!(s.rows, (kind = k, route = e.data.route, pos = e.data.pos, start = get(s.run_start, e.vehicle, NaN)))
    end
    return nothing
end

# Forwards the transit events of one engine's vehicles only (both engines report on one bus).
struct OnlyVehicles{H}
    inner::H
    vehicles::Set{Int32}
end
DyadAgents.handle!(o::OnlyVehicles, e::ControllerEvent) =
    (e.vehicle == 0 || e.vehicle in o.vehicles) ? DyadAgents.handle!(o.inner, e) : nothing

struct Collect
    events::Vector{ControllerEvent}
    kinds::Set{Symbol}
end
DyadAgents.handle!(c::Collect, e::ControllerEvent) = (e.kind in c.kinds && push!(c.events, e); nothing)

function services(net, zones, fac, tt, rng)
    allwork = reduce(vcat, (z.work_links for z in zones))
    demand = generate_freight_demand(zones; config = FreightDemandConfig(sample = SAMPLE), rng)
    sites = [nearest_link_ll(net, allwork, lon, lat) for (_, lon, lat) in DEPOTS]
    depots = [FreightDepot(name, l; vans = 400, payload_kg = 1000, open = 6.5 * 3600, close = 19 * 3600)
              for ((name, _, _), l) in zip(DEPOTS, sites)]
    tours, _ = plan_freight_tours(net, depots, demand; travel_times = tt, mode = :freight)
    mass = [z.population + z.jobs for z in zones]
    stands = [nearest_link(net, z.shop_links, DyadAgents._centroid(net, z.leisure_links, z.leisure_weights)...)
              for z in zones]
    starts(n) = [(z = zones[DyadAgents._draw_weighted(rng, cumsum(mass))];
                  z.leisure_links[DyadAgents._draw_weighted(rng, cumsum(z.leisure_weights))]) for _ in 1:n]
    rides = synthetic_ride_requests(zones, round(Int, RIDEHAIL_RIDES_DAY * SAMPLE); rng, network = net,
                                    t0 = 6 * 3600, t1 = 24 * 3600)
    stations = map(fac.fire_stations) do r
        name = ismissing(r.name) ? "unnamed ($(r.parish))" : r.name
        EmergencyStation(name, r.link; ambulances = occursin("airport", r.kind) ? 0 : 1, engines = 1)
    end
    edrows = [r for r in fac.hospitals if !ismissing(r.emergency_department) && occursin("general", r.emergency_department)]
    eds = Int32[r.link for r in edrows]
    append!(stations, [EmergencyStation("INEM base at $(r.name)", r.link; ambulances = 2, engines = 0) for r in edrows])
    incidents = poisson_incidents(zones; config = INCIDENTS, rng)
    return (; demand, depots, tours, stands, mass, rides, stations, eds, incidents,
            taxi_starts = starts(round(Int, TAXIS_LICENSED * TAXI_ON_DUTY * SAMPLE)),
            ride_starts = starts(round(Int, RIDEHAIL_DRIVERS * RIDEHAIL_ON_DUTY * SAMPLE)))
end

function add_ems!(sim, svc, tt; priority)
    ems = EmergencyService(sim.network, svc.stations, svc.incidents; eds = svc.eds, interval = 10, handover_s = 15 * 60,
                           travel_times = tt, mode = :emergency)
    add_emergency_units!(sim, ems; ambulance = ambulance_type(; priority, pce = SAMPLE * 1.0),
                         engine = fire_engine_type(; priority, pce = SAMPLE * 2.5))
    return ems
end

function showcase_day(net, pop, cfg, tt, svc, waste, metro, carris)
    sim = QSim(net, pop; config = cfg, rng = StableRNG(11), travel_times = tt)
    trips = subscribe!(sim.bus, TripCounter())
    ttc = subscribe!(sim.bus, TravelTimeCollector(net))
    vol = subscribe!(sim.bus, LinkVolumeCounter(net; bin = 900.0, nbins = 120))
    sev = subscribe!(sim.bus, Collect(ControllerEvent[], Set([:dispatch, :on_scene, :ride_pickup, :delivery])))
    meng = TransitEngine(sim, metro; config = TransitConfig(capacity_scale = SAMPLE, pce_scale = SAMPLE),
                         router_config = TransitRouterConfig(; access_radius = 800.0))
    mv = Set(transit_vehicles(meng))
    mstats = subscribe!(sim.bus, OnlyVehicles(TransitStats(metro), mv)).inner
    stops = subscribe!(sim.bus, OnlyVehicles(StopLog(), mv)).inner
    beng = carris === nothing ? nothing :
           TransitEngine(sim, carris; config = TransitConfig(capacity_scale = SAMPLE, pce_scale = SAMPLE), mode = :carris)
    freight = FreightFleet(net, svc.depots, svc.demand, svc.tours; double_parking = true, mode = :freight)
    add_freight_vans!(sim, freight)
    taxi = TaxiFleet(net, RideRequest[]; dispatcher = :nearest_idle, interval = 30, max_wait = 1200, travel_times = tt,
                     rebalance = true, stands = svc.stands, stand_weights = svc.mass)
    connect_persons!(sim, taxi)
    add_taxis!(sim, taxi, svc.taxi_starts; start_time = 0.0)
    ride = TaxiFleet(net, svc.rides; dispatcher = :batch, interval = 30, max_wait = 900, travel_times = tt,
                     rebalance = true, stands = svc.stands, stand_weights = svc.mass)
    add_taxis!(sim, ride, svc.ride_starts; start_time = 6 * 3600)
    ems = add_ems!(sim, svc, tt; priority = true)
    add_waste_system!(sim, waste.sys)
    wstats = subscribe!(sim.bus, WasteStats(waste.sys))
    sampler = PositionSampler(sim; every = 60, from = T0, until = T1, path = joinpath(OUT, "positions.bin.gz"),
                              bin_every = 600)
    secs = @elapsed run!(sim; until = SIM_END)
    close(sampler)
    DyadAgents._advance!(waste.sys, SIM_END)
    k = kpis(sim, trips, :metro => mstats, :taxi => taxi, :ridehail => ride, freight, ems, wstats, vol, sampler;
             until = SIM_END)
    return (; sim, k, secs, trips, ttc, vol, mstats, stops, sev, meng, beng, freight, taxi, ride, ems, wstats, sampler)
end

# Cars and emergency units only, to compare response times with priority on and off.
function ems_day(net, pop, cfg, tt, svc; priority)
    sim = QSim(net, pop; config = cfg, rng = StableRNG(11), travel_times = tt)
    ems = add_ems!(sim, svc, tt; priority)
    run!(sim; until = 26 * 3600)
    return ems
end

# --- Pigou network of test/test_replanning.jl ----------------------------------------------

function pigou_population(net, N, dt)
    pop = Population()
    for k in 1:N
        add_person!(pop, "p$k"; plans = [Plan([Activity(:home, link_id(net, "orig"); end_time = 6 * 3600 + (k - 1) * dt),
                                               Leg(:car), Activity(:work, link_id(net, "dest"))])])
    end
    return pop
end

function equilibrium()
    C, N, dt = 360.0, 1200, 6.0
    net = pigou_network(; fast_capacity_vph = C, slow_length_m = 12_000)
    route_of(names) = Int32[link_id(net, n) for n in names]
    top, bot = route_of(("orig", "top1", "top2", "dest")), route_of(("orig", "bot1", "bot2", "dest"))
    # Analytical split: top users pass top1 every 3600/C s; the last one may queue Δ more than the first.
    pop1 = pigou_population(net, 1, dt)
    T = map((top, bot)) do r
        selected_plan(pop1.persons[1]).elements[2].route = copy(r)
        sim = QSim(net, pop1)
        tc = subscribe!(sim.bus, TripCounter())
        run!(sim)
        mean_travel_time(tc, :car)
    end
    h = 3600 / C
    share_star = (floor(Int, ((N - 1) * dt + (T[2] - T[1])) / h) + 1) / N
    pop = pigou_population(net, N, dt)
    cfg = ReplanningConfig(; strategies = [ChangeExpBeta() => 0.95, ReRoute() => 0.05], innovation_off = 81)
    sp = ScoringParams(; activities = Dict(:home => ActivityParams(; typical_duration = 12 * 3600),
                                           :work => ActivityParams(; typical_duration = 8 * 3600)))
    sc = Scenario(net, pop; config = cfg, sim = SimConfig(; stuck_time = Inf), scoring = sp)
    split = Float64[]
    stats = iterate!(sc; iterations = 100, rng = StableRNG(2024),
                     on_iteration = (s, sc) -> push!(split, count(p -> selected_plan(p).elements[2].route == top,
                                                                  sc.population.persons) / N))
    rows = [(iteration = s.iteration, share_top = split[i], avg_executed = s.avg_executed, avg_best = s.avg_best,
             avg_worst = s.avg_worst, avg_average = s.avg_average, mean_travel_time_s = s.mean_travel_time,
             share_star, t_top_free_s = T[1], t_bottom_s = T[2]) for (i, s) in enumerate(stats)]
    CSV.write(joinpath(OUT, "equilibrium.csv"), rows)
    return share_star, split[end]
end

# --- writers --------------------------------------------------------------------------------

function gzwrite(f, path)
    io = CodecZlib.GzipCompressorStream(open(path, "w"))
    try
        f(io)
    finally
        close(io)
    end
end

# Link speed ratio (free-flow time / observed time, percent) per 15 min, and vehicles entering, for used links.
function write_links(path, net, ttc, vol)
    obs = update!(TravelTimes(net), ttc; alpha = 1.0)
    bins = Int(T0 ÷ 900)+1:Int(T1 ÷ 900)
    gzwrite(path) do io
        println(io, "link,", join(("r$(k - 1)" for k in bins), ','), ',', join(("v$(k - 1)" for k in bins), ','))
        for l in 1:num_links(net)
            v = @view vol.counts[l, bins]
            sum(v) == 0 && continue
            r = [round(Int, 100 * min(1.0, obs.freeflow[l] / obs.times[k, l])) for k in bins]
            println(io, net.links[l].name, ',', join(r, ','), ',', join(v, ','))
        end
    end
end

function write_outputs(net, day, waste, metro, carris, svc)
    write_links(joinpath(OUT, "links_speed.csv.gz"), net, day.ttc, day.vol)
    write_bin_fill(joinpath(OUT, "bins_fill.csv.gz"), day.sampler, waste.sys.bins)
    # Transit vehicles: line and colour, so the animation can paint them.
    rows = NamedTuple[]
    for (eng, feed, sched) in ((day.meng, "metro", metro), (day.beng, "carris", carris))
        eng === nothing && continue
        for v in transit_vehicles(eng)
            line = sched.lines[sched.routes[first(vehicle_trips(eng, v))[1]].line]
            push!(rows, (vehicle = v, feed = feed, line = line.long_name, short = line.name))
        end
    end
    CSV.write(joinpath(OUT, "transit_vehicles.csv"), rows)
    # Metro load after each stop, mean over the runs that start 07:30–09:30, per route.
    am = [r for r in day.stops.rows if 7.5 * 3600 <= r.start < 9.5 * 3600]
    runs, net_on = Dict{Int32,Int}(), Dict{Int32,Vector{Int}}()
    for r in am
        if r.kind === :run
            runs[r.route] = get(runs, r.route, 0) + 1
        else
            v = get!(() -> zeros(Int, length(metro.routes[r.route].stops)), net_on, r.route)
            v[r.pos] += r.kind === :pt_board ? 1 : -1
        end
    end
    lrows = NamedTuple[]
    for route in sort!(collect(keys(runs)))
        R = metro.routes[route]
        load = cumsum(get(net_on, route, zeros(Int, length(R.stops)))) ./ runs[route]
        for (pos, sid) in enumerate(R.stops)
            st = metro.stops[sid]
            push!(lrows, (line = metro.lines[R.line].long_name, route = route, first_stop = metro.stops[R.stops[1]].title,
                          last_stop = metro.stops[R.stops[end]].title, pos = pos, stop = st.title, x = st.x, y = st.y,
                          runs = runs[route], mean_load = load[pos] / SAMPLE, capacity = 800))
        end
    end
    CSV.write(joinpath(OUT, "metro_load_am.csv"), lrows)
    # Metro boardings by hour (scaled to 100 %).
    CSV.write(joinpath(OUT, "metro_boardings_hour.csv"),
              [(hour = h, line = l.long_name, boardings = boardings(day.mstats; line = l.id, hour = h) / SAMPLE)
               for h in 5:29 for l in metro.lines])
    # Incidents of the day (for flashing in the animation).
    CSV.write(joinpath(OUT, "incidents.csv"), [(time = i.time, kind = i.kind, link = net.links[i.link].name,
                                                x = DyadAgents._link_xy(net, i.link)[1], y = DyadAgents._link_xy(net, i.link)[2])
                                               for i in svc.incidents])
end

function write_kpis(day, history, ems_on, ems_off, share_star, share_end, nbus)
    resp(ems) = [(st.on_scene - st.dispatched) / 60 for st in ems.istate if !isnan(st.on_scene)]
    CSV.write(joinpath(OUT, "emergency_response.csv"),
              vcat([(priority = "on", incident = i, kind = inc.kind, reported = inc.time, response_min = (st.on_scene - st.dispatched) / 60)
                    for (i, (inc, st)) in enumerate(zip(ems_on.incidents, ems_on.istate)) if !isnan(st.on_scene)],
                   [(priority = "off", incident = i, kind = inc.kind, reported = inc.time, response_min = (st.on_scene - st.dispatched) / 60)
                    for (i, (inc, st)) in enumerate(zip(ems_off.incidents, ems_off.istate)) if !isnan(st.on_scene)]))
    k = day.k
    io = IOBuffer()
    p(a...) = println(io, a...)
    p("# Showcase day: KPIs\n")
    p("Generated by `scenarios/lisbon/showcase.jl`. One weekday, 10 % population, 06:00 → 06:00.\n")
    p("| item | value |\n|---|---|")
    p("| persons | $(k.persons) |")
    p("| background rerouting, mean car trip (min) | $(join((@sprintf("%.1f", h) for h in history), " → ")) |")
    for (m, v) in pairs(k.trips.by_mode)
        p(@sprintf("| %s legs: departed / arrived / mean min | %d / %d / %.1f |", m, v.departed, v.arrived, v.mean_travel_time_min))
    end
    p(@sprintf("| Metro boardings (×10) / passenger-km (×10) / mean wait s | %.0f / %.0f / %.0f |",
               k.metro.boardings / SAMPLE, k.metro.passenger_km / SAMPLE, k.metro.mean_wait_s))
    p("| Carris bus vehicles (timetable only, no passengers) | $nbus |")
    p(@sprintf("| taxi served / wait mean min | %d / %.1f |", k.taxi.served, k.taxi.wait_mean_min))
    p(@sprintf("| ride-hailing served / wait mean min | %d / %.1f |", k.ridehail.served, k.ridehail.wait_mean_min))
    p(@sprintf("| freight delivered / on time | %d / %.1f %% |", k.freight.delivered, 100 * k.freight.on_time_rate))
    p(@sprintf("| emergency incidents / response mean min | %d / %.2f |", k.emergency.generated, k.emergency.response_mean_min))
    p(@sprintf("| waste: truck-km / bins serviced / overflow bin-hours | %.0f / %d / %.0f |", k.waste.truck_km,
               k.waste.bins_serviced, k.waste.overflow_bin_hours))
    p(@sprintf("| vehicle-km on the network (sample) | %.0f |", k.vehicle_km))
    p("| position samples | $(k.samples) |")
    ron, roff = resp(ems_on), resp(ems_off)
    p(@sprintf("| light runs: response mean min, priority on / off | %.2f / %.2f |", DyadAgents._mean(ron), DyadAgents._mean(roff)))
    p(@sprintf("| Pigou: Wardrop top share / after 100 iterations | %.4f / %.4f |", share_star, share_end))
    p("\n## Runtimes\n\n| step | s |\n|---|---:|")
    for (n, t) in TIMINGS
        p(@sprintf("| %s | %.1f |", n, t))
    end
    s = String(take!(io))
    write(joinpath(OUT, "KPIS.md"), s)
    print(s)
end

function main()
    mkpath(OUT)
    write(joinpath(dirname(OUT), ".gitignore"), "*\n")
    net, fac, pop, parish, links_tab, highway = @timed_step "load network, facilities, population" begin
        net = load_lisbon_network()
        fac = load_lisbon_facilities(net)
        pop = read_population_json(joinpath(LISBON_DIR, "population", "lisbon_10pct.json.gz"), net)
        dir = joinpath(LISBON_DIR, "network")
        parish = Dict(String(r.id) => String(coalesce(r.parish, ""))
                      for r in CSV.File(joinpath(dir, "nodes.csv.gz"); types = Dict(:id => String, :parish => String)))
        links_tab = CSV.File(joinpath(dir, "links.csv.gz"); types = Dict(:id => String, :from => String, :to => String,
                                                                         :highway => String, :crosses_boundary => String))
        highway = fill("", num_links(net))
        for r in links_tab
            highway[link_id(net, r.id)] = coalesce(r.highway, "")
        end
        (net, fac, pop, parish, links_tab, highway)
    end
    waste = @timed_step "waste: day-0 presence, containers, fleet" waste_inputs(net, pop, fac, parish, highway)
    move_off_rail!(pop, net)
    zones = lisbon_zones(net, pop, parish, links_tab)
    cfg = SimConfig(flow_capacity_factor = SAMPLE, storage_capacity_factor = SAMPLE, end_time = SIM_END)
    tt, history = @timed_step "route + 3 car-only days with rerouting" congested_day!(pop, net, cfg)
    rng = StableRNG(2026)
    svc = @timed_step "freight tours, taxi demand, stations, incidents" services(net, zones, fac, tt, rng)
    taxi_users!(pop, round(Int, TAXI_RIDES_DAY * SAMPLE); rng)
    metro, carris = @timed_step "read GTFS (Metro, Carris)" begin
        feeds = isfile(joinpath(GTFS_DIR, "carris", "gtfs.zip")) ? ("metro", "carris") : ("metro",)
        s = load_lisbon_transit(; net, service_date = SERVICE_DATE, gtfs_dir = GTFS_DIR, feeds)
        (s.metro, get(s, :carris, nothing))
    end
    day = @timed_step "showcase day (all domains, sampled every 60 s)" showcase_day(net, pop, cfg, tt, svc, waste,
                                                                                     metro, carris)
    @timed_step "write outputs" write_outputs(net, day, waste, metro, carris, svc)
    ems_on = @timed_step "light day: emergency priority on" ems_day(net, pop, cfg, tt, svc; priority = true)
    ems_off = @timed_step "light day: emergency priority off" ems_day(net, pop, cfg, tt, svc; priority = false)
    share_star, share_end = @timed_step "Pigou equilibrium (100 iterations)" equilibrium()
    nbus = day.beng === nothing ? 0 : length(transit_vehicles(day.beng))
    write_kpis(day, history, ems_on, ems_off, share_star, share_end, nbus)
end

main()
