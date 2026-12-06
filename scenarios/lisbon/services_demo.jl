# A weekday of freight, taxi / ride-hailing and emergency services in Lisbon,
# on top of the 10 % synthetic population driving routed cars.
#
#   julia -t 8 --project=. scenarios/lisbon/services_demo.jl
#
# Output: scenarios/lisbon/output/ (service events, KPI table) and the
# committed summary scenarios/lisbon/services/RESULTS.md.
# Fleet sizes, demand rates and depot sites below are estimates; see RESULTS.md.

using DyadAgents
using DyadAgents: CSV
using StableRNGs
using Random
using Printf
include(joinpath(@__DIR__, "lisbon.jl"))

const OUT = joinpath(@__DIR__, "output")
const SAMPLE = 0.1
const DAY_END = 26 * 3600.0

# --- estimates ------------------------------------------------------------------

const TAXIS_LICENSED = 3_500         # Lisbon taxi licences (CML contingent)
const RIDEHAIL_DRIVERS = 10_000      # active TVDE drivers in Lisbon, 8–12k (low confidence)
const TAXI_ON_DUTY = 0.5             # share of the fleet working the 06–24 h service day
const RIDEHAIL_ON_DUTY = 0.35
const TAXI_RIDES_DAY = 20_000        # ≈ 1 % of the city's ~2 M daily trips
const RIDEHAIL_RIDES_DAY = 30_000    # ≈ 1.5 %
const DEPOTS = [                     # (name, lon, lat): logistics areas near the city edge, estimated
    ("Cabo Ruivo / Olivais (est.)", -9.1030, 38.7600),
    ("A1 / Prior Velho edge (est.)", -9.1240, 38.7800),
    ("Alcântara port (est.)", -9.1770, 38.7040),
    ("Benfica / IC19 edge (est.)", -9.2000, 38.7470),
]
const INCIDENTS = IncidentConfig(medical_per_1000_day = 0.35, fire_per_1000_day = 0.08,
                                 profile = [3, 2.5, 2, 2, 2, 2.5, 3.5, 5, 6, 6.5, 6.5, 6.5,
                                            6.5, 6.5, 6.5, 6.5, 6.5, 6.5, 6.5, 6, 5.5, 5, 4.5, 3.5],
                                 medical_on_scene_s = 20 * 60, fire_on_scene_s = 40 * 60, transport_prob = 0.7)

# --- inputs ---------------------------------------------------------------------

function load_population(net)
    gz = joinpath(@__DIR__, "population", "lisbon_10pct.json.gz")
    json = joinpath(OUT, "lisbon_10pct.json")
    isfile(json) || run(pipeline(`gzip -dc $gz`; stdout = json))
    return read_population_json(json, net)
end

# Activities placed on rail-only links can't be reached by car; move them to
# the nearest car link.
function move_off_rail!(pop, net)
    car = [l.id for l in net.links if hasmode(l, :car) && !hasmode(l, :rail)]
    cxy = [DyadAgents._link_xy(net, l) for l in car]
    moved = 0
    for p in pop.persons, pl in p.plans, (i, e) in enumerate(pl.elements)
        (e isa Activity && !hasmode(net.links[e.link], :car)) || continue
        x, y = DyadAgents._link_xy(net, e.link)
        l = car[argmin([hypot(a - x, b - y) for (a, b) in cxy])]
        pl.elements[i] = Activity(e.type, l, e.x, e.y, e.start_time, e.end_time, e.max_duration)
        moved += 1
    end
    return moved
end

const EXCLUDED = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual", ""])
const HOME = Set(["residential", "living_street", "unclassified"])
const WORK = Set(["primary", "primary_link", "secondary", "secondary_link", "tertiary", "tertiary_link",
                  "unclassified", "service"])
const SHOP = Set(["primary", "secondary", "tertiary"])

# Parish zones: link pools by road class (as the population build does), residents
# and jobs counted from the sample's home and work zones.
function lisbon_zones(net, pop)
    dir = joinpath(@__DIR__, "network")
    parish = Dict(r.id => coalesce(r.parish, "") for r in CSV.File(joinpath(dir, "nodes.csv.gz");
                                                                       types = Dict(:id => String, :parish => String)))
    pools = Dict{String,NamedTuple}()
    for r in CSV.File(joinpath(dir, "links.csv.gz"); types = Dict(:id => String, :from => String, :to => String,
                                                                  :highway => String, :crosses_boundary => String))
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

# Taxi customers come from the population: whole persons' public-transport legs
# switch to :taxi until about `n` legs do. The fleet serves them through the
# simulation's departure hook.
function taxi_users!(pop, n; rng)
    order = Random.shuffle(rng, collect(eachindex(pop.persons)))
    k = 0
    for i in order
        k >= n && break
        p = pop.persons[i]
        isempty(p.plans) && continue
        ls = [l for l in legs(selected_plan(p)) if l.mode === :pt]
        isempty(ls) && continue
        foreach(l -> l.mode = :taxi, ls)
        k += length(ls)
    end
    return k
end

nearest_link(net, candidates, x, y) =
    candidates[argmin([(xy = DyadAgents._link_xy(net, l); hypot(xy[1] - x, xy[2] - y)) for l in candidates])]

function nearest_link_ll(net, candidates, lon, lat)
    _, k = findmin(n -> hypot((n.lon - lon) * cosd(lat), n.lat - lat), net.nodes)
    n = net.nodes[k]
    return nearest_link(net, candidates, n.x, n.y)
end

# --- congestion: routed cars, a few rounds of rerouting -----------------------------

function congested_day!(pop, net; rounds = 3, share = 0.3)
    cfg = SimConfig(flow_capacity_factor = SAMPLE, storage_capacity_factor = SAMPLE, end_time = DAY_END)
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
    return tt, history, cfg
end

# --- one simulated day with all services ---------------------------------------

struct ServiceEvents
    events::Vector{Event}
end
DyadAgents.handle!(s::ServiceEvents, e::ControllerEvent) = (push!(s.events, e); nothing)

function service_day(net, pop, cfg, tt, inputs; priority::Bool, double_parking::Bool, tag::String)
    sim = QSim(net, pop; config = cfg, rng = StableRNG(11), travel_times = tt)
    trips = subscribe!(sim.bus, TripCounter())
    sev = subscribe!(sim.bus, ServiceEvents(Event[]))
    freight = FreightFleet(net, inputs.depots, inputs.demand, inputs.tours; double_parking, mode = :freight)
    add_freight_vans!(sim, freight)
    taxi = TaxiFleet(net, RideRequest[]; dispatcher = :nearest_idle, interval = 30, max_wait = 1200,
                     travel_times = tt, rebalance = true, stands = inputs.stands, stand_weights = inputs.stand_weights)
    connect_persons!(sim, taxi)
    add_taxis!(sim, taxi, inputs.taxi_starts; start_time = 0.0)
    ride = TaxiFleet(net, inputs.ride_requests; dispatcher = :batch, interval = 30, max_wait = 900,
                     travel_times = tt, rebalance = true, stands = inputs.stands, stand_weights = inputs.stand_weights)
    add_taxis!(sim, ride, inputs.ride_starts; start_time = 6 * 3600)
    ems = EmergencyService(net, inputs.stations, inputs.incidents; eds = inputs.eds, interval = 10,
                           handover_s = 15 * 60, travel_times = tt, mode = :emergency)
    add_emergency_units!(sim, ems; ambulance = ambulance_type(; priority, pce = SAMPLE * 1.0),
                         engine = fire_engine_type(; priority, pce = SAMPLE * 2.5))
    secs = @elapsed run!(sim)
    open(joinpath(OUT, "services_events_$tag.csv"), "w") do io
        write_events_csv(io, sev.events)
    end
    return (freight = freight_kpis(freight), taxi = taxi_kpis(taxi; until = 25 * 3600),
            ride = taxi_kpis(ride; until = 25 * 3600), taxi_status = ride_status(taxi),
            taxi_stuck = count(v -> vehicle_state(sim, v) === :driving, taxi.vehicles), ems = emergency_kpis(ems; until = 24 * 3600), emsobj = ems,
            car_min = mean_travel_time(trips, :car) / 60, secs)
end

# Response times (min) of incidents reported in the given hours.
function peak_response(ems, hours)
    r = [(st.on_scene - st.dispatched) / 60 for (i, st) in zip(ems.incidents, ems.istate)
         if !isnan(st.on_scene) && any(h -> h[1] * 3600 <= i.time < h[2] * 3600, hours)]
    return (n = length(r), mean = DyadAgents._mean(r), p90 = DyadAgents._quantile(r, 0.9),
            within8 = isempty(r) ? NaN : count(<=(8), r) / length(r))
end

# --- main -----------------------------------------------------------------------

function main()
    mkpath(OUT)
    timings = Pair{String,Float64}[]
    t = @elapsed begin
        net = load_lisbon_network()
        fac = load_lisbon_facilities(net)
        pop = load_population(net)
    end
    push!(timings, "load network, facilities, population" => t)
    moved = move_off_rail!(pop, net)
    zones = lisbon_zones(net, pop)
    t = @elapsed tt, history, cfg = congested_day!(pop, net)
    push!(timings, "route + 3 car-only days with rerouting" => t)

    rng = StableRNG(2026)
    allwork = reduce(vcat, (z.work_links for z in zones))
    t = @elapsed begin
        demand = generate_freight_demand(zones; config = FreightDemandConfig(sample = SAMPLE), rng)
        sites = [nearest_link_ll(net, allwork, lon, lat) for (_, lon, lat) in DEPOTS]
        depots = [FreightDepot(name, l; vans = 400, payload_kg = 1000, open = 6.5 * 3600, close = 19 * 3600)
                  for ((name, _, _), l) in zip(DEPOTS, sites)]
        tours, unrouted = plan_freight_tours(net, depots, demand; travel_times = tt, mode = :freight)
    end
    push!(timings, "freight demand + VRPTW planning" => t)

    mass = [z.population + z.jobs for z in zones]
    stands = [nearest_link(net, z.shop_links, DyadAgents._centroid(net, z.leisure_links, z.leisure_weights)...)
              for z in zones]
    starts(n) = [(z = zones[DyadAgents._draw_weighted(rng, cumsum(mass))];
                  z.leisure_links[DyadAgents._draw_weighted(rng, cumsum(z.leisure_weights))]) for _ in 1:n]
    n_taxi = round(Int, TAXIS_LICENSED * TAXI_ON_DUTY * SAMPLE)
    n_ride = round(Int, RIDEHAIL_DRIVERS * RIDEHAIL_ON_DUTY * SAMPLE)
    taxi_legs = taxi_users!(pop, round(Int, TAXI_RIDES_DAY * SAMPLE); rng)
    ride_requests_ = synthetic_ride_requests(zones, round(Int, RIDEHAIL_RIDES_DAY * SAMPLE); rng, network = net,
                                             t0 = 6 * 3600, t1 = 24 * 3600)

    stations = map(fac.fire_stations) do r
        name = ismissing(r.name) ? "unnamed ($(r.parish))" : r.name
        amb = occursin("airport", r.kind) ? 0 : 1
        EmergencyStation(name, r.link; ambulances = amb, engines = 1)
    end
    eds = Int32[r.link for r in fac.hospitals if !ismissing(r.emergency_department) &&
                occursin("general", r.emergency_department)]
    ed_names = [r.name for r in fac.hospitals if !ismissing(r.emergency_department) &&
                occursin("general", r.emergency_department)]
    append!(stations, [EmergencyStation("INEM base at $(n)", l; ambulances = 2, engines = 0) for (n, l) in zip(ed_names, eds)])
    incidents = poisson_incidents(zones; config = INCIDENTS, rng)

    inputs = (; depots, demand, tours, ride_requests = ride_requests_, stands, stand_weights = mass,
              taxi_starts = starts(n_taxi), ride_starts = starts(n_ride), stations, eds, incidents)
    runs = Dict{String,Any}()
    for (tag, prio, dp) in (("priority_on", true, true), ("priority_off", false, true), ("no_double_parking", true, false))
        t = @elapsed runs[tag] = service_day(net, pop, cfg, tt, inputs; priority = prio, double_parking = dp, tag)
        push!(timings, "service day: $tag" => t)
        @info "run $tag" t runs[tag].ems.response_mean_min runs[tag].car_min
    end
    report(; net, pop, zones, moved, history, demand, depots, tours, unrouted, n_taxi, n_ride, taxi_legs,
           ride_requests_, stations, eds, ed_names, incidents, runs, timings)
end

f1(x) = isnan(x) ? "–" : @sprintf("%.1f", x)
f2(x) = isnan(x) ? "–" : @sprintf("%.2f", x)
pc(x) = isnan(x) ? "–" : @sprintf("%.1f %%", 100x)
n0(x) = replace(string(round(Int, x)), r"(?<=\d)(?=(\d{3})+$)" => ",")

function report(; net, pop, zones, moved, history, demand, depots, tours, unrouted, n_taxi, n_ride, taxi_legs,
                ride_requests_, stations, eds, ed_names, incidents, runs, timings)
    on, off, nodp = runs["priority_on"], runs["priority_off"], runs["no_double_parking"]
    io = IOBuffer()
    p(args...) = println(io, args...)
    p("# Lisbon services demo: results\n")
    p("Generated by `scenarios/lisbon/services_demo.jl` (seeded; rerun to reproduce). One weekday,")
    p("10 % synthetic population ($(n0(length(pop.persons))) persons) with routed cars, flow and storage")
    p("capacity × 0.1. Fleets and demand are scaled to 10 % too, except emergency units, which are")
    p("simulated 1:1 with PCE × 0.1 so that each unit stands for one real vehicle.\n")
    p("**Estimates, low confidence:** fleet sizes, on-duty shares, ride and parcel rates, incident rates")
    p("and depot sites are assumptions for a demo, not calibrated values. Read the KPIs as the behaviour")
    p("of the model under those assumptions.\n")
    p("## Setup\n")
    p("| item | value | source / note |\n|---|---|---|")
    p("| background traffic | mean car trip $(join(f1.(history), " → ")) min over $(length(history)) days | 30 % of car users rerouted on experienced times between days; $(moved) activities moved off rail-only links. Without departure-time or mode replanning the network stays heavily congested, so absolute times are a stress case |")
    p("| freight demand | $(n0(length(demand))) deliveries ($(n0(count(d -> d.kind === :shop, demand))) shop, $(n0(count(d -> d.kind === :office, demand))) office, $(n0(count(d -> d.kind === :b2c, demand))) B2C) | 0.06 / job + 0.04 / resident per day × 0.1; shops 7–11 h, offices 8–18 h, homes 9–20 h |")
    p("| depots | $(length(depots)): $(join(first.(DEPOTS), "; ")) | sites estimated at logistics areas near the city edge |")
    p("| vans | $(length(tours)) tours planned (1,000 kg, PCE 1.5, 06:30–19:00), $(length(unrouted)) deliveries unplanned | VRPTW insertion + 2-opt on 06:30 travel times |")
    p("| taxis | $(n_taxi) cars, $(n0(taxi_legs)) persons' legs | $(n0(TAXIS_LICENSED)) licences × $(TAXI_ON_DUTY) on duty × 0.1; customers are persons whose public-transport legs were switched to `:taxi` until $(n0(TAXI_RIDES_DAY)) rides/day × 0.1; served through the departure hook, nearest-idle dispatch, all day |")
    p("| ride-hailing | $(n_ride) cars, $(n0(length(ride_requests_))) requests 06–24 h | $(n0(RIDEHAIL_DRIVERS)) drivers (8–12k) × $(RIDEHAIL_ON_DUTY) on duty × 0.1; $(n0(RIDEHAIL_RIDES_DAY)) rides/day × 0.1; batch dispatch |")
    p("| emergency | $(length(stations)) stations, $(sum(s.ambulances for s in stations)) ambulances, $(sum(s.engines for s in stations)) fire engines; $(length(eds)) EDs | fire stations from `services/fire_stations.csv` (1 engine each, 1 ambulance except the airport); 2 INEM ambulances at each general ED ($(join(ed_names, ", "))) |")
    p("| incidents | $(n0(length(incidents))) ($(count(i -> i.kind === :medical, incidents)) medical, $(count(i -> i.kind === :fire, incidents)) fire) | Poisson, 0.35 medical + 0.08 fire per 1,000 residents per day, daytime-weighted profile; 70 % of medical cases transported |\n")

    p("## Freight\n")
    p("| KPI | double parking on | double parking off |\n|---|---:|---:|")
    a, b = on.freight, nodp.freight
    for (name, f) in (("vans", k -> n0(k.vans)), ("deliveries planned", k -> n0(k.stops_planned)),
                      ("delivered", k -> n0(k.delivered)), ("on-time rate", k -> pc(k.on_time_rate)),
                      ("late deliveries", k -> n0(k.late)), ("mean lateness of late ones (min)", k -> f1(k.mean_late_min)),
                      ("stops per van", k -> f1(k.stops_per_van)), ("vehicle-km (sample)", k -> n0(k.vehicle_km)),
                      ("km per van", k -> f1(k.km_per_van)), ("mean tour (h)", k -> f2(k.mean_tour_h)))
        p("| $name | $(f(a)) | $(f(b)) |")
    end
    p("| mean car trip of the population (min) | $(f1(on.car_min)) | $(f1(nodp.car_min)) |\n")
    p("Double parking cuts a link's outflow capacity to 50 % while a van serves from it.\n")

    p("## Taxi and ride-hailing\n")
    p("| KPI | taxi | ride-hailing |\n|---|---:|---:|")
    a, b = on.taxi, on.ride
    for (name, f) in (("vehicles", k -> n0(k.vehicles)), ("requests", k -> n0(k.generated)), ("served", k -> n0(k.served)),
                      ("rejected (no car within max wait)", k -> n0(k.rejected)), ("pending at 25 h", k -> n0(k.pending)),
                      ("wait mean (min)", k -> f1(k.wait_mean_min)), ("wait p50 / p90 / p95 (min)",
                      k -> "$(f1(k.wait_p50_min)) / $(f1(k.wait_p90_min)) / $(f1(k.wait_p95_min))"),
                      ("picked up within 5 / 10 min", k -> "$(pc(k.within_5min)) / $(pc(k.within_10min))"),
                      ("vehicle-km (sample)", k -> n0(k.vehicle_km)), ("empty-km share", k -> pc(k.empty_km_share)),
                      ("occupancy (share of km with a passenger)", k -> pc(k.occupancy)),
                      ("utilisation (share of service hours on a ride)", k -> pc(k.utilisation)))
        p("| $name | $(f(a)) | $(f(b)) |")
    end
    st = on.taxi_status
    p("\nTaxi requests still open at the end of the run (26 h): $(count(==(:open), st)) queued, $(count(==(:assigned), st)) assigned,")
    p("$(count(==(:onboard), st)) on board; $(on.taxi_stuck) taxis still driving.")
    p("\nTaxi customers are converted commuters, so their demand peaks around 08–09 h and 17–18 h and")
    p("the 175 cars queue requests then. Waits longer than the 20 min max wait are rides assigned in")
    p("time whose car was then held up in traffic.")
    p("\nTaxis serve from 00 h, ride-hailing cars from 06 h, both until 25 h. Rejected taxi customers")
    p("travel on as teleported. Max wait before rejection: 20 min (taxi), 15 min (ride-hailing). Idle cars rebalance every 10 min")
    p("to one stand per parish, weighted by residents + jobs and the last hour's pickups.\n")

    p("## Emergency response: priority on vs off\n")
    p("Same incidents, same background traffic. Response = dispatch → unit on scene.\n")
    p("| KPI | priority on | priority off |\n|---|---:|---:|")
    a, b = on.ems, off.ems
    for (name, f) in (("incidents", k -> n0(k.generated)), ("reached", k -> n0(k.reached)),
                      ("response mean (min)", k -> f2(k.response_mean_min)), ("response p50 (min)", k -> f2(k.response_p50_min)),
                      ("response p90 (min)", k -> f2(k.response_p90_min)), ("within 8 min", k -> pc(k.within_8min)),
                      ("within 15 min", k -> pc(k.within_15min)), ("call → scene mean (min)", k -> f2(k.call_to_scene_mean_min)),
                      ("call → scene p90 (min)", k -> f2(k.call_to_scene_p90_min)),
                      ("ambulance utilisation", k -> pc(k.utilisation_ambulance)),
                      ("fire engine utilisation", k -> pc(k.utilisation_engine)), ("hospital transports", k -> n0(k.transports)))
        p("| $name | $(f(a)) | $(f(b)) |")
    end
    peaks = [(8, 10), (17, 20)]
    pa, pb = peak_response(on.emsobj, peaks), peak_response(off.emsobj, peaks)
    p("| peak hours (08–10, 17–20 h): incidents | $(pa.n) | $(pb.n) |")
    p("| peak hours: response mean (min) | $(f2(pa.mean)) | $(f2(pb.mean)) |")
    p("| peak hours: response p90 (min) | $(f2(pa.p90)) | $(f2(pb.p90)) |")
    p("| peak hours: within 8 min | $(pc(pa.within8)) | $(pc(pb.within8)) |\n")
    p("Priority units leave each link at their free-flow time, ahead of the queue (see")
    p("`docs/controllers.md`); without priority they queue with the cars.\n")

    p("## Runtimes\n")
    p("Julia $(VERSION), $(Threads.nthreads()) threads (routing only).\n")
    p("| step | s |\n|---|---:|")
    for (k, v) in timings
        p("| $k | $(f1(v)) |")
    end
    s = String(take!(io))
    write(joinpath(@__DIR__, "services", "RESULTS.md"), s)
    write(joinpath(OUT, "services_kpis.md"), s)
    print(s)
end

main()
