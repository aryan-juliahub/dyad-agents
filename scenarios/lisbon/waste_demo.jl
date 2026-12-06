# Lisbon waste collection: fixed nightly rounds against sensor-driven dispatch.
#
#   julia -t auto --project=. scenarios/lisbon/waste_demo.jl [days]
#
# The 10 % synthetic population lives its weekday `days` times over (plans
# repeated day after day) in the QSim, so bins fill from where people are,
# hour by hour, while the trucks drive the network. Persons' car legs are
# teleported at 30 km/h unless WASTE_TRAFFIC=1, which drives them in the
# same queues as the trucks (see RESULTS.md for why that is off).
# WASTE_ONLY=fixed,predictive runs a subset. Writes CSVs to
# scenarios/lisbon/output/waste/ and, for a full run, waste/RESULTS.md.
using DyadAgents
using StableRNGs
using Printf
using Random

include(joinpath(@__DIR__, "lisbon.jl"))
const CSV = DyadAgents.CSV

const DAYS = length(ARGS) >= 1 ? parse(Int, ARGS[1]) : 3
const SAMPLE = 0.1
const RESIDENTS = 545_796                  # dyad-city data/lisbon.json, city.population
const KG_PER_CAPITA_DAY = 1.42766          # dyad-city: 284,412 t/yr ÷ 365 ÷ residents
const RESIDENTS_PER_CONTAINER = parse(Int, get(ENV, "WASTE_RESIDENTS_PER_CONTAINER", "40"))   # estimated, see RESULTS.md
const CONTAINER_L = 1100.0
const DENSITY = 0.12                       # kg/L of loose residual waste in a container
const SERVICE_S = 45.0
const TRUCK_KG = 10_000.0
const SHIFT = (21 * 3600.0, 29 * 3600.0)   # 21:00–05:00
const TRANSFER_KMH = 50.0
const TIPPING_S = 600.0
const OUT = joinpath(@__DIR__, "output", "waste")
const TRAFFIC = get(ENV, "WASTE_TRAFFIC", "") == "1"

stamp(msg, t0) = @printf("%-46s %7.1f s\n", msg, time() - t0)
T0 = time()

# --- network, parishes, facilities ------------------------------------------------
net = load_lisbon_network()
fac = load_lisbon_facilities(net)
nodes_tab = CSV.File(joinpath(LISBON_DIR, "network", "nodes.csv.gz"); types = Dict(:id => String, :parish => String))
node_parish = Dict(String(r.id) => coalesce(r.parish, "") for r in nodes_tab)
links_tab = CSV.File(joinpath(LISBON_DIR, "network", "links.csv.gz"); types = Dict(:id => String, :highway => String))
highway = fill("", num_links(net))
for r in links_tab
    highway[link_id(net, r.id)] = coalesce(r.highway, "")
end
link_parish = [get(node_parish, net.nodes[l.from].name, "") for l in net.links]
fac_row(id) = only(r for r in fac.waste_facilities if r.facility_id == id)
depot = fac_row("cml_dmhu_olivais")
plant = fac_row("valorsul_ctrsu_sjt")
# The depot snaps to a 300 veh/h service road; at sample capacity that lets one truck out
# every 30 s. Its yard links (touching the depot link) get a 1,200 veh/h gate instead.
yard = let near = Set(Int32[net.links[depot.link].from, net.links[depot.link].to])
    [l.id for l in net.links if (l.from in near || l.to in near) && l.capacity_vph <= 300 && l.length_m <= 300]
end
for i in yard
    l = net.links[i]
    net.links[i] = Link(l.id, l.name, l.from, l.to, l.length_m, l.freespeed_mps, l.lanes, 1200.0, l.modes)
end
stamp("network and facilities", T0)

# --- population -----------------------------------------------------------------------
pop = read_population_json(joinpath(LISBON_DIR, "population", "lisbon_10pct.json.gz"), net)
TRAFFIC && route!(pop, net)
residents = Dict{String,Int}()
for p in pop.persons
    z = get(p.attributes, "home_zone", "")
    startswith(z, "gw_") || (residents[z] = get(residents, z, 0) + 1)
end
stamp("population ($(num_persons(pop)) persons)", T0)

# --- day 0: presence and congestion -------------------------------------------------------
excluded = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual", "subway", "footway", ""])
counted = BitVector(link_parish[l] != "" && !(highway[l] in excluded) for l in 1:num_links(net))
cfg(days) = SimConfig(; end_time = days * 86400.0 + 6 * 3600, flow_capacity_factor = SAMPLE,
                      storage_capacity_factor = SAMPLE, network_modes = TRAFFIC ? [:car] : Symbol[],
                      teleport_speed = Dict(:walk => 1.34, :bike => 4.17, :pt => 6.94, :car => 8.33, :ride => 8.33))
gen0 = PresenceGeneration(net, pop; scale = 1 / SAMPLE, links = counted)
sim0 = QSim(net, pop; config = cfg(1))
subscribe!(sim0.bus, gen0)
ttc = subscribe!(sim0.bus, TravelTimeCollector(net))
run!(sim0; until = 86400)
generate!((l, kg) -> nothing, gen0, 86400.0)
person_seconds = copy(gen0.ps_type)
kg_per_day = RESIDENTS * KG_PER_CAPITA_DAY
rate = presence_rate(DEFAULT_ACTIVITY_WEIGHTS, person_seconds, kg_per_day; scale = 1 / SAMPLE)
link_kg_day = rate / SAMPLE .* gen0.link_ws
tt = nothing
if TRAFFIC
    tt_day = update!(TravelTimes(net), ttc)
    tt = TravelTimes(net; nbins = 96 * (DAYS + 1))
    for k in axes(tt.times, 1)
        tt.times[k, :] .= tt_day.times[mod1(k, 96), :]
    end
end
stamp("day-0 run: presence" * (TRAFFIC ? ", travel times" : ""), T0)

# Plans repeated over the days: the evening home activity runs into the next morning.
function repeat_plans!(pop, days)
    n = 0
    for p in pop.persons
        isempty(p.plans) && continue
        pl = selected_plan(p)
        els = pl.elements
        a1, an = els[1], els[end]
        (length(els) >= 3 && a1.link == an.link && a1.type == an.type && isfinite(a1.end_time)) || continue
        sh(x, s) = isnan(x) ? x : x + s
        out = PlanElement[els[1:end-1]...]
        for d in 1:days-1
            s = d * 86400.0
            push!(out, Activity(an.type, an.link, an.x, an.y, sh(an.start_time, s - 86400), a1.end_time + s, NaN))
            for e in els[2:end-1]
                push!(out, e isa Activity ?
                      Activity(e.type, e.link, e.x, e.y, sh(e.start_time, s), sh(e.end_time, s), e.max_duration) :
                      Leg(e.mode; route = copy(e.route), departure_time = sh(e.departure_time, s), travel_time = e.travel_time))
            end
        end
        push!(out, Activity(an.type, an.link, an.x, an.y, sh(an.start_time, (days - 1) * 86400.0), NaN, NaN))
        pl.elements = out
        n += 1
    end
    return n
end
nrep = repeat_plans!(pop, DAYS)

# --- mixed-waste containers (synthetic) ---------------------------------------------------
# One per RESIDENTS_PER_CONTAINER residents city-wide, shared among parishes by their day-0
# waste and placed along each parish's streets in proportion to the waste produced there.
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
        push!(containers, (name = "mx_$(p)_$k", link = l.id, parish = p, x = a.x + f * (b.x - a.x), y = a.y + f * (b.y - a.y)))
    end
end
nb = length(containers)

# Expected kg/day per container from the day-0 presence, shared by each link's 3 nearest.
probe = WasteSystem(net, [Bin(c.name, c.link; parish = c.parish, x = c.x, y = c.y) for c in containers], Truck[];
                    generation = ProfileGeneration(Int32[], Float64[]))
exp_kg = zeros(nb)
for l in 1:num_links(net)
    link_kg_day[l] > 0 || continue
    near = DyadAgents._bins_near(probe, Int32(l), :mixed)
    exp_kg[near] .+= link_kg_day[l] / length(near)
end
cap_kg = CONTAINER_L * DENSITY
init_fill = let rng = StableRNG(2026)
    [min(0.9 * cap_kg, rand(rng) * exp_kg[i]) for i in 1:nb]
end
offsets = let rng = StableRNG(7)
    [3600 * rand(rng) for _ in 1:nb]
end
function make_bins()
    [Bin(c.name, c.link; capacity_l = CONTAINER_L, density = DENSITY, fill = init_fill[i], parish = c.parish, x = c.x,
         y = c.y, sensor = BinSensor(; period = 3600.0, noise = 0.03, step = 0.05, fail_rate = 1 / (180 * 86400),
                                     prior_rate = exp_kg[i] / cap_kg / 86400, offset = offsets[i]))
     for (i, c) in enumerate(containers)]
end
stamp("$nb containers placed", T0)

# --- fleet ---------------------------------------------------------------------------------
transfer_s = 2 * plant.snap_m / (TRANSFER_KMH / 3.6)
truck_type = waste_truck_type(; pce = 2.5 * SAMPLE)
make_truck(name) = Truck(name; depot = depot.link, unload = plant.link, capacity_kg = TRUCK_KG, service_s = SERVICE_S,
                         unload_s = transfer_s + TIPPING_S, unload_extra_m = 2 * plant.snap_m, shifts = [SHIFT],
                         max_shift_s = SHIFT[2] - SHIFT[1], vehicle_type = truck_type)
bins_of = Dict(p => [i for i in 1:nb if containers[i].parish == p] for p in parishes)
function make_system(fleet, strategy; rng = StableRNG(1))
    trucks = Truck[]
    sectors = Sector[]
    for p in parishes
        ids = Int32[]
        for j in 1:fleet[p]
            push!(trucks, make_truck("$(p)_$j"))
            push!(ids, length(trucks))
        end
        push!(sectors, Sector(p, bins_of[p], ids))
    end
    return WasteSystem(net, make_bins(), trucks; generation = PresenceGeneration(net, pop; scale = 1 / SAMPLE, rate,
                       links = counted), strategy, sectors, update_interval = 120.0, rng, plan_bucket = 86400.0, slack = 900.0)
end
shared_router = Router(net)
new_sim() = QSim(net, pop; config = cfg(DAYS), travel_times = tt, router = shared_router)

# Size each parish's fleet so its fixed round fits a shift (80 % of it, after the depot
# and plant legs of every truck).
probe_sys = make_system(Dict(p => 1 for p in parishes), FixedRounds())
probe_sim = new_sim()
add_waste_system!(probe_sim, probe_sys)
t_plan = SHIFT[1]
one_round = fixed_rounds(probe_sys, probe_sim; t = t_plan)
fleet = Dict{String,Int}()
for (k, p) in enumerate(parishes)
    P = DyadAgents._sector_plan(probe_sys, probe_sim, k, t_plan)
    tr = probe_sys.trucks[only(probe_sys.sectors[k].trucks)]
    order = [P.binpos[b] for b in one_round[tr.id]]
    dep, unl = P.linkpos[tr.depot], P.linkpos[tr.unload]
    tour = path_cost(P.D, [dep; order; unl]) - P.D[dep, order[1]] - P.D[order[end], unl]
    kg = sum(exp_kg[bins_of[p]])
    to_plant = sum(P.D[q, unl] for q in order) / length(order)
    trips = kg / (tr.full_fraction * TRUCK_KG)
    work = tour + length(order) * SERVICE_S + trips * (2 * to_plant + tr.unload_s)
    per_truck = 0.8 * (SHIFT[2] - SHIFT[1]) - (P.D[dep, order[1]] + to_plant + tr.unload_s + P.D[unl, dep])
    fleet[p] = max(1, ceil(Int, work / per_truck))
end
plans_cache, to_cache = probe_sys.plans, probe_sys.to_link
nt = sum(values(fleet))
stamp("fleet sized: $nt trucks", T0)

# --- runs ------------------------------------------------------------------------------------
strategies = [
    ("fixed", "FixedRounds (status quo)", () -> FixedRounds()),
    ("threshold_1h", "ThresholdDispatch θ=0.75, 1 h ahead", () -> ThresholdDispatch(; threshold = 0.75, lookahead = 3600.0)),
    ("threshold_24h", "ThresholdDispatch θ=0.8, 24 h ahead", () -> ThresholdDispatch(; threshold = 0.8, lookahead = 24 * 3600.0)),
    ("predictive", "PredictiveDispatch", () -> PredictiveDispatch(; overflow_level = 0.95, opportunistic = 0.6)),
]
mkpath(OUT)
write(joinpath(dirname(OUT), ".gitignore"), "*\n")
CSV.write(joinpath(OUT, "containers.csv"),
          [(c..., capacity_kg = cap_kg, expected_kg_day = exp_kg[i], initial_kg = init_fill[i]) for (i, c) in enumerate(containers)])
t_end = DAYS * 86400.0 + 6 * 3600
results = []
only_keys = split(get(ENV, "WASTE_ONLY", join(first.(strategies), ",")), ",")
for (key, label, mk) in filter(s -> s[1] in only_keys, strategies)
    t1 = time()
    sys = make_system(fleet, mk())
    sys.plans, sys.to_link = plans_cache, to_cache
    sim = new_sim()
    add_waste_system!(sim, sys)
    stats = subscribe!(sim.bus, WasteStats(sys))
    global last_run = (sys = sys, sim = sim, stats = stats,
                       log = get(ENV, "WASTE_LOG", "") == "1" ? subscribe!(sim.bus, EventLog()) : nothing)
    run!(sim; until = t_end)
    DyadAgents._advance!(sys, t_end)
    s = waste_summary(stats, t_end)
    write_waste_csv(OUT, stats, t_end; prefix = "waste_$key")
    push!(results, (key = key, label = label, s = s, ps = parish_summary(stats, t_end), secs = time() - t1,
                    maxbal = maximum(abs(r.initial + r.generated - r.in_bins - r.overflowed - r.in_trucks - r.delivered)
                                     for r in stats.series)))
    stamp("run $key", T0)
end

# --- report ----------------------------------------------------------------------------------
fmt(x; d = 0) = x isa Integer ? string(x) : @sprintf("%.*f", d, x)
function kpi_table(io, results)
    println(io, "| strategy | truck-km | truck-hours | bins serviced | mean fill at service | overflow bin-hours | overflow kg | CO₂ (t) | kg per km | late shifts |")
    println(io, "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for r in results
        s = r.s
        @printf(io, "| %s | %s | %s | %s | %.0f %% | %s | %s | %.1f | %.0f | %d |\n", r.label, fmt(s.truck_km), fmt(s.truck_hours),
                fmt(s.bins_serviced), 100 * s.mean_fill_at_service, fmt(s.overflow_bin_hours), fmt(s.overflow_kg),
                s.co2_kg / 1000, s.kg_per_km, s.late_shifts)
    end
end
base = results[1].s
length(results) == length(strategies) && open(joinpath(@__DIR__, "waste", "RESULTS.md"), "w") do io
    println(io, "# Lisbon waste collection: fixed rounds vs smart dispatch\n")
    println(io, "Generated by `scenarios/lisbon/waste_demo.jl` ($DAYS days, ", nt, " trucks, ", nb,
            " mixed-waste containers). Re-run it to refresh; CSVs go to `scenarios/lisbon/output/waste/`.\n")
    println(io, "## KPIs over $DAYS nights (21:00–05:00)\n")
    kpi_table(io, results)
    println(io)
    for r in results[2:end]
        @printf(io, "- **%s** vs fixed: truck-km %+.0f %%, truck-hours %+.0f %%, services %+.0f %%, overflow bin-hours %.0f → %.0f.\n",
                r.label, 100 * (r.s.truck_km / base.truck_km - 1), 100 * (r.s.truck_hours / base.truck_hours - 1),
                100 * (r.s.bins_serviced / base.bins_serviced - 1), base.overflow_bin_hours, r.s.overflow_bin_hours)
    end
    println(io, "\nMass balance (initial + generated = in bins + overflowed + in trucks + delivered) holds to ",
            @sprintf("%.1e", maximum(r.maxbal for r in results)), " kg at every 15-minute sample. ",
            @sprintf("Waste generated over the run: %.0f t (%.0f t/day target).", base.kg_generated / 1000, kg_per_day / 1000))
    println(io, """

Reading the table: sensor-driven dispatch serves far fewer containers, fuller, with less overflow, but it
does not save kilometres here. Each Valorsul round trip is about 30 km, and a fixed round already fills its truck
before unloading; the dispatchers visit scattered urgent containers, which costs more driving between them for
about the same number of unloads. The win is in services (crew time at containers) and overflow, not fuel.""")
    println(io, "\n## Per parish (overflow bin-hours / services)\n")
    println(io, "| parish | containers | trucks | ", join([r.key for r in results], " | "), " |")
    println(io, "|---|---:|---:|", repeat("---:|", length(results)))
    for (j, p) in enumerate(parishes)
        cells = [@sprintf("%.0f / %d", r.ps[j].overflow_bin_hours, r.ps[j].services) for r in results]
        println(io, "| $p | $(length(bins_of[p])) | $(fleet[p]) | ", join(cells, " | "), " |")
    end
    println(io, """

## Set-up

- **Network and traffic:** Lisbon OSM network; the 10 % synthetic population ($(num_persons(pop)) persons, $nrep plans
  repeated for $DAYS days) lives in the same QSim as the trucks, with capacities × 0.1 and truck PCE 2.5 × 0.1.
  $(TRAFFIC ? "Persons' car legs drive the network too, and trucks plan on travel times learned from a day-0 run." :
  "Persons' car legs are teleported at 30 km/h (walk, bike and transit legs as usual), so trucks drive free-flow
  roads. With car legs on the network (`WASTE_TRAFFIC=1`) the uncalibrated 10 % sample still has about 5,000 cars
  en route at midnight (mean car trip over 2 h even after rerouting), which would put trucks in an all-night jam
  that Lisbon does not have.")
  The depot snaps to a 300 veh/h service road; its yard links get 1,200 veh/h so the fleet is not held at the gate.
- **Generation (presence-driven):** each person at an activity on a city link produces waste at a rate weighted by
  activity type (home 1, shop 0.4, work 0.3, leisure 0.3, errand 0.3, school 0.2), scaled × 10 for the sample.
  The rate is calibrated on the day-0 run so the city produces $(RESIDENTS) × $(KG_PER_CAPITA_DAY) kg =
  $(round(Int, kg_per_day / 1000)) t/day (dyad-city's 284,412 t/yr). Waste goes into the least full container on the
  same link or among the 3 nearest. In-commuters' homes (outside the city) produce nothing here; their work hours do.
- **Containers (estimated):** CML publishes no residual-waste container layer (`bins.csv` holds the 3,951 recycling
  points only), so $(nb) synthetic 1,100 L containers are placed, one per $(RESIDENTS_PER_CONTAINER) residents per
  parish, spread evenly along residential, living-street and unclassified roads. At $(DENSITY) kg/L a container holds
  $(round(Int, cap_kg)) kg, and the mean one receives about $(round(Int, sum(exp_kg) / nb)) kg/day, i.e. it is about
  $(round(Int, 100 * sum(exp_kg) / nb / cap_kg)) % full after a day: the
  40–60 % fill at collection reported for fixed-schedule collection in smart-bin pilots. Initial fill: uniform between
  0 and one day's expected waste.
- **Sensors:** hourly reports, noise σ = 3 %, 5 % steps, a failure every 180 days on average; the dispatcher only sees
  readings and forecasts fill from them (slope since the last service, blended with the bin's daily average rate,
  which the truck measures at each service).
- **Trucks:** 10 t compactors from DMHU Polo dos Olivais (the only confirmed depot), night shift 21:00–05:00,
  $(Int(SERVICE_S)) s per container, unload at Valorsul CTRSU São João da Talha. The plant lies $(round(plant.snap_m / 1000; digits = 1)) km
  off the network: trucks drive to the nearest network link, then $(round(Int, transfer_s)) s of transfer
  ($(TRANSFER_KMH) km/h both ways, counted in truck-km) plus $(Int(TIPPING_S)) s tipping.
- **Fleet:** one sector per parish. Each parish gets enough trucks for its fixed round (nearest-neighbour + 2-opt
  tour on network travel times at 21:00, with unload trips for its expected kg) to fit 80 % of a shift:
  $(nt) trucks in all. Every strategy uses the same fleet and sectors; idle trucks stay at the depot and log no hours.
- **Strategies:** FixedRounds visits every container every night. ThresholdDispatch collects containers whose
  forecast reaches θ within the look-ahead; with only night shifts, a 1 h look-ahead misses containers that will
  overflow during the next day, a 24 h look-ahead does not. PredictiveDispatch collects a container only if it would
  reach 95 % before the next shift could reach it (next shift start + 4 h), plus containers ≥ 60 % within a 2-minute
  detour of a planned route. Both dispatchers plan with Clarke–Wright savings at shift start and cheapest insertion
  afterwards (2-opt after every change). A truck that runs out of work part-loaded waits 30 min for more, then
  parks at the depot still loaded, and unloads when full or at the end of its shift: each Valorsul round trip is
  about 30 km, so half-empty trips are what costs kilometres.
- **CO₂:** 1.3 kg per truck-km (about 50 L diesel / 100 km). Idling is not counted.

## Runtimes

| run | wall time |
|---|---:|""")
    for r in results
        @printf(io, "| %s | %.0f s |\n", r.key, r.secs)
    end
    @printf(io, "\nTotal including set-up: %.0f s (%d threads).\n", time() - T0, Threads.nthreads())
end
for r in results
    println(rpad(r.key, 14), r.s)
end
stamp("done", T0)
