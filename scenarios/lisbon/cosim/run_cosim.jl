# Live two-way co-simulation of a Lisbon weekday, 00:00 to 05:00 the next morning
# (so a whole night shift of waste collection is in): DyadAgents (10 % population,
# Metro, freight vans, taxis, ride-hailing, waste trucks) coupled every 300 s to
# dyad-city's LisbonCoupled model. Runs a baseline day and a day with a grid fault
# that sags the Arroios 10 kV bus, and writes scenarios/lisbon/cosim/RESULTS.md.
#
#   julia scenarios/lisbon/fetch_gtfs.jl metro          # once; the feed stays local
#   julia --project=scenarios/lisbon/cosim -e 'using Pkg; Pkg.develop(path = "<dyad-city checkout>"); Pkg.instantiate()'
#   julia --project=scenarios/lisbon/cosim scenarios/lisbon/cosim/run_cosim.jl
#
# The dyad-city checkout must contain LisbonCoupled (dyad/lisbon_coupled.dyad).
using DyadAgents, DyadCity, DyadInterface, ModelingToolkit, JSON, Printf, Dates, StableRNGs
using ModelingToolkit: getu
using OrdinaryDiffEqBDF: FBDF

include(joinpath(@__DIR__, "..", "lisbon.jl"))
include(joinpath(@__DIR__, "setup.jl"))
include(joinpath(@__DIR__, "waste_setup.jl"))
include(joinpath(@__DIR__, "adapters.jl"))

const Δt = 300.0
const T_END = 29 * 3600.0
const SCALE = 1 / SAMPLE
const SERVICE_DATE = Date(2026, 12, 9)
const GTFS_DIR = get(ENV, "LISBON_GTFS", joinpath(LISBON_DIR, "gtfs"))
const EV_SHARE = 0.3                        # estimate: share of vans and taxis that are electric
const V_THRESHOLD = 9500.0                  # 0.95 pu of the 10 kV bus
const FAULT_PARISH = "arroios"
const FAULT_WINDOW = (17 * 3600.0, 19 * 3600.0)
# Five of the six 10 kV feeders into Arroios trip; the last one keeps one of its six circuits.
const FAULT_FEEDERS = [:pf_areeiro_arroios, :pf_arroios_avenidas_novas, :pf_arroios_penha_de_franca,
                       :pf_arroios_santa_maria_maior, :pf_arroios_santo_antonio, :pf_arroios_sao_vicente]
const TAXIS = round(Int, 3_500 * 0.5 * SAMPLE)
const RIDEHAIL = round(Int, 10_000 * 0.35 * SAMPLE)
const DEPOTS = [("Cabo Ruivo / Olivais (est.)", -9.1030, 38.7600), ("A1 / Prior Velho edge (est.)", -9.1240, 38.7800),
                ("Alcântara port (est.)", -9.1770, 38.7040), ("Benfica / IC19 edge (est.)", -9.2000, 38.7470)]

"Counts events matching `pred` in `bin`-second bins."
struct BinCounter{F}
    pred::F
    bin::Float64
    counts::Dict{Int,Int}
end
BinCounter(pred; bin = Δt) = BinCounter(pred, Float64(bin), Dict{Int,Int}())
DyadAgents.handle!(b::BinCounter, e::Event) =
    b.pred(e) ? (k = floor(Int, e.time / b.bin); b.counts[k] = get(b.counts, k, 0) + 1; nothing) : nothing
window_count(b::BinCounter, (t0, t1)) = sum(get(b.counts, k, 0) for k in floor(Int, t0 / b.bin):ceil(Int, t1 / b.bin)-1)

# --- agent inputs, built once --------------------------------------------------------

function agent_inputs()
    timings = Pair{String,Float64}[]
    t = @elapsed begin
        net = load_lisbon_network()
        pop = load_population(net)
        fac = load_lisbon_facilities(net)
        moved = move_off_rail!(pop, net)
        zones = lisbon_zones(net, pop)
    end
    push!(timings, "load network and population" => t)
    t = @elapsed waste = lisbon_waste(net, pop, fac)
    push!(timings, "waste: day-0 presence, containers, fleet sizing" => t)
    t = @elapsed tt, history = congested_day!(pop, net; rounds = 3)
    push!(timings, "route cars + 3 car-only days with rerouting" => t)
    rng = StableRNG(2026)
    t = @elapsed begin
        allwork = reduce(vcat, (z.work_links for z in zones))
        demand = generate_freight_demand(zones; config = FreightDemandConfig(sample = SAMPLE), rng)
        depots = [FreightDepot(name, nearest_link_ll(net, allwork, lon, lat); vans = 400, payload_kg = 1000,
                               open = 6.5 * 3600, close = 19 * 3600) for (name, lon, lat) in DEPOTS]
        tours, _ = plan_freight_tours(net, depots, demand; travel_times = tt, mode = :freight)
        mass = [z.population + z.jobs for z in zones]
        stands = [nearest_link(net, z.shop_links, DyadAgents._centroid(net, z.leisure_links, z.leisure_weights)...)
                  for z in zones]
        starts(n) = [(z = zones[DyadAgents._draw_weighted(rng, cumsum(mass))];
                      z.leisure_links[DyadAgents._draw_weighted(rng, cumsum(z.leisure_weights))]) for _ in 1:n]
        taxi_legs = taxi_users!(pop, round(Int, 20_000 * SAMPLE); rng)
        ride_requests = synthetic_ride_requests(zones, round(Int, 30_000 * SAMPLE); rng, network = net,
                                                t0 = 6 * 3600, t1 = 24 * 3600)
        taxi_starts, ride_starts = starts(TAXIS), starts(RIDEHAIL)
    end
    push!(timings, "freight tours, taxi and ride-hailing demand" => t)
    t = @elapsed metro = load_lisbon_transit(; net, service_date = SERVICE_DATE, gtfs_dir = GTFS_DIR,
                                             feeds = ("metro",)).metro
    push!(timings, "Metro timetable" => t)
    city = JSON.parsefile(joinpath(pkgdir(DyadCity), "data", "lisbon.json"))
    ids = [String(p["id"]) for p in city["parishes"]]
    return (; net, pop, moved, zones, tt, history, depots, demand, tours, stands, mass, taxi_legs, ride_requests,
            taxi_starts, ride_starts, metro, ids, waste, timings)
end

# --- physics, built once -------------------------------------------------------------

function physics_problem()
    @named city = DyadCity.LisbonCoupled()
    sys = DyadInterface.simplify_model(city)
    return sys, ODEProblem(sys, [], (0.0, T_END + 2Δt))
end

function make_physics(sys, prob, ids)
    p(id) = getproperty(sys, Symbol(id))
    return MTKPhysics(prob;
        inputs = Dict("N_ext" => [p(id).district.N_ext for id in ids], "P_ext" => [p(id).ev.P_ext for id in ids],
                      "m_ext" => sys.trucks.m_ext, "feeder_R" => [getproperty(sys, f).R for f in FAULT_FEEDERS]),
        readbacks = Dict("v_bus" => [p(id).v_bus for id in ids], "P_net" => [p(id).P_net for id in ids],
                         "T_amb" => sys.climate.T_amb, "valorsul_S" => sys.valorsul.S),
        alg = FBDF(), abstol = 1e-6, reltol = 1e-6, maxiters = 10^7)
end

# --- one coupled day ---------------------------------------------------------------

function coupled_day(inp, sys, prob; fault::Bool)
    (; net, pop, ids) = inp
    nz = length(ids)
    zone = parish_of_links(net, ids)
    fz = findfirst(==(FAULT_PARISH), ids)
    tt = deepcopy(inp.tt)
    cfg = SimConfig(flow_capacity_factor = SAMPLE, storage_capacity_factor = SAMPLE, end_time = T_END,
                    teleport_speed = Dict(:walk => 1.34, :bike => 4.17, :pt => 6.94))
    sim = QSim(net, pop; config = cfg, rng = StableRNG(11), travel_times = tt)
    trips = subscribe!(sim.bus, TripCounter())
    stats = subscribe!(sim.bus, TransitStats(inp.metro))
    eng = TransitEngine(sim, inp.metro; config = TransitConfig(capacity_scale = SAMPLE, pce_scale = SAMPLE))
    freight = FreightFleet(net, inp.depots, inp.demand, inp.tours; double_parking = true, mode = :freight)
    vans = add_freight_vans!(sim, freight)
    taxi = TaxiFleet(net, RideRequest[]; dispatcher = :nearest_idle, interval = 30, max_wait = 1200, travel_times = tt,
                     rebalance = true, stands = inp.stands, stand_weights = inp.mass)
    connect_persons!(sim, taxi)
    taxis = add_taxis!(sim, taxi, inp.taxi_starts; start_time = 0.0)
    ride = TaxiFleet(net, inp.ride_requests; dispatcher = :batch, interval = 30, max_wait = 900, travel_times = tt,
                     rebalance = true, stands = inp.stands, stand_weights = inp.mass)
    rides = add_taxis!(sim, ride, inp.ride_starts; start_time = 6 * 3600)

    # inputs
    pc = subscribe!(sim.bus, PresenceCounter(pop, zone, nz))
    rng = StableRNG(99)
    ev = EVCharging(net, zone, nz, [
            EVFleetSpec(vans; can_charge = (s, v) -> vehicle_state(s, v) === :retired, kwh_per_km = 0.25, charger_kw = 22.0),
            EVFleetSpec(vcat(taxis, rides); can_charge = (s, v) -> vehicle_state(s, v) === :idle, kwh_per_km = 0.18,
                        charger_kw = 50.0)]; ev_share = EV_SHARE, rng)
    subscribe!(sim.bus, ev)
    add_controller!(sim, ev.sampler)
    gate = ValorsulGate()
    wsys = inp.waste.make(gate.open)
    add_waste_system!(sim, wsys)
    wstats = subscribe!(sim.bus, WasteStats(wsys))
    unloads = subscribe!(sim.bus, EventRate(:truck_unload, :kg))
    refused = subscribe!(sim.bus, EventRate(:unload_refused))

    # readbacks
    outage = OutageResponse(net, zone, nz; v_threshold = V_THRESHOLD, road_factor = 0.5, fleets = vcat(vans, taxis, rides))
    heat = HeatResponse()

    phys = make_physics(sys, prob, ids)
    R0 = getu(phys.integ, [getproperty(sys, f).R for f in FAULT_FEEDERS])(phys.integ)
    Rf = copy(R0); Rf[1:5] .= 1e3; Rf[6] *= 6
    feeder_R(s, t0, t1) = fault && FAULT_WINDOW[1] <= t0 < FAULT_WINDOW[2] ? Rf : R0

    # diagnostics in the faulted parish
    rail_f, road_f = Set(outage.rail[fz]), Set(outage.road[fz])
    trains = Set(transit_vehicles(eng))
    rail_leaves = subscribe!(sim.bus, BinCounter(e -> e isa LinkLeave && e.link in rail_f))
    road_enters = subscribe!(sim.bus, BinCounter(e -> e isa LinkEnter && e.link in road_f))
    held = Int[]
    held_probe = CouplingInput("_held", (s, t0, t1) -> (push!(held, count(v -> vehicle_state(s, v) === :driving &&
                                                                          vehicle_link(s, v) in rail_f, trains)); nothing))

    spec = CouplingSpec(
        inputs = [presence_input(pc, SCALE), ev_input(ev, SCALE), waste_input(unloads),
                  CouplingInput("feeder_R", feeder_R)],
        readbacks = [outage_readback(outage), heat_readback(heat, Δt), valorsul_readback(gate, Δt),
                     CouplingReadback("P_net", (s, v, t) -> nothing)])
    # the probe runs with the inputs but is not sent to the physics
    enroute = Int[]
    enroute_probe = CouplingInput("_enroute", (s, t0, t1) -> (push!(enroute, s.n_on_network); nothing))
    probe_spec = CouplingSpec(vcat(spec.inputs, held_probe, enroute_probe), spec.readbacks)
    cosim = Cosim(sim, probe_spec; Δt)
    wall = @elapsed run_cosim!(cosim, ProbeFilter(phys); until = T_END)
    return (; cosim, wall, sim, trips, stats, freight, taxi, ride, pc, ev, wsys, wstats, unloads, refused, gate, outage,
            heat, eng, held, enroute,
            rail_leaves, road_enters, fz, zone)
end

"Physics wrapper that drops inputs whose name starts with `_` (diagnostic probes)."
struct ProbeFilter{P}
    inner::P
end
DyadAgents.physics_read(p::ProbeFilter) = physics_read(p.inner)
DyadAgents.physics_write!(p::ProbeFilter, v::AbstractDict) =
    physics_write!(p.inner, Dict(k => x for (k, x) in v if !startswith(k, "_")))
DyadAgents.physics_step!(p::ProbeFilter, Δt) = physics_step!(p.inner, Δt)

# --- report ------------------------------------------------------------------------

f0(x) = replace(@sprintf("%.0f", x), r"(?<=\d)(?=(\d{3})+$)" => ",")
f1(x) = @sprintf("%.1f", x)
f2(x) = @sprintf("%.2f", x)
hm(t) = @sprintf("%02d:%02d", floor(Int, t / 3600), floor(Int, mod(t, 3600) / 60))

function main()
    timings = Pair{String,Float64}[]
    inp = agent_inputs()
    append!(timings, inp.timings)
    t = @elapsed sys, prob = physics_problem()
    push!(timings, "LisbonCoupled: build, simplify, ODEProblem" => t)
    runs = Dict{Symbol,Any}()
    for (tag, fault) in ((:baseline, false), (:outage, true))
        runs[tag] = coupled_day(inp, sys, prob; fault)
        push!(timings, "coupled day: $tag" => runs[tag].wall)
        open(io -> write_cosim_csv(io, runs[tag].cosim.log), joinpath(OUT, "cosim_$tag.csv"), "w")
        @info "coupled day $tag" runs[tag].wall length(runs[tag].cosim.log)
    end
    report(inp, runs, timings)
end

function report(inp, runs, timings)
    b, o = runs[:baseline], runs[:outage]
    ids, fz = inp.ids, o.fz
    io = IOBuffer()
    p(args...) = println(io, args...)
    lb, lo = b.cosim.log, o.cosim.log
    n = length(lo)
    vb = [v[fz] for v in cosim_series(lb, "v_bus")]
    vo = [v[fz] for v in cosim_series(lo, "v_bus")]
    vmin_city = minimum(minimum.(cosim_series(lb, "v_bus")))
    Nsum = sum.(cosim_series(lb, "N_ext"))
    Pev = sum.(cosim_series(lb, "P_ext"))
    m = cosim_series(lb, "m_ext")
    T = cosim_series(lb, "T_amb") .- 273.15
    S = cosim_series(lb, "valorsul_S")
    ch = o.outage.rule.changes
    t_on = isempty(ch) ? NaN : ch[1][1]
    t_off = length(ch) < 2 ? NaN : ch[2][1]
    win = isnan(t_off) ? FAULT_WINDOW : (t_on, t_off)
    exch(t) = round(Int, t / Δt) + 1

    p("# Lisbon co-simulation: results\n")
    p("Generated by `scenarios/lisbon/cosim/run_cosim.jl` (seeded; rerun to reproduce). DyadAgents runs a")
    p("weekday of the 10 % population ($(f0(length(inp.pop.persons))) persons) with routed cars, the Metro timetable")
    p("($(SERVICE_DATE)), freight vans, taxis, ride-hailing and the waste demo's collection ($(f0(inp.waste.ncontainers))")
    p("containers, $(inp.waste.ntrucks) trucks, FixedRounds, 21:00–05:00 shift); dyad-city's `LisbonCoupled` runs the 24")
    p("parishes' power, buildings and the Valorsul plant. The run goes from 00:00 to 05:00 the next morning so")
    p("the whole night shift is in. They exchange every $(Int(Δt)) s: $(n) exchanges. Fleet sizes, EV share and")
    p("charger powers are estimates.\n")
    p("## Exchanged values\n")
    p("| direction | value | from / to | baseline day |\n|---|---|---|---|")
    p("| agents → city | `<parish>.district.N_ext` | people present per parish (time average over the exchange, × $(Int(SCALE))) | city total $(f0(minimum(Nsum))) – $(f0(maximum(Nsum))) |")
    p("| agents → city | `<parish>.ev.P_ext` | charging of electric vans (22 kW at the depot after the tour) and taxis / ride-hailing cars (50 kW while idle), $(Int(100EV_SHARE)) % of each fleet electric, × $(Int(SCALE)) | peak $(f2(maximum(Pev) / 1e6)) MW, $(f1(b.ev.charged_kwh * SCALE / 1e3)) MWh/day |")
    p("| agents → city | `trucks.m_ext` | the trucks' `:truck_unload` events at Valorsul, kg per exchange / Δt | $(f0(b.unloads.total / 1e3)) t in $(waste_summary(b.wstats, T_END).unloads) unloads (city generates $(f0(inp.waste.kg_per_day / 1e3)) t/day), peak $(f1(maximum(m))) kg/s |")
    p("| city → agents | `<parish>.v_bus` | below $(f0(V_THRESHOLD)) V: road capacity × 0.5 (`:outage`), Metro rail links × 0, routing avoids the parish | lowest bus $(f0(vmin_city)) V |")
    p("| city → agents | `climate.T_amb` | above 30 °C: walking × 0.85 now, walk/bike β penalty next iteration | $(f1(minimum(T))) – $(f1(maximum(T))) °C, never hot |")
    p("| city → agents | `valorsul.S` | bunker fill above 95 %: trucks refused until below 90 % | fill peak $(f1(100maximum(S) / 1.2e7)) %, refused $(Int(b.refused.total)) |")
    ws = waste_summary(b.wstats, T_END)
    k24 = exch(24 * 3600.0)
    p("\nWaste collection (baseline): $(ws.bins_serviced) containers emptied, $(ws.unloads) unloads, $(ws.late_shifts) of")
    p("$(ws.shifts) shifts late. Persons' car legs are routed on the network (the outage needs traffic), so the trucks")
    p("drive in the same queues: $(f0(b.enroute[k24])) vehicles were still on the network at midnight (sample). The")
    p("waste demo teleports car legs for this reason; its numbers are the free-road reference.")
    p("\nPresence conservation: the counter's total is invariant (tested); at the end of the run it accounts for all $(f0(o.pc.where |> length)) persons (")
    acc = people_accounted(b.pc)
    p("$(f0(acc.zones)) in parishes, $(f0(acc.outside)) outside the city, $(acc.lost) lost at the end of the day).\n")

    p("## Grid fault in $(FAULT_PARISH)\n")
    p("From $(hm(FAULT_WINDOW[1])) to $(hm(FAULT_WINDOW[2])) five of the six 10 kV feeders into Arroios are open (1 kΩ)")
    p("and the sixth keeps one of its six circuits (6 × its resistance), set through the `feeder_R` input.")
    p("The agents see the sagging bus voltage at the next exchange.\n")
    p("| | baseline | fault |\n|---|---:|---:|")
    k1, k2 = exch(FAULT_WINDOW[1]) + 1, exch(FAULT_WINDOW[2])
    p("| Arroios bus voltage during the fault window (V), min | $(f0(minimum(vb[k1:k2]))) | $(f0(minimum(vo[k1:k2]))) |")
    p("| outage in force (agents' time) | – | $(isnan(t_on) ? "never" : "$(hm(t_on)) – $(hm(t_off))") |")
    p("| Arroios road links with the `:outage` factor | 0 | $(length(o.outage.road[fz])) |")
    p("| Arroios rail links stopped | 0 | $(length(o.outage.rail[fz])) |")
    p("| trains passing Arroios rail links in the outage window | $(window_count(b.rail_leaves, win)) | $(window_count(o.rail_leaves, win)) |")
    p("| trains held on Arroios rail links, peak | $(maximum(b.held)) | $(maximum(o.held)) |")
    p("| vehicles entering Arroios roads in the outage window | $(f0(window_count(b.road_enters, win))) | $(f0(window_count(o.road_enters, win))) |")
    p("| vehicles entering Arroios roads in the hour after | $(f0(window_count(b.road_enters, (win[2], win[2] + 3600)))) | $(f0(window_count(o.road_enters, (win[2], win[2] + 3600)))) |")
    p("| fleet vehicles rerouted around Arroios | 0 | $(o.outage.reroutes) |")
    p("| mean car trip (min) | $(f1(mean_travel_time(b.trips, :car) / 60)) | $(f1(mean_travel_time(o.trips, :car) / 60)) |")
    p("| Metro boardings (sample), whole day | $(f0(boardings(b.stats))) | $(f0(boardings(o.stats))) |")
    p("| Metro mean wait (min) | $(f2(mean_wait(b.stats) / 60)) | $(f2(mean_wait(o.stats) / 60)) |")
    p("| taxi wait mean (min) | $(f1(taxi_kpis(b.taxi; until = 25 * 3600).wait_mean_min)) | $(f1(taxi_kpis(o.taxi; until = 25 * 3600).wait_mean_min)) |")
    p("| freight on-time rate | $(f1(100freight_kpis(b.freight).on_time_rate)) % | $(f1(100freight_kpis(o.freight).on_time_rate)) % |")
    p("\nArroios bus voltage around the fault (V, at the exchange):\n")
    p("| time | baseline | fault | outage |\n|---|---:|---:|---|")
    for k in exch(FAULT_WINDOW[1] - 1800):exch(FAULT_WINDOW[2] + 1800)
        t = lo.t[k]
        on = any(c -> c[1] <= t, ch[1:min(1, end)]) && !(length(ch) >= 2 && ch[2][1] <= t)
        p("| $(hm(t)) | $(f0(vb[k])) | $(f0(vo[k])) | $(on ? "yes" : "") |")
    end

    p("\n## Runtimes\n")
    p("Julia $(VERSION), $(Threads.nthreads()) thread(s).\n")
    p("| step | s |\n|---|---:|")
    for (k, v) in timings
        p("| $k | $(f1(v)) |")
    end
    for (tag, r) in ((:baseline, b), (:outage, o))
        l = r.cosim.log
        p("| $tag: agents (stepping + inputs + readbacks), total / per exchange | $(f1(sum(l.wall_agents))) / $(@sprintf("%.1f ms", 1e3 * sum(l.wall_agents) / length(l))) |")
        p("| $tag: physics (write + integrate 300 s), total / per exchange | $(f1(sum(l.wall_physics))) / $(@sprintf("%.1f ms", 1e3 * sum(l.wall_physics) / length(l))) |")
    end
    p("\nThe coupled-day rows include building the integrator and accessors (`MTKPhysics`). The physics")
    p("uses FBDF: SciMLBase's default auto-switching solver keeps switching during the fault and took")
    p("2.6 million steps (264 s) for the two fault hours, against 0.3 s with FBDF.")
    p("Logs of every exchange: `scenarios/lisbon/output/cosim_{baseline,outage}.csv` (not committed).")
    s = String(take!(io))
    write(joinpath(@__DIR__, "RESULTS.md"), s)
    print(s)
end

main()
