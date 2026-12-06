# Lisbon waste collection for the co-simulation: the containers, fleet and
# FixedRounds strategy of scenarios/lisbon/waste_demo.jl (see waste/RESULTS.md for
# every estimate), built as a function. Returns `make(unload_open)` building a fresh
# WasteSystem whose trucks consult `unload_open` at Valorsul.
using DyadAgents
using DyadAgents: CSV
using StableRNGs

const WASTE_RESIDENTS = 545_796
const KG_PER_CAPITA_DAY = 1.42766
const RESIDENTS_PER_CONTAINER = 40
const CONTAINER_L = 1100.0
const DENSITY = 0.12
const SERVICE_S = 45.0
const TRUCK_KG = 10_000.0
const SHIFT = (21 * 3600.0, 29 * 3600.0)
const TRANSFER_KMH = 50.0
const TIPPING_S = 600.0

"Raise the depot's yard links to 1,200 veh/h, as the waste demo does; mutates `net`."
function open_depot_yard!(net, depot_link)
    near = Set(Int32[net.links[depot_link].from, net.links[depot_link].to])
    for l in net.links
        (l.from in near || l.to in near) && l.capacity_vph <= 300 && l.length_m <= 300 || continue
        net.links[l.id] = Link(l.id, l.name, l.from, l.to, l.length_m, l.freespeed_mps, l.lanes, 1200.0, l.modes)
    end
end

function lisbon_waste(net, pop, fac)
    node_parish = Dict(String(r.id) => coalesce(r.parish, "") for r in
                       CSV.File(joinpath(LISBON_DIR, "network", "nodes.csv.gz"); types = Dict(:id => String, :parish => String)))
    highway = fill("", num_links(net))
    for r in CSV.File(joinpath(LISBON_DIR, "network", "links.csv.gz"); types = Dict(:id => String, :highway => String))
        highway[link_id(net, r.id)] = coalesce(r.highway, "")
    end
    link_parish = [get(node_parish, net.nodes[l.from].name, "") for l in net.links]
    fac_row(id) = only(r for r in fac.waste_facilities if r.facility_id == id)
    depot, plant = fac_row("cml_dmhu_olivais"), fac_row("valorsul_ctrsu_sjt")
    open_depot_yard!(net, depot.link)

    # day 0 with teleported legs: where people are, for the generation rate
    excluded = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual", "subway", "footway", ""])
    counted = BitVector(link_parish[l] != "" && !(highway[l] in excluded) for l in 1:num_links(net))
    residents = Dict{String,Int}()
    for p in pop.persons
        z = get(p.attributes, "home_zone", "")
        startswith(z, "gw_") || (residents[z] = get(residents, z, 0) + 1)
    end
    gen0 = PresenceGeneration(net, pop; scale = 1 / SAMPLE, links = counted)
    sim0 = QSim(net, pop; config = SimConfig(; end_time = 86400.0, flow_capacity_factor = SAMPLE,
                                             storage_capacity_factor = SAMPLE, network_modes = Symbol[]))
    subscribe!(sim0.bus, gen0)
    run!(sim0; until = 86400)
    generate!((l, kg) -> nothing, gen0, 86400.0)
    kg_per_day = WASTE_RESIDENTS * KG_PER_CAPITA_DAY
    rate = presence_rate(DEFAULT_ACTIVITY_WEIGHTS, copy(gen0.ps_type), kg_per_day; scale = 1 / SAMPLE)
    link_kg_day = rate / SAMPLE .* gen0.link_ws

    # containers along each parish's streets in proportion to the waste produced there
    parishes = sort!(collect(keys(residents)))
    ntotal = round(Int, WASTE_RESIDENTS / RESIDENTS_PER_CONTAINER)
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
    make_bins() = [Bin(c.name, c.link; capacity_l = CONTAINER_L, density = DENSITY, fill = init_fill[i], parish = c.parish,
                       x = c.x, y = c.y, sensor = BinSensor(; period = 3600.0, noise = 0.03, step = 0.05,
                                                             fail_rate = 1 / (180 * 86400),
                                                             prior_rate = exp_kg[i] / cap_kg / 86400, offset = offsets[i]))
                   for (i, c) in enumerate(containers)]

    transfer_s = 2 * plant.snap_m / (TRANSFER_KMH / 3.6)
    truck_type = waste_truck_type(; pce = 2.5 * SAMPLE)
    make_truck(name) = Truck(name; depot = depot.link, unload = plant.link, capacity_kg = TRUCK_KG, service_s = SERVICE_S,
                             unload_s = transfer_s + TIPPING_S, unload_extra_m = 2 * plant.snap_m, shifts = [SHIFT],
                             max_shift_s = SHIFT[2] - SHIFT[1], vehicle_type = truck_type)
    bins_of = Dict(p => [i for i in 1:nb if containers[i].parish == p] for p in parishes)
    function make_system(fleet; unload_open = Ref(true))
        trucks, sectors = Truck[], Sector[]
        for p in parishes
            ids = Int32[]
            for j in 1:fleet[p]
                push!(trucks, make_truck("$(p)_$j"))
                push!(ids, length(trucks))
            end
            push!(sectors, Sector(p, bins_of[p], ids))
        end
        return WasteSystem(net, make_bins(), trucks; generation = PresenceGeneration(net, pop; scale = 1 / SAMPLE, rate,
                           links = counted), strategy = FixedRounds(), sectors, update_interval = 120.0, rng = StableRNG(1),
                           plan_bucket = 86400.0, slack = 900.0, unload_open)
    end

    # fleet: each parish's fixed round fits 80 % of a shift (free-flow planning, as in the demo)
    probe_sys = make_system(Dict(p => 1 for p in parishes))
    probe_sim = QSim(net, pop; config = SimConfig(; network_modes = Symbol[]))
    add_waste_system!(probe_sim, probe_sys)
    one_round = fixed_rounds(probe_sys, probe_sim; t = SHIFT[1])
    fleet = Dict{String,Int}()
    for (k, p) in enumerate(parishes)
        P = DyadAgents._sector_plan(probe_sys, probe_sim, k, SHIFT[1])
        tr = probe_sys.trucks[only(probe_sys.sectors[k].trucks)]
        order = [P.binpos[b] for b in one_round[tr.id]]
        dep, unl = P.linkpos[tr.depot], P.linkpos[tr.unload]
        tour = path_cost(P.D, [dep; order; unl]) - P.D[dep, order[1]] - P.D[order[end], unl]
        kg = sum(exp_kg[bins_of[p]])
        to_plant = sum(P.D[q, unl] for q in order) / length(order)
        work = tour + length(order) * SERVICE_S + kg / (tr.full_fraction * TRUCK_KG) * (2 * to_plant + tr.unload_s)
        per_truck = 0.8 * (SHIFT[2] - SHIFT[1]) - (P.D[dep, order[1]] + to_plant + tr.unload_s + P.D[unl, dep])
        fleet[p] = max(1, ceil(Int, work / per_truck))
    end
    return (; make = gate -> make_system(fleet; unload_open = gate), ncontainers = nb, ntrucks = sum(values(fleet)),
            kg_per_day)
end
