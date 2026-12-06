# Agent-side inputs of the co-simulation: the 10 % population with congested car
# routes, parish zones, freight tours, taxi customers. Same method and estimates as
# scenarios/lisbon/services_demo.jl (see services/RESULTS.md).
using DyadAgents
using DyadAgents: CSV
using StableRNGs, Random

const SAMPLE = 0.1
const DAY_END = 26 * 3600.0
const OUT = joinpath(LISBON_DIR, "output")

function load_population(net)
    mkpath(OUT)
    gz = joinpath(LISBON_DIR, "population", "lisbon_10pct.json.gz")
    return read_population_json(gz, net)
end

# Activities on rail-only links can't be reached by car; move them to the nearest car link.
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

# Parish zones for the demand generators: link pools by road class; residents and
# jobs from the sample's home and work zones.
function lisbon_zones(net, pop)
    dir = joinpath(LISBON_DIR, "network")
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

# Whole persons' public-transport legs switch to :taxi until about `n` legs do.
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

# Routed cars and a few car-only days, rerouting a share of drivers on the
# experienced travel times after each; returns the last travel times.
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
    return tt, history
end
