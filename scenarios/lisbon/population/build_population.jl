# Build the Lisbon synthetic population from dyad-city's parish data and the
# Lisbon road network. Run from the repository root:
#
#   julia --project=. scenarios/lisbon/population/build_population.jl
#
# Environment:
#   DYADAGENTS_LISBON_NETWORK  folder with nodes.csv[.gz], links.csv[.gz] and
#                              gateways.csv (nodes need `parish`, links `highway`)
#   DYADCITY_DIR               dyad-city checkout (data/lisbon.json,
#                              results/parish_summary.csv)
#   SAMPLE                     sample written to disk (default 0.1)

using DyadAgents
using StableRNGs: StableRNG
using Printf: @sprintf
const CSV = DyadAgents.CSV
const JSON = DyadAgents.JSON

const HERE = @__DIR__
const NETDIR = get(ENV, "DYADAGENTS_LISBON_NETWORK", normpath(joinpath(HERE, "..", "network")))
const CITYDIR = get(ENV, "DYADCITY_DIR", normpath(joinpath(HERE, "..", "..", "..", "..", "dyad-city")))
const SAMPLE = parse(Float64, get(ENV, "SAMPLE", "0.1"))
const SEED = 20171

# IMOB 2017 (INE 2018), residents of Lisboa municipality, all trips: car
# 45.1 % (driver/passenger split as AML, 46.0 : 13.0), walk+bike "above
# 30 %" (bike 0.5 % as AML), public transport the remainder.
const LISBON_MODE_TARGET = Dict(:car => 0.352, :ride => 0.099, :walk => 0.300, :bike => 0.005, :pt => 0.244)
# IMOB 2017 AML motorised trips: car driver 60.8, passenger 17.1, bus 11.6,
# rail 8.4 (p. 103); used for in-commuters crossing the city boundary.
const INCOMMUTER_MODES = Dict(:car => 0.608, :ride => 0.171, :pt => 0.200)
# IMOB 2017: Lisboa intramunicipal trips average 4.2 km; work trips are
# 14.8 / 11.0 longer than all trips in the AML; ÷ 1.3 route-to-beeline.
const COMMUTE_TARGET_M = 4200 * (14.8 / 11.0) / 1.3

const HOME_CLASSES = Set(["residential", "living_street", "unclassified"])
const WORK_CLASSES = Set(["primary", "primary_link", "secondary", "secondary_link", "tertiary", "tertiary_link",
                          "unclassified", "service"])
const SHOP_CLASSES = Set(["primary", "secondary", "tertiary"])
const EXCLUDED = Set(["motorway", "motorway_link", "trunk", "trunk_link", "virtual"])
# Every activity must be reachable by car and on foot: no rail-only or
# footway-only links.
const ACTIVITY_MODES = [:car, :walk]

_find(dir, name) = isfile(joinpath(dir, name)) ? joinpath(dir, name) : joinpath(dir, name * ".gz")

function load_network()
    nodes_path, links_path = _find(NETDIR, "nodes.csv"), _find(NETDIR, "links.csv")
    net = read_network_csv(nodes_path, links_path; name = "lisbon", crs = "EPSG:3763")
    parish = Dict{String,String}()
    for r in CSV.File(nodes_path; types = Dict(:id => String, :parish => String))
        parish[r.id] = coalesce(r.parish, "")
    end
    links = CSV.File(links_path; types = Dict(:id => String, :from => String, :to => String, :highway => String,
                                              :crosses_boundary => String))
    meta = Dict(r.id => (highway = coalesce(r.highway, ""), boundary = coalesce(r.crosses_boundary, ""),
                         parish = !isempty(parish[r.from]) ? parish[r.from] : parish[r.to])
                for r in links)
    gws = CSV.File(joinpath(NETDIR, "gateways.csv"); types = Dict(:entry_link => String, :exit_link => String))
    return net, meta, gws
end

function build_zones(net, meta, city, gwlinks)
    pools = Dict(p["id"] => (home = Pair{Int32,Float64}[], work = Pair{Int32,Float64}[],
                             shop = Pair{Int32,Float64}[], leisure = Pair{Int32,Float64}[])
                 for p in city["parishes"])
    for l in net.links
        m = meta[l.name]
        (isempty(m.parish) || m.highway in EXCLUDED || !isempty(m.boundary) || l.id in gwlinks) && continue
        all(md -> hasmode(l, md), ACTIVITY_MODES) || continue
        pl = pools[m.parish]
        push!(pl.leisure, l.id => l.length_m)
        m.highway in HOME_CLASSES && push!(pl.home, l.id => l.length_m)
        m.highway in WORK_CLASSES && push!(pl.work, l.id => l.length_m)
        m.highway in SHOP_CLASSES && push!(pl.shop, l.id => l.length_m)
    end
    zones = Zone[]
    for p in city["parishes"]
        pl = pools[p["id"]]
        pick(v) = isempty(v) ? pl.leisure : v
        h, w, s = pick(pl.home), pick(pl.work), pick(pl.shop)
        push!(zones, Zone(p["id"]; population = p["population"], households = p["households"], jobs = p["jobs"],
                          f_out = p["f_out"], home_links = first.(h), home_weights = last.(h),
                          work_links = first.(w), work_weights = last.(w), shop_links = first.(s),
                          shop_weights = last.(s), leisure_links = first.(pl.leisure),
                          leisure_weights = last.(pl.leisure)))
    end
    return zones
end

# Legs per distance band of each resident tour (home to first destination).
function band_counts(pop, bands)
    c = zeros(length(bands))
    for p in pop.persons
        p.attributes["type"] == "incommuter" && continue
        els = selected_plan(p).elements
        length(els) == 1 && continue
        d = hypot(els[3].x - els[1].x, els[3].y - els[1].y)
        c[min(searchsortedfirst(bands, d), length(bands))] += (length(els) - 1) ÷ 2
    end
    return c
end

function resident_mode_share(pop)
    c = Dict{Symbol,Int}()
    for p in pop.persons, l in legs(selected_plan(p))
        p.attributes["type"] == "incommuter" && continue
        c[l.mode] = get(c, l.mode, 0) + 1
    end
    n = sum(values(c))
    return Dict(m => k / n for (m, k) in c)
end

pct(x) = @sprintf("%.1f %%", 100x)
fmt(x) = replace(@sprintf("%.0f", x), r"(?<=\d)(?=(\d{3})+$)" => ",")

function main()
    city = JSON.parse(read(joinpath(CITYDIR, "data", "lisbon.json"), String))
    net, meta, gwrows = load_network()
    inflow = Dict(g["id"] => g["inflow_daily"] for g in city["mobility"]["gateways"])
    gateways = [Gateway(r.gateway_id, link_id(net, r.entry_link), link_id(net, r.exit_link), inflow[r.gateway_id])
                for r in gwrows]
    gwlinks = Set(Int32[[g.entry_link for g in gateways]; [g.exit_link for g in gateways]])
    zones = build_zones(net, meta, city, gwlinks)

    cfg = SynthPopConfig(;
        mode_bands = [1000.0, 2500.0, 5000.0, 8000.0, Inf],
        mode_priors = Dict(:walk => [0.75, 0.35, 0.10, 0.02, 0.002], :bike => [0.005, 0.008, 0.006, 0.004, 0.002],
                           :car => [0.10, 0.28, 0.42, 0.48, 0.50], :ride => [0.04, 0.09, 0.12, 0.12, 0.12],
                           :pt => [0.10, 0.27, 0.35, 0.38, 0.38]),
        car_availability = 0.6,
        incommuter_modes = INCOMMUTER_MODES,
        mean_commute_target = COMMUTE_TARGET_M,
        activity_modes = ACTIVITY_MODES)
    # The zone-level distance model misses within-zone spread; correct the
    # target once by the ratio of realised to target link-level distance.
    calibrate_gravity!(cfg, zones, net)
    first_pass = generate_population(zones, gateways, net, cfg; rng = StableRNG(SEED))
    realised = population_summary(first_pass).mean_commute_m
    calibrate_gravity!(cfg, zones, net; target = COMMUTE_TARGET_M^2 / realised)
    first_pass = generate_population(zones, gateways, net, cfg; rng = StableRNG(SEED))
    cfg.mode_priors = fit_mode_priors(band_counts(first_pass, cfg.mode_bands), cfg.mode_priors, LISBON_MODE_TARGET)
    full = generate_population(zones, gateways, net, cfg; rng = StableRNG(SEED))
    s = population_summary(full; link_zone = zone_link_map(zones, gateways))
    res_share = resident_mode_share(full)

    sample_cfg = deepcopy(cfg)
    sample_cfg.sample_fraction = SAMPLE
    sample = generate_population(zones, gateways, net, sample_cfg; rng = StableRNG(SEED))
    tag = SAMPLE == 0.1 ? "10pct" : SAMPLE == 0.01 ? "1pct" : string(round(Int, 100SAMPLE), "pct")
    gz = joinpath(HERE, "lisbon_$tag.json.gz")
    write_population_json(gz, sample, net)
    mb = filesize(gz) / 2^20
    println("wrote $gz: $(num_persons(sample)) persons, $(@sprintf("%.1f", mb)) MiB")

    write_summary(joinpath(HERE, "summary.md"), city, zones, gateways, cfg, full, s, res_share, gz, sample, mb)
    return full, s
end

function write_summary(path, city, zones, gateways, cfg, full, s, res_share, gz, sample, mb)
    people13 = Dict(r.id => r.people_13h for r in CSV.File(joinpath(CITYDIR, "results", "parish_summary.csv");
                                                         types = Dict(:id => String)))
    parishes = Dict(p["id"] => p for p in city["parishes"])
    jobs_filled = Dict{String,Int}()
    for ((_, w), n) in s.od
        jobs_filled[w] = get(jobs_filled, w, 0) + n
    end
    workers = Dict(z.id => 0 for z in zones)
    for p in full.persons
        p.attributes["type"] == "worker" && (workers[p.attributes["home_zone"]] += 1)
    end
    residents = s.persons - s.by_type["incommuter"]
    intra = sum(n for ((h, w), n) in s.od if h == w; init = 0)
    io = IOBuffer()
    println(io, "# Lisbon synthetic population: summary\n")
    println(io, "Generated by `build_population.jl` (seed $SEED). Numbers are for the full (100 %) population;")
    println(io, "the committed file `$(basename(gz))` is a $(round(Int, 100SAMPLE)) % sample ",
            "($(fmt(num_persons(sample))) persons, $(fmt(length(sample.vehicles))) vehicles, $(@sprintf("%.1f", mb)) MiB).\n")
    println(io, "## Totals vs dyad-city\n")
    println(io, "| quantity | synthetic | dyad-city | note |\n|---|---:|---:|---|")
    println(io, "| residents | $(fmt(residents)) | $(fmt(sum(p["population"] for p in city["parishes"]))) | exact per parish |")
    println(io, "| residents leaving home for work | $(fmt(s.by_type["worker"])) | $(fmt(city["mobility"]["out_commuting_total"])) | `f_out × population` per parish (INE resident_employed: $(fmt(sum(p["resident_employed"] for p in city["parishes"])))) |")
    println(io, "| in-commuters | $(fmt(s.by_type["incommuter"])) | $(fmt(city["mobility"]["in_commuters"])) | sum of gateway `inflow_daily` |")
    println(io, "| non-workers | $(fmt(s.by_type["nonworker"])) | $(fmt(residents - s.by_type["worker"])) | |")
    println(io, "| jobs filled | $(fmt(sum(values(jobs_filled)))) | $(fmt(sum(p["jobs"] for p in city["parishes"]))) | residents + in-commuters |")
    println(io, "| vehicles (car drivers) | $(fmt(s.vehicles)) | | |")
    println(io, "| mean resident commute (beeline) | $(@sprintf("%.2f km", s.mean_commute_m / 1000)) | | target $(@sprintf("%.2f km", COMMUTE_TARGET_M / 1000)); β = $(@sprintf("%.3g", cfg.beta)) /m |")
    println(io, "| resident work trips within own parish | $(pct(intra / sum(n for ((h, _), n) in s.od if !startswith(h, "gw_")))) | | |\n")

    println(io, "## Mode share (legs)\n")
    println(io, "| mode | residents | IMOB 2017 target (Lisboa residents) | all persons |\n|---|---:|---:|---:|")
    for m in sort!(collect(keys(s.mode_share)))
        println(io, "| $m | $(pct(get(res_share, m, 0.0))) | $(haskey(LISBON_MODE_TARGET, m) ? pct(LISBON_MODE_TARGET[m]) : "") | $(pct(s.mode_share[m])) |")
    end
    println(io, "\nFitted per-band priors (bands: ", join(["≤ $(fmt(b)) m" for b in cfg.mode_bands[1:end-1]], ", "), ", longer):\n")
    println(io, "| mode | ", join(["band $b" for b in eachindex(cfg.mode_bands)], " | "), " |")
    println(io, "|---|", repeat("---:|", length(cfg.mode_bands)))
    for m in sort!(collect(keys(cfg.mode_priors)))
        println(io, "| $m | ", join(pct.(cfg.mode_priors[m]), " | "), " |")
    end

    println(io, "\n## Activities\n")
    println(io, "| type | count |\n|---|---:|")
    for (t, c) in sort!(collect(s.activities); by = first)
        println(io, "| $t | $(fmt(c)) |")
    end
    println(io, "\n## Departures per hour\n")
    println(io, "| hour | legs |\n|---|---:|")
    for (h, c) in enumerate(s.departures_per_hour)
        c > 0 && println(io, "| $(lpad(h - 1, 2, '0')):00 | $(fmt(c)) |")
    end

    println(io, "\n## Per parish\n")
    println(io, "Presence at 13:00 counts persons whose current activity is on a link of the parish; dyad-city's")
    println(io, "`people_13h` is `population (1 - f_out) + jobs` from `results/parish_summary.csv`.\n")
    println(io, "| parish | residents | workers | jobs (dyad-city) | jobs filled | present 13:00 | people_13h (dyad-city) | diff |")
    println(io, "|---|---:|---:|---:|---:|---:|---:|---:|")
    for z in sort(zones; by = z -> z.id)
        here = get(s.presence, z.id, 0)
        ref = people13[z.id]
        println(io, "| $(z.id) | $(fmt(z.population)) | $(fmt(workers[z.id])) | $(fmt(z.jobs)) | $(fmt(get(jobs_filled, z.id, 0))) | ",
                "$(fmt(here)) | $(fmt(ref)) | $(@sprintf("%+.1f %%", 100 * (here - ref) / ref)) |")
    end
    other = sum(get(s.presence, k, 0) for k in keys(s.presence) if !(k in [z.id for z in zones]))
    println(io, "\nAt 13:00, $(fmt(get(s.presence, "travelling", 0))) persons are between activities and ",
            "$(fmt(other - get(s.presence, "travelling", 0))) are at a gateway (in-commuters before arrival or after leaving).")
    println(io, "City total present at 13:00: $(fmt(sum(get(s.presence, z.id, 0) for z in zones))) vs dyad-city ",
            "$(fmt(sum(values(people13)))).")
    write(path, take!(io))
    println("wrote $path")
end

main()
