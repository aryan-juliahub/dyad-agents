export Zone, Gateway, SynthPopConfig, generate_population, calibrate_gravity!, population_summary
export zone_distances, gravity_probabilities, mean_commute_distance, zone_link_map, fit_mode_priors

"""
    Zone(id; population, households = 0, jobs = 0, workers = nothing, f_out = nothing,
         home_links, home_weights = ones, work_links = home_links, work_weights = ones,
         shop_links = work_links, shop_weights = ones,
         leisure_links = shop_links, leisure_weights = ones)

A traffic analysis zone for [`generate_population`](@ref).

- `population`: residents; `households`: households (kept as data).
- `jobs`: workplaces, the attraction of the work gravity model.
- `workers`: residents who make a work trip; give it directly or as
  `f_out` × `population`.
- `*_links`, `*_weights`: candidate links (internal ids) where activities
  of that kind take place, sampled in proportion to the weights.
"""
struct Zone
    id::String
    population::Int
    households::Int
    jobs::Float64
    workers::Int
    home_links::Vector{Int32}
    home_weights::Vector{Float64}
    work_links::Vector{Int32}
    work_weights::Vector{Float64}
    shop_links::Vector{Int32}
    shop_weights::Vector{Float64}
    leisure_links::Vector{Int32}
    leisure_weights::Vector{Float64}
end

function Zone(id::AbstractString; population::Integer, households::Integer = 0, jobs::Real = 0,
              workers = nothing, f_out = nothing, home_links,
              home_weights = ones(length(home_links)),
              work_links = home_links, work_weights = ones(length(work_links)),
              shop_links = work_links, shop_weights = ones(length(shop_links)),
              leisure_links = shop_links, leisure_weights = ones(length(leisure_links)))
    nw = workers !== nothing ? Int(workers) :
         f_out !== nothing ? round(Int, f_out * population) :
         throw(ArgumentError("zone $id: give `workers` or `f_out`"))
    0 <= nw <= population || throw(ArgumentError("zone $id: workers must be in 0:population"))
    for (ls, ws, what) in ((home_links, home_weights, "home"), (work_links, work_weights, "work"),
                           (shop_links, shop_weights, "shop"), (leisure_links, leisure_weights, "leisure"))
        length(ls) == length(ws) || throw(ArgumentError("zone $id: $what links and weights differ in length"))
        isempty(ls) && throw(ArgumentError("zone $id: no $what links"))
        all(>=(0), ws) && sum(ws) > 0 || throw(ArgumentError("zone $id: $what weights must be ≥ 0 with a positive sum"))
    end
    return Zone(String(id), population, households, jobs, nw,
                Vector{Int32}(home_links), Vector{Float64}(home_weights),
                Vector{Int32}(work_links), Vector{Float64}(work_weights),
                Vector{Int32}(shop_links), Vector{Float64}(shop_weights),
                Vector{Int32}(leisure_links), Vector{Float64}(leisure_weights))
end

"""
    Gateway(id, entry_link, exit_link, inflow)

A point where in-commuters cross the study-area boundary: they start the
day on `entry_link` and end it on `exit_link` (internal link ids).
`inflow` is persons per day entering there.
"""
struct Gateway
    id::String
    entry_link::Int32
    exit_link::Int32
    inflow::Float64
end
Gateway(id::AbstractString, entry::Integer, exit::Integer, inflow::Real) =
    Gateway(String(id), Int32(entry), Int32(exit), Float64(inflow))

"""
    SynthPopConfig(; kwargs...)

Parameters of [`generate_population`](@ref). Times in seconds, distances
in metres. Every `*_mean`/`*_std` pair is a normal distribution truncated
to `[*_min, *_max]`.

- `sample_fraction`: share of zone residents, workers and gateway inflow
  generated (rounded per zone / gateway).
- `work_start_*` (default N(8:30, 45 min) on [5:00, 12:00]),
  `work_duration_*` (N(8.5 h, 1 h) on [2 h, 12 h]).
- `p_secondary_worker`, `p_secondary_nonworker`: probability of one
  secondary activity (after work for workers, the day's only trip for
  non-workers); `secondary_types`/`secondary_weights` pick its type;
  `secondary_duration_*`, and `nonworker_start_*` for non-workers' start.
- `mode_bands`: upper edges of beeline trip-distance bands (last `Inf`);
  `mode_priors[mode][band]` the share of `mode` in each band. One mode
  is drawn per tour from the band of its longest beeline distance.
- `car_mode`, `car_availability`: the mode needing a household car and the
  share of persons with one. Car choice is conditioned on availability so
  that the population-wide shares equal the priors.
- `incommuter_modes`: mode shares of persons entering through gateways.
- `beta`: work gravity decay per metre, set by [`calibrate_gravity!`](@ref)
  to reach `mean_commute_target`; `secondary_beta` for secondary trips.
- `speeds`, `beeline_factor`: travel-time estimates used to schedule
  departures (`distance * beeline_factor / speed`).
- `vehicle_type`: type id of vehicles given to car users.
- `activity_modes`: modes every activity link must allow; zone links that
  lack one are never chosen (e.g. `[:car, :walk]` keeps activities off
  rail-only and motorway links).
"""
Base.@kwdef mutable struct SynthPopConfig
    sample_fraction::Float64 = 1.0
    work_start_mean::Float64 = 8.5 * 3600
    work_start_std::Float64 = 45 * 60
    work_start_min::Float64 = 5 * 3600
    work_start_max::Float64 = 12 * 3600
    work_duration_mean::Float64 = 8.5 * 3600
    work_duration_std::Float64 = 3600
    work_duration_min::Float64 = 2 * 3600
    work_duration_max::Float64 = 12 * 3600
    p_secondary_worker::Float64 = 0.3
    p_secondary_nonworker::Float64 = 0.5
    secondary_types::Vector{Symbol} = [:shop, :leisure, :school, :errand]
    secondary_weights::Vector{Float64} = [0.4, 0.3, 0.1, 0.2]
    secondary_duration_mean::Float64 = 3600
    secondary_duration_std::Float64 = 1800
    secondary_duration_min::Float64 = 600
    secondary_duration_max::Float64 = 4 * 3600
    nonworker_start_mean::Float64 = 10.5 * 3600
    nonworker_start_std::Float64 = 2 * 3600
    nonworker_start_min::Float64 = 7 * 3600
    nonworker_start_max::Float64 = 19 * 3600
    mode_bands::Vector{Float64} = [1000.0, 3000.0, 8000.0, Inf]
    mode_priors::Dict{Symbol,Vector{Float64}} = Dict(:walk => [0.80, 0.35, 0.05, 0.01],
                                                     :bike => [0.03, 0.05, 0.03, 0.01],
                                                     :car => [0.10, 0.35, 0.55, 0.65],
                                                     :pt => [0.07, 0.25, 0.37, 0.33])
    car_mode::Symbol = :car
    car_availability::Float64 = 0.7
    incommuter_modes::Dict{Symbol,Float64} = Dict(:car => 0.75, :pt => 0.25)
    beta::Float64 = 1 / 3000
    secondary_beta::Float64 = 1 / 1000
    mean_commute_target::Float64 = 5000.0
    speeds::Dict{Symbol,Float64} = Dict(:walk => 1.34, :bike => 4.17, :car => 8.3, :ride => 8.3, :pt => 5.0)
    beeline_factor::Float64 = 1.3
    vehicle_type::Symbol = :car
    activity_modes::Vector{Symbol} = [:car]
end

# --- sampling helpers -------------------------------------------------------

struct _Pool
    links::Vector{Int32}
    cum::Vector{Float64}
end
_pool(links, weights) = _Pool(links, cumsum(weights))

function _activity_pool(net::Network, cfg, z, links, weights, what)
    keep = [all(m -> hasmode(net.links[l], m), cfg.activity_modes) for l in links]
    all(keep) && return _pool(links, weights)
    (any(keep) && sum(weights[keep]) > 0) ||
        throw(ArgumentError("zone $(z.id): no $what link allows all of $(cfg.activity_modes)"))
    return _pool(links[keep], weights[keep])
end
_draw(rng::AbstractRNG, p::_Pool) = p.links[min(searchsortedfirst(p.cum, rand(rng) * p.cum[end]), length(p.links))]

function _draw_index(rng::AbstractRNG, w::AbstractVector{<:Real})
    u = rand(rng) * sum(w)
    acc = 0.0
    for i in eachindex(w)
        acc += w[i]
        u < acc && return i
    end
    return findlast(>(0), w)
end

function _truncnormal(rng::AbstractRNG, mu, sigma, lo, hi)
    for _ in 1:1000
        x = mu + sigma * randn(rng)
        lo <= x <= hi && return x
    end
    return clamp(mu, lo, hi)
end

function _midpoint(net::Network, l::Integer)
    lk = net.links[l]
    f, t = net.nodes[lk.from], net.nodes[lk.to]
    return ((f.x + t.x) / 2, (f.y + t.y) / 2)
end
_dist(net::Network, a::Integer, b::Integer) = ((x1, y1) = _midpoint(net, a); (x2, y2) = _midpoint(net, b); hypot(x2 - x1, y2 - y1))

function _centroid(net::Network, links, weights)
    sx = sy = 0.0
    for (l, w) in zip(links, weights)
        x, y = _midpoint(net, l)
        sx += w * x
        sy += w * y
    end
    s = sum(weights)
    return (sx / s, sy / s)
end

# --- gravity model ----------------------------------------------------------

"""
    zone_distances(zones, net) -> Matrix{Float64}

Beeline distance from zone `i`'s home centroid to zone `j`'s work centroid
(weighted link midpoints). The diagonal is the weighted mean distance of
zone `i`'s home links to its own work centroid.
"""
function zone_distances(zones::AbstractVector{Zone}, net::Network)
    hc = [_centroid(net, z.home_links, z.home_weights) for z in zones]
    wc = [_centroid(net, z.work_links, z.work_weights) for z in zones]
    n = length(zones)
    D = zeros(n, n)
    for i in 1:n, j in 1:n
        if i == j
            z = zones[i]
            D[i, i] = sum(w * hypot((_midpoint(net, l) .- wc[i])...) for (l, w) in zip(z.home_links, z.home_weights)) /
                      sum(z.home_weights)
        else
            D[i, j] = hypot((hc[i] .- wc[j])...)
        end
    end
    return D
end

"""
    gravity_probabilities(attraction, D, beta) -> Matrix{Float64}

Row-stochastic `P[i, j] ∝ attraction[j] * exp(-beta * D[i, j])`.
"""
function gravity_probabilities(attraction::AbstractVector{<:Real}, D::AbstractMatrix{<:Real}, beta::Real)
    n = length(attraction)
    P = zeros(n, n)
    for i in 1:n
        dmin = minimum(D[i, j] for j in 1:n if attraction[j] > 0; init = 0.0)
        for j in 1:n
            P[i, j] = attraction[j] * exp(-beta * (D[i, j] - dmin))
        end
        s = sum(@view P[i, :])
        s > 0 || throw(ArgumentError("gravity model: no attraction reachable from zone $i"))
        P[i, :] ./= s
    end
    return P
end

"Expected mean work-trip distance of resident workers under `P` and `D`."
function mean_commute_distance(zones::AbstractVector{Zone}, D::AbstractMatrix, P::AbstractMatrix)
    num = sum(zones[i].workers * P[i, j] * D[i, j] for i in eachindex(zones), j in eachindex(zones))
    return num / sum(z.workers for z in zones)
end

"""
    calibrate_gravity!(cfg, zones, net; target = cfg.mean_commute_target,
                       D = zone_distances(zones, net)) -> beta

Set `cfg.beta` by bisection so the expected mean commute distance of
resident workers equals `target`. If `target` is above the `beta = 0`
mean (or below the nearest-zone limit), `beta` saturates at the bound.
"""
function calibrate_gravity!(cfg::SynthPopConfig, zones::AbstractVector{Zone}, net::Network;
                            target::Real = cfg.mean_commute_target, D::AbstractMatrix = zone_distances(zones, net))
    jobs = [z.jobs for z in zones]
    f(b) = mean_commute_distance(zones, D, gravity_probabilities(jobs, D, b)) - target
    lo, hi = 0.0, 1e-3
    while f(hi) > 0 && hi < 1.0
        hi *= 2
    end
    if f(lo) <= 0
        cfg.beta = 0.0
        return 0.0
    end
    for _ in 1:100
        mid = (lo + hi) / 2
        f(mid) > 0 ? (lo = mid) : (hi = mid)
        hi - lo < 1e-12 && break
    end
    cfg.beta = (lo + hi) / 2
    return cfg.beta
end

# --- mode choice ------------------------------------------------------------

struct _ModeModel
    modes::Vector{Symbol}
    car::Int
    with_car::Matrix{Float64}
    without_car::Matrix{Float64}
end

function _ModeModel(cfg::SynthPopConfig)
    modes = sort!(collect(keys(cfg.mode_priors)))
    nb = length(cfg.mode_bands)
    all(length(cfg.mode_priors[m]) == nb for m in modes) ||
        throw(ArgumentError("every mode prior needs one share per distance band"))
    car = something(findfirst(==(cfg.car_mode), modes), 0)
    r = cfg.car_availability
    W = zeros(nb, length(modes))
    N = zeros(nb, length(modes))
    for b in 1:nb
        p = [cfg.mode_priors[m][b] for m in modes]
        p ./= sum(p)
        if car == 0
            W[b, :] .= p
            N[b, :] .= p
            continue
        end
        pc = p[car]
        wc = r > 0 ? min(1.0, pc / r) : 0.0
        rest = pc < 1 ? 1 - pc : 1.0
        W[b, :] .= p .* ((1 - wc) / rest)
        W[b, car] = wc
        N[b, :] .= p ./ rest
        N[b, car] = 0.0
    end
    return _ModeModel(modes, car, W, N)
end

function _choose_mode(rng::AbstractRNG, mm::_ModeModel, cfg::SynthPopConfig, d::Real, car_avail::Bool)
    b = min(searchsortedfirst(cfg.mode_bands, d), length(cfg.mode_bands))
    row = car_avail ? @view(mm.with_car[b, :]) : @view(mm.without_car[b, :])
    return mm.modes[_draw_index(rng, row)]
end

_travel_time(cfg::SynthPopConfig, d::Real, mode::Symbol) = d * cfg.beeline_factor / get(cfg.speeds, mode, 4.0)

"""
    fit_mode_priors(band_counts, priors, target; iterations = 200) -> Dict{Symbol,Vector{Float64}}

Rescale per-band mode `priors` (as in `SynthPopConfig.mode_priors`) so
that, with `band_counts[b]` trips in band `b`, the overall mode shares
equal `target` (iterative proportional fitting; each band still sums to 1).
"""
function fit_mode_priors(band_counts::AbstractVector{<:Real}, priors::AbstractDict{Symbol,<:AbstractVector},
                         target::AbstractDict{Symbol,<:Real}; iterations::Integer = 200)
    modes = sort!(collect(keys(priors)))
    nb = length(band_counts)
    M = [band_counts[b] * priors[m][b] / sum(priors[k][b] for k in modes) for b in 1:nb, m in modes]
    total = sum(band_counts)
    tsum = sum(get(target, m, 0.0) for m in modes)
    for _ in 1:iterations
        for (k, m) in enumerate(modes)
            s = sum(@view M[:, k])
            s > 0 && (M[:, k] .*= total * get(target, m, 0.0) / tsum / s)
        end
        for b in 1:nb
            s = sum(@view M[b, :])
            s > 0 && (M[b, :] .*= band_counts[b] / s)
        end
    end
    return Dict(m => [sum(@view M[b, :]) > 0 ? M[b, k] / sum(@view M[b, :]) : priors[m][b] for b in 1:nb]
                for (k, m) in enumerate(modes))
end

# --- generation -------------------------------------------------------------

function _activity(net::Network, type::Symbol, link::Integer; start_time = NaN, end_time = NaN)
    x, y = _midpoint(net, link)
    return Activity(type, link; x, y, start_time, end_time)
end

function _secondary_pool(pools, type::Symbol)
    type === :leisure && return pools.leisure
    type === :school && return pools.work
    return pools.shop
end

# Append the rest of a tour after the anchor activity: an optional secondary
# activity and the return leg to `home_link`.
function _push_tail!(els, rng, cfg, net, mode, anchor_link, anchor_end, home_link, sec)
    t = anchor_end
    prev = anchor_link
    if sec !== nothing
        stype, slink = sec
        push!(els, Leg(mode; departure_time = t))
        t += _travel_time(cfg, _dist(net, prev, slink), mode)
        dur = _truncnormal(rng, cfg.secondary_duration_mean, cfg.secondary_duration_std,
                           cfg.secondary_duration_min, cfg.secondary_duration_max)
        push!(els, _activity(net, stype, slink; start_time = t, end_time = t + dur))
        t += dur
        prev = slink
    end
    push!(els, Leg(mode; departure_time = t))
    t += _travel_time(cfg, _dist(net, prev, home_link), mode)
    push!(els, _activity(net, :home, home_link; start_time = t))
    return els
end

"""
    generate_population(zones, gateways, net, cfg = SynthPopConfig(); rng) -> Population

Synthesise a daily population.

- Residents of each zone: `round(population * sample_fraction)` persons on
  home links; the first `round(workers * sample_fraction)` are workers
  with plan home–work–[secondary]–home, the rest non-workers who stay
  home or make one secondary tour.
- Work zones follow `P(j | i) ∝ jobs_j exp(-beta d_ij)`
  ([`gravity_probabilities`](@ref) on [`zone_distances`](@ref)).
- In-commuters: `round(inflow * sample_fraction)` per gateway; home is the
  gateway's `entry_link` in the morning and `exit_link` at night. Their
  work zones are drawn in proportion to the jobs left after the expected
  resident flows (all jobs if none are left).
- Legs carry a mode (one per tour, see `SynthPopConfig`) and the planned
  departure time; routes stay empty for routing to fill. Activities carry
  coordinates, planned `start_time` and `end_time`. Every car user gets a
  vehicle of `cfg.vehicle_type` named `"veh_<person>"`.

Person attributes: `"type"` (`"worker"`, `"nonworker"`, `"incommuter"`),
`"home_zone"` (gateway id for in-commuters), `"work_zone"`,
`"car_available"`, `"commute_m"` (beeline home–work distance).
"""
function generate_population(zones::AbstractVector{Zone}, gateways::AbstractVector{Gateway}, net::Network,
                             cfg::SynthPopConfig = SynthPopConfig(); rng::AbstractRNG)
    0 < cfg.sample_fraction <= 1 || throw(ArgumentError("sample_fraction must be in (0, 1]"))
    length(cfg.secondary_types) == length(cfg.secondary_weights) ||
        throw(ArgumentError("secondary_types and secondary_weights differ in length"))
    nz = length(zones)
    pools = [(home = _activity_pool(net, cfg, z, z.home_links, z.home_weights, "home"),
              work = _activity_pool(net, cfg, z, z.work_links, z.work_weights, "work"),
              shop = _activity_pool(net, cfg, z, z.shop_links, z.shop_weights, "shop"),
              leisure = _activity_pool(net, cfg, z, z.leisure_links, z.leisure_weights, "leisure"))
             for z in zones]
    D = zone_distances(zones, net)
    jobs = [z.jobs for z in zones]
    Pwork = gravity_probabilities(jobs, D, cfg.beta)
    Psec = Dict(t => gravity_probabilities([_secondary_pool(pools[j], t).cum[end] for j in 1:nz], D, cfg.secondary_beta)
                for t in unique(cfg.secondary_types))
    resident_flow = [sum(zones[i].workers * Pwork[i, j] for i in 1:nz) for j in 1:nz]
    residual = max.(jobs .- resident_flow, 0.0)
    sum(residual) > 0 || (residual = copy(jobs))
    mm = _ModeModel(cfg)
    incomm_modes = sort!(collect(keys(cfg.incommuter_modes)))
    incomm_w = [cfg.incommuter_modes[m] for m in incomm_modes]
    pop = Population()
    haskey(pop.vehicle_types, cfg.vehicle_type) || add_vehicle_type!(pop, VehicleType(cfg.vehicle_type))

    draw_secondary(anchor_zone) = begin
        stype = cfg.secondary_types[_draw_index(rng, cfg.secondary_weights)]
        sz = _draw_index(rng, @view Psec[stype][anchor_zone, :])
        (stype, _draw(rng, _secondary_pool(pools[sz], stype)))
    end
    function add!(name, attrs, els, mode)
        id = add_person!(pop, name; attributes = attrs, plans = [Plan(els)])
        if mode === cfg.car_mode
            v = add_vehicle!(pop, "veh_" * name, cfg.vehicle_type)
            assign_vehicle!(pop, id, cfg.car_mode, v)
        end
        return id
    end
    function work_tour(home_link, work_zone, mode_of_dist)
        wlink = _draw(rng, pools[work_zone].work)
        d = _dist(net, home_link, wlink)
        mode = mode_of_dist(d)
        start = _truncnormal(rng, cfg.work_start_mean, cfg.work_start_std, cfg.work_start_min, cfg.work_start_max)
        dur = _truncnormal(rng, cfg.work_duration_mean, cfg.work_duration_std, cfg.work_duration_min, cfg.work_duration_max)
        tt = _travel_time(cfg, d, mode)
        sec = rand(rng) < cfg.p_secondary_worker ? draw_secondary(work_zone) : nothing
        return (wlink, d, mode, start, dur, tt, sec)
    end

    for (i, z) in enumerate(zones)
        n = round(Int, z.population * cfg.sample_fraction)
        nw = min(n, round(Int, z.workers * cfg.sample_fraction))
        for k in 1:n
            name = string(z.id, "_", k)
            hlink = _draw(rng, pools[i].home)
            car = rand(rng) < cfg.car_availability
            attrs = Dict{String,Any}("home_zone" => z.id, "car_available" => car)
            if k <= nw
                j = _draw_index(rng, @view Pwork[i, :])
                wlink, d, mode, start, dur, tt, sec = work_tour(hlink, j, d -> _choose_mode(rng, mm, cfg, d, car))
                els = PlanElement[_activity(net, :home, hlink; end_time = start - tt),
                                  Leg(mode; departure_time = start - tt),
                                  _activity(net, :work, wlink; start_time = start, end_time = start + dur)]
                _push_tail!(els, rng, cfg, net, mode, wlink, start + dur, hlink, sec)
                attrs["type"] = "worker"
                attrs["work_zone"] = zones[j].id
                attrs["commute_m"] = round(d; digits = 1)
                add!(name, attrs, els, mode)
            else
                attrs["type"] = "nonworker"
                if rand(rng) < cfg.p_secondary_nonworker
                    stype, slink = draw_secondary(i)
                    d = _dist(net, hlink, slink)
                    mode = _choose_mode(rng, mm, cfg, d, car)
                    start = _truncnormal(rng, cfg.nonworker_start_mean, cfg.nonworker_start_std,
                                         cfg.nonworker_start_min, cfg.nonworker_start_max)
                    tt = _travel_time(cfg, d, mode)
                    dur = _truncnormal(rng, cfg.secondary_duration_mean, cfg.secondary_duration_std,
                                       cfg.secondary_duration_min, cfg.secondary_duration_max)
                    els = PlanElement[_activity(net, :home, hlink; end_time = start - tt),
                                      Leg(mode; departure_time = start - tt),
                                      _activity(net, stype, slink; start_time = start, end_time = start + dur),
                                      Leg(mode; departure_time = start + dur),
                                      _activity(net, :home, hlink; start_time = start + dur + tt)]
                    add!(name, attrs, els, mode)
                else
                    add!(name, attrs, PlanElement[_activity(net, :home, hlink)], :none)
                end
            end
        end
    end

    for g in gateways
        n = round(Int, g.inflow * cfg.sample_fraction)
        for k in 1:n
            name = string(g.id, "_", k)
            j = _draw_index(rng, residual)
            wlink, d, mode, start, dur, tt, sec =
                work_tour(g.entry_link, j, _ -> incomm_modes[_draw_index(rng, incomm_w)])
            els = PlanElement[_activity(net, :home, g.entry_link; end_time = start - tt),
                              Leg(mode; departure_time = start - tt),
                              _activity(net, :work, wlink; start_time = start, end_time = start + dur)]
            _push_tail!(els, rng, cfg, net, mode, wlink, start + dur, g.exit_link, sec)
            attrs = Dict{String,Any}("type" => "incommuter", "home_zone" => g.id, "work_zone" => zones[j].id,
                                     "car_available" => mode === cfg.car_mode, "commute_m" => round(d; digits = 1))
            add!(name, attrs, els, mode)
        end
    end
    return pop
end

# --- summaries --------------------------------------------------------------

"""
    zone_link_map(zones, gateways = Gateway[]) -> Dict{Int32,String}

Zone id of every candidate link (home links first, then work, shop,
leisure); gateway entry and exit links map to the gateway id.
"""
function zone_link_map(zones::AbstractVector{Zone}, gateways::AbstractVector{Gateway} = Gateway[])
    m = Dict{Int32,String}()
    for f in (:home_links, :work_links, :shop_links, :leisure_links), z in zones, l in getfield(z, f)
        get!(m, l, z.id)
    end
    for g in gateways
        m[g.entry_link] = g.id
        m[g.exit_link] = g.id
    end
    return m
end

"""
    population_summary(pop; link_zone = nothing, at = 13 * 3600) -> NamedTuple

Counts over the selected plans:

- `persons`, `by_type` (person attribute `"type"`), `activities` (count
  per activity type), `mode_counts` and `mode_share` (per leg),
  `departures_per_hour` (`[h + 1]` = legs departing in hour `h`),
  `od` (`(home_zone, work_zone) => persons`), `mean_commute_m` (mean
  `"commute_m"` of residents' work trips), `vehicles`.
- With `link_zone` (link id → zone id, see [`zone_link_map`](@ref)):
  `presence`, persons per zone at time `at` (`"travelling"` for those
  between activities, `"other"` for unmapped links).
"""
function population_summary(pop::Population; link_zone = nothing, at::Real = 13 * 3600)
    by_type = Dict{String,Int}()
    acts = Dict{Symbol,Int}()
    modes = Dict{Symbol,Int}()
    deps = zeros(Int, 24)
    od = Dict{Tuple{String,String},Int}()
    presence = Dict{String,Int}()
    csum, cn = 0.0, 0
    for p in pop.persons
        t = get(p.attributes, "type", "")
        by_type[t] = get(by_type, t, 0) + 1
        if haskey(p.attributes, "work_zone")
            key = (string(get(p.attributes, "home_zone", "")), string(p.attributes["work_zone"]))
            od[key] = get(od, key, 0) + 1
            if t == "worker" && haskey(p.attributes, "commute_m")
                csum += p.attributes["commute_m"]
                cn += 1
            end
        end
        els = selected_plan(p).elements
        loc = Int32(0)
        for (k, e) in enumerate(els)
            if e isa Activity
                acts[e.type] = get(acts, e.type, 0) + 1
                startt = k == 1 ? -Inf : (isfinite(e.start_time) ? e.start_time : -Inf)
                endt = isfinite(e.end_time) ? e.end_time : Inf
                loc == 0 && startt <= at < endt && (loc = e.link)
            else
                modes[e.mode] = get(modes, e.mode, 0) + 1
                if isfinite(e.departure_time)
                    h = max(0, floor(Int, e.departure_time / 3600))
                    h + 1 > length(deps) && append!(deps, zeros(Int, h + 1 - length(deps)))
                    deps[h+1] += 1
                end
            end
        end
        if link_zone !== nothing
            key = loc == 0 ? "travelling" : get(link_zone, loc, "other")
            presence[key] = get(presence, key, 0) + 1
        end
    end
    nlegs = sum(values(modes); init = 0)
    share = Dict(m => c / nlegs for (m, c) in modes)
    return (persons = num_persons(pop), by_type, activities = acts, mode_counts = modes, mode_share = share,
            departures_per_hour = deps, od, mean_commute_m = cn > 0 ? csum / cn : NaN,
            vehicles = length(pop.vehicles), presence)
end
