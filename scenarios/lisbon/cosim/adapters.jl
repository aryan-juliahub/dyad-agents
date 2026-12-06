# Lisbon adapters between DyadAgents and dyad-city's `LisbonCoupled`: what the
# agents report to each parish (people, vehicle charging, waste) and what they do
# with the city's readbacks (bus voltage, outdoor temperature, Valorsul bunker).
# Engine pieces (PresenceCounter, EventRate, IntervalSampler, ZoneCapacityRule)
# are documented in docs/coupling.md.
using DyadAgents
using DyadAgents: CSV
using Random

"""
    parish_of_links(net, ids) -> Vector{Int}

Parish index (position in `ids`) of every link of `net`: the `parish` of
its upstream node in `network/nodes.csv.gz`, as the population build
assigns activities. Links crossing the municipal boundary and the
gateway links, where in-commuters start and end their day, are outside
(`0`).
"""
function parish_of_links(net::Network, ids::Vector{String}; dir = joinpath(LISBON_DIR, "network"))
    idx = Dict(id => k for (k, id) in enumerate(ids))
    node = Dict(r.id => get(idx, coalesce(r.parish, ""), 0)
                for r in CSV.File(joinpath(dir, "nodes.csv.gz"); types = Dict(:id => String, :parish => String)))
    z = [node[net.nodes[l.from].name] for l in net.links]
    for r in CSV.File(joinpath(dir, "links.csv.gz"); select = [:id, :crosses_boundary],
                      types = Dict(:id => String, :crosses_boundary => String))
        ismissing(r.crosses_boundary) || (z[link_id(net, r.id)] = 0)
    end
    for r in CSV.File(joinpath(dir, "gateways.csv"); types = Dict(:entry_link => String, :exit_link => String))
        z[link_id(net, r.entry_link)] = z[link_id(net, r.exit_link)] = 0
    end
    return z
end

# --- people -----------------------------------------------------------------------

"""
    presence_input(pc, scale) -> CouplingInput

`N_ext`: people present per parish, time-averaged over the exchange and
scaled from the sample to the city (`scale = 1 / sample`).
"""
presence_input(pc::PresenceCounter, scale::Real) =
    CouplingInput("N_ext", (sim, t0, t1) -> scale .* mean_presence!(pc, t0, t1))

# --- vehicle charging ---------------------------------------------------------------

"""
    EVFleetSpec(vehicles; can_charge, kwh_per_km, charger_kw)

Electric vehicles of one fleet: `can_charge(sim, v) -> Bool` says whether
vehicle `v` stands at a charger now.
"""
struct EVFleetSpec
    vehicles::Vector{Int32}
    can_charge::Any
    kwh_per_km::Float64
    charger_kw::Float64
end
EVFleetSpec(vehicles; can_charge, kwh_per_km::Real, charger_kw::Real) =
    EVFleetSpec(Int32.(vehicles), can_charge, kwh_per_km, charger_kw)

"""
    EVCharging(net, parish_of_link, nparishes, fleets; ev_share, rng, sample_interval = 60)

Charging load of electric fleet vehicles per parish. A share `ev_share` of
each fleet's vehicles (drawn with `rng`) is electric. Every kilometre
driven adds `kwh_per_km` to the vehicle's energy deficit; while it stands
at a charger (`can_charge`) it draws `charger_kw` until the deficit is
gone. Power is sampled every `sample_interval` s at the vehicle's link and
averaged over the exchange.
"""
mutable struct EVCharging
    net::Network
    parish::Vector{Int}
    nparishes::Int
    fleet_of::Dict{Int32,Int}
    fleets::Vector{EVFleetSpec}
    deficit_kwh::Dict{Int32,Float64}
    sampler::Union{Nothing,IntervalSampler}
    charged_kwh::Float64
end

function EVCharging(net::Network, parish_of_link::Vector{Int}, nparishes::Int, fleets::Vector{EVFleetSpec};
                    ev_share::Real, rng::AbstractRNG, sample_interval::Real = 60.0)
    fleet_of = Dict{Int32,Int}()
    for (k, f) in enumerate(fleets), v in f.vehicles
        rand(rng) < ev_share && (fleet_of[v] = k)
    end
    ev = EVCharging(net, parish_of_link, nparishes, fleet_of, fleets, Dict(v => 0.0 for v in keys(fleet_of)),
                    nothing, 0.0)
    ev.sampler = IntervalSampler(ev, sample_interval)
    return ev
end

function DyadAgents.handle!(ev::EVCharging, e::LinkEnter)
    k = get(ev.fleet_of, e.vehicle, 0)
    k == 0 && return nothing
    ev.deficit_kwh[e.vehicle] += ev.fleets[k].kwh_per_km * ev.net.links[e.link].length_m / 1000
    return nothing
end

# Power per parish (W) drawn now; charges every plugged-in vehicle for one sample interval.
function (ev::EVCharging)(sim, t)
    P = zeros(ev.nparishes)
    dt_h = ev.sampler.interval / 3600
    for (v, k) in ev.fleet_of
        d = ev.deficit_kwh[v]
        d > 0 || continue
        f = ev.fleets[k]
        f.can_charge(sim, v) || continue
        z = ev.parish[vehicle_link(sim, v)]
        z > 0 || continue
        kw = min(f.charger_kw, d / dt_h)
        ev.deficit_kwh[v] = d - kw * dt_h
        ev.charged_kwh += kw * dt_h
        P[z] += 1e3 * kw
    end
    return P
end

"""
    ev_input(ev, scale) -> CouplingInput

`P_ext` (W per parish): mean charging power over the exchange, scaled to
the city. Register `ev.sampler` with `add_controller!` and `ev` on the bus.
"""
function ev_input(ev::EVCharging, scale::Real)
    return CouplingInput("P_ext", (sim, t0, t1) -> scale .* mean_sample!(ev.sampler, zeros(ev.nparishes)))
end

# --- waste ------------------------------------------------------------------------

"""
    ValorsulGate(; close_at = 0.95, reopen_at = 0.90, capacity_kg = 1.2e7)

Whether the Valorsul plant accepts trucks, from its bunker fill
`S / capacity_kg`: closes above `close_at`, reopens below `reopen_at`.
`open` is the flag the trucks read: pass it as
`WasteSystem(...; unload_open = gate.open)`.
"""
mutable struct ValorsulGate
    open::Base.RefValue{Bool}
    close_at::Float64
    reopen_at::Float64
    capacity_kg::Float64
    fill::Float64
    closed_s::Float64
end
ValorsulGate(; close_at = 0.95, reopen_at = 0.90, capacity_kg = 1.2e7) =
    ValorsulGate(Ref(true), close_at, reopen_at, capacity_kg, 0.0, 0.0)

"""
    waste_input(rate; scale = 1) -> CouplingInput

`m_ext` (kg/s): mass the trucks unloaded at Valorsul over the exchange
(`rate = EventRate(:truck_unload, :kg)` on the bus), scaled to the city.
"""
waste_input(r::EventRate; scale::Real = 1.0) = CouplingInput("m_ext", (sim, t0, t1) -> scale * rate!(r, t0, t1))

"Readback `valorsul_S` (kg): updates the gate."
function valorsul_readback(g::ValorsulGate, Δt::Real)
    return CouplingReadback("valorsul_S", function (sim, S, t)
        g.fill = S / g.capacity_kg
        if g.open[] && g.fill > g.close_at
            g.open[] = false
            emit!(sim.bus, ControllerEvent(t, 0, :valorsul_closed, (fill = g.fill,)))
        elseif !g.open[] && g.fill < g.reopen_at
            g.open[] = true
            emit!(sim.bus, ControllerEvent(t, 0, :valorsul_open, (fill = g.fill,)))
        end
        g.open[] || (g.closed_s += Δt)
        return nothing
    end)
end

# --- grid outage ---------------------------------------------------------------------

"""
    OutageResponse(sim, parish_of_link, nparishes; v_threshold = 9500, road_factor = 0.5,
                   steer_penalty = 3.0, fleets = Int32[])

What a parish does when its bus voltage drops below `v_threshold`: traffic
lights fail (capacity factor `:outage` = `road_factor` on its road links)
and the Metro stops on its rail links (factor 0). Routing then avoids the
parish's roads (travel times × `steer_penalty`), and fleet vehicles driving
through it are rerouted. All of it is undone when the voltage recovers.
"""
mutable struct OutageResponse
    rule::ZoneCapacityRule
    road::Vector{Vector{Int32}}
    rail::Vector{Vector{Int32}}
    steer_penalty::Float64
    fleets::Vector{Int32}
    saved::Dict{Int32,Vector{Float64}}
    reroutes::Int
end

function OutageResponse(net::Network, parish_of_link::Vector{Int}, nparishes::Int; v_threshold::Real = 9500.0,
                        road_factor::Real = 0.5, steer_penalty::Real = 3.0, fleets = Int32[])
    rail = [Int32[] for _ in 1:nparishes]
    road = [Int32[] for _ in 1:nparishes]
    for l in net.links
        z = parish_of_link[l.id]
        z == 0 && continue
        if hasmode(l, :rail)
            push!(rail[z], l.id)
        elseif hasmode(l, :car)
            push!(road[z], l.id)
        end
    end
    links = [vcat(road[z], rail[z]) for z in 1:nparishes]
    factor(l) = hasmode(net.links[l], :rail) ? 0.0 : Float64(road_factor)
    rule = ZoneCapacityRule(links, factor; key = :outage, trigger = v -> v < v_threshold)
    return OutageResponse(rule, road, rail, steer_penalty, Int32.(fleets), Dict{Int32,Vector{Float64}}(), 0)
end

function _steer!(o::OutageResponse, sim, z::Int, on::Bool)
    tt = travel_times(sim)
    tt === nothing && return nothing
    for l in o.road[z]
        if on
            o.saved[l] = tt.times[:, l]
            tt.times[:, l] .*= o.steer_penalty
        else
            tt.times[:, l] .= pop!(o.saved, l)
        end
    end
    on || return nothing
    hit = Set(o.road[z])
    for v in o.fleets
        vehicle_state(sim, v) === :driving || continue
        r = vehicle_route(sim, v)
        length(r) > 2 && any(in(hit), @view r[2:end-1]) || continue
        reroute!(sim, v, r[end])
        o.reroutes += 1
    end
    return nothing
end

"Readback `v_bus` (V per parish)."
function outage_readback(o::OutageResponse)
    return CouplingReadback("v_bus", function (sim, v, t)
        for z in apply_rule!(o.rule, sim, v, t)
            _steer!(o, sim, z, o.rule.active[z])
        end
    end)
end

# --- heat ------------------------------------------------------------------------

"""
    HeatResponse(; T_hot = 303.15, walk_slowdown = 0.85, beta_penalty = -2.0)

Above `T_hot` (K) walking is slower in the running day (teleport speed
× `walk_slowdown`) and hot hours are recorded; `heat_modifier(h)` turns
them into a `ScoringParams(beta_trav_modifier = …)` penalty in utils/h for
walk and bike legs in the next iteration.
"""
mutable struct HeatResponse
    T_hot::Float64
    walk_slowdown::Float64
    beta_penalty::Float64
    hot::Bool
    hot_intervals::Vector{Tuple{Float64,Float64}}
    T_max::Float64
end
HeatResponse(; T_hot = 303.15, walk_slowdown = 0.85, beta_penalty = -2.0) =
    HeatResponse(T_hot, walk_slowdown, beta_penalty, false, Tuple{Float64,Float64}[], -Inf)

"Readback `T_amb` (K)."
function heat_readback(h::HeatResponse, Δt::Real)
    return CouplingReadback("T_amb", function (sim, T, t)
        h.T_max = max(h.T_max, T)
        hot = T > h.T_hot
        if hot != h.hot
            sp = sim.config.teleport_speed
            sp[:walk] = hot ? sp[:walk] * h.walk_slowdown : sp[:walk] / h.walk_slowdown
            h.hot = hot
        end
        hot && push!(h.hot_intervals, (t, t + Δt))
        return nothing
    end)
end

heat_modifier(h::HeatResponse) =
    (mode, t) -> (mode === :walk || mode === :bike) && any(a <= t < b for (a, b) in h.hot_intervals) ? h.beta_penalty : 0.0
