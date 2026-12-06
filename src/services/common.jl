# Shared helpers for freight, taxi and emergency controllers: Poisson
# sampling, weighted draws, one-to-all travel-time trees and the vehicle-km
# meter.

"""
    poisson_count(rng, λ) -> Int

A Poisson(λ) draw. Large `λ` is split into chunks of at most 30 whose
draws are summed, which keeps Knuth's method exact and fast.
"""
function poisson_count(rng::AbstractRNG, λ::Real)
    λ >= 0 || throw(ArgumentError("λ must be ≥ 0, got $λ"))
    n = 0
    rest = Float64(λ)
    while rest > 0
        μ = min(rest, 30.0)
        rest -= μ
        L = exp(-μ)
        k = 0
        p = rand(rng)
        while p > L
            k += 1
            p *= rand(rng)
        end
        n += k
    end
    return n
end

function _draw_weighted(rng::AbstractRNG, cum::Vector{Float64})
    u = rand(rng) * cum[end]
    return min(searchsortedfirst(cum, u), length(cum))
end

# Draw a time in [t0, t1) from a piecewise-constant hourly profile
# (`profile[h+1]` weights hour h; the profile repeats every 24 h).
function _draw_profile_time(rng::AbstractRNG, profile, t0::Float64, t1::Float64)
    profile === nothing && return t0 + rand(rng) * (t1 - t0)
    for _ in 1:10_000
        t = t0 + rand(rng) * (t1 - t0)
        h = mod(floor(Int, t / 3600), length(profile)) + 1
        rand(rng) * maximum(profile) < profile[h] && return t
    end
    error("hourly profile has no weight in [$t0, $t1)")
end

_link_xy(net::Network, l::Integer) = (n = net.nodes[net.links[l].to]; (n.x, n.y))

# --- one-to-all travel times ------------------------------------------------

"""
    ETATree(network; mode = :car)

Reusable state for one-to-all travel-time searches on `network`, with link
times frozen at the time of the query (time-sliced Dijkstra). Used by the
dispatchers to rank many vehicles against one request with one search.
"""
mutable struct ETATree
    net::Network
    mode::Symbol
    mask::BitVector
    dist::Vector{Float64}
    seen::Vector{UInt32}
    stamp::UInt32
    heap::Vector{Tuple{Float64,Int32}}
    cost::Vector{Float64}
    cost_key::Tuple{UInt64,Int}
    target::Int32
    backward::Bool
end

function ETATree(net::Network; mode::Symbol = :car)
    nn, nl = num_nodes(net), num_links(net)
    return ETATree(net, mode, BitVector(hasmode(l, mode) for l in net.links), fill(Inf, nn), zeros(UInt32, nn),
                   UInt32(0), Tuple{Float64,Int32}[], Float64[freeflow_time(l) for l in net.links], (UInt64(0), -1), Int32(0), true)
end

function _costs!(e::ETATree, tt, t::Float64)
    tt === nothing && return e.cost
    k = (objectid(tt), _bin(tt.bin, size(tt.times, 1), t))
    k == e.cost_key && return e.cost
    @inbounds for l in eachindex(e.cost)
        e.cost[l] = tt.times[k[2], l]
    end
    e.cost_key = k
    return e.cost
end

_dist(e::ETATree, n::Integer) = @inbounds e.seen[n] == e.stamp ? e.dist[n] : Inf

function _dijkstra!(e::ETATree, source::Int32, cost::Vector{Float64}, backward::Bool)
    e.stamp == typemax(UInt32) && (fill!(e.seen, 0); e.stamp = 0)
    e.stamp += 1
    s = e.stamp
    net = e.net
    h = e.heap
    empty!(h)
    e.dist[source] = 0.0
    e.seen[source] = s
    push!(h, (0.0, source))
    while !isempty(h)
        d, u = _hpop!(h)
        d > e.dist[u] && continue
        adj = backward ? net.in_links[u] : net.out_links[u]
        @inbounds for l in adj
            e.mask[l] || continue
            lk = net.links[l]
            v = backward ? lk.from : lk.to
            nd = d + cost[l]
            if e.seen[v] != s || nd < e.dist[v]
                e.seen[v] = s
                e.dist[v] = nd
                _hpush!(h, (nd, v))
            end
        end
    end
    return e
end

function _hpush!(h::Vector{Tuple{Float64,Int32}}, x)
    push!(h, x)
    i = length(h)
    @inbounds while i > 1
        p = i >> 1
        h[p][1] <= x[1] && break
        h[i] = h[p]
        i = p
    end
    @inbounds h[i] = x
    return nothing
end

function _hpop!(h::Vector{Tuple{Float64,Int32}})
    @inbounds top = h[1]
    last = pop!(h)
    n = length(h)
    n == 0 && return top
    i = 1
    @inbounds while true
        c = 2i
        c > n && break
        (c < n && h[c+1][1] < h[c][1]) && (c += 1)
        h[c][1] >= last[1] && break
        h[i] = h[c]
        i = c
    end
    @inbounds h[i] = last
    return top
end

"""
    eta_to!(tree, target_link, t; travel_times = nothing) -> tree

Search backwards from `target_link`: afterwards [`eta`](@ref)`(tree, l)`
is the time to drive from the end of link `l` to the end of `target_link`,
with every link time taken at `t`.
"""
function eta_to!(e::ETATree, target::Integer, t::Real; travel_times = nothing)
    cost = _costs!(e, travel_times, Float64(t))
    g = e.net.links[target]
    _dijkstra!(e, g.from, cost, true)
    e.target = Int32(target)
    e.backward = true
    return e
end

"""
    eta_from!(tree, source_link, t; travel_times = nothing) -> tree

Search forwards from `source_link`: afterwards [`eta`](@ref)`(tree, l)` is
the time to drive from the end of `source_link` to the end of link `l`.
"""
function eta_from!(e::ETATree, source::Integer, t::Real; travel_times = nothing)
    cost = _costs!(e, travel_times, Float64(t))
    _dijkstra!(e, e.net.links[source].to, cost, false)
    e.target = Int32(source)
    e.backward = false
    return e
end

"""
    eta(tree, link) -> Float64

After [`eta_to!`](@ref): time from the end of `link` to the end of the
target. After [`eta_from!`](@ref): time from the end of the source to the
end of `link`. `0` for the target/source link itself, `Inf` if unreachable.
"""
function eta(e::ETATree, l::Integer)
    l == e.target && return 0.0
    lk = e.net.links[l]
    if e.backward
        return _dist(e, lk.to) + e.cost[e.target]
    else
        return _dist(e, lk.from) + e.cost[l]
    end
end

"""
    travel_time_matrix(network, links, t; travel_times = nothing, mode = :car) -> Matrix{Float64}

`M[i, j]` is the time to drive from the end of `links[i]` to the end of
`links[j]` with link times taken at `t` (`0` on the diagonal), by one
forward search per row.
"""
function travel_time_matrix(net::Network, links::AbstractVector{<:Integer}, t::Real;
                            travel_times = nothing, mode::Symbol = :car)
    e = ETATree(net; mode)
    n = length(links)
    M = zeros(n, n)
    for i in 1:n
        eta_from!(e, links[i], t; travel_times)
        for j in 1:n
            M[i, j] = links[i] == links[j] ? 0.0 : eta(e, links[j])
        end
    end
    return M
end

# --- vehicle-km meter -------------------------------------------------------

# Adds each entered link's length to `km[status(vehicle)]` for the fleet's
# vehicles; `owner` maps vehicle id -> index and a status symbol.
struct _KmMeter{F}
    net::Network
    owner::F
end

function handle!(m::_KmMeter, e::LinkEnter)
    _add_km!(m.owner, e.vehicle, m.net.links[e.link].length_m / 1000)
    return nothing
end

_quantile(x::AbstractVector, q) = isempty(x) ? NaN : (s = sort(x); s[clamp(ceil(Int, q * length(s)), 1, length(s))])
_mean(x) = isempty(x) ? NaN : sum(x) / length(x)
