# Shared helpers for freight, taxi and emergency controllers: Poisson
# sampling, weighted draws, travel-time matrices and the vehicle-km meter.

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
