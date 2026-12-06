export bottleneck_network, chain_network, pigou_network, grid_network

const _BIG_CAPACITY = 1.0e7

"""
    bottleneck_network(; capacity_vph = 3600, length_m = 1000, freespeed_mps = 10,
                         lanes = 1) -> Network

A straight corridor of three links `"in" → "bottleneck" → "out"` over nodes
`"1"…"4"`. Only `"bottleneck"` limits flow; `"in"` and `"out"` have
effectively unlimited capacity and storage.
"""
function bottleneck_network(; capacity_vph::Real = 3600, length_m::Real = 1000,
                            freespeed_mps::Real = 10, lanes::Real = 1)
    net = Network(; name = "bottleneck")
    for i in 1:4
        add_node!(net, string(i), 1000.0 * (i - 1), 0.0)
    end
    add_link!(net, "in", "1", "2"; length_m = 1000, freespeed_mps = 20, capacity_vph = _BIG_CAPACITY, lanes = 1000)
    add_link!(net, "bottleneck", "2", "3"; length_m, freespeed_mps, capacity_vph, lanes)
    add_link!(net, "out", "3", "4"; length_m = 1000, freespeed_mps = 20, capacity_vph = _BIG_CAPACITY, lanes = 1000)
    return net
end

"""
    chain_network(; up_length_m = 1000, down_length_m = 37.5, down_capacity_vph = 360,
                    freespeed_mps = 10) -> Network

Four links `"start" → "up" → "down" → "end"`. `"down"` is short (storage
`down_length_m / 7.5` vehicles) and slow to drain, so a queue on it spills
back onto `"up"`.
"""
function chain_network(; up_length_m::Real = 1000, down_length_m::Real = 37.5,
                       down_capacity_vph::Real = 360, freespeed_mps::Real = 10)
    net = Network(; name = "chain")
    for i in 1:5
        add_node!(net, string(i), 1000.0 * (i - 1), 0.0)
    end
    add_link!(net, "start", "1", "2"; length_m = 100, freespeed_mps, capacity_vph = _BIG_CAPACITY, lanes = 100)
    add_link!(net, "up", "2", "3"; length_m = up_length_m, freespeed_mps, capacity_vph = _BIG_CAPACITY, lanes = 10)
    add_link!(net, "down", "3", "4"; length_m = down_length_m, freespeed_mps, capacity_vph = down_capacity_vph)
    add_link!(net, "end", "4", "5"; length_m = 100, freespeed_mps, capacity_vph = _BIG_CAPACITY, lanes = 100)
    return net
end

"""
    pigou_network(; fast_capacity_vph = 1800, fast_length_m = 2000,
                    slow_length_m = 6000, freespeed_mps = 20) -> Network

Two routes between an origin link `"orig"` and a destination link `"dest"`:
a short, capacity-limited top route `"top1" → "top2"` and a long,
uncongestible bottom route `"bot1" → "bot2"`. The routes are
`[orig, top1, top2, dest]` and `[orig, bot1, bot2, dest]`.
"""
function pigou_network(; fast_capacity_vph::Real = 1800, fast_length_m::Real = 2000,
                       slow_length_m::Real = 6000, freespeed_mps::Real = 20)
    net = Network(; name = "pigou")
    add_node!(net, "s", -1000.0, 0.0)
    add_node!(net, "o", 0.0, 0.0)
    add_node!(net, "a", fast_length_m / 2, 500.0)
    add_node!(net, "b", fast_length_m / 2, -500.0)
    add_node!(net, "d", fast_length_m, 0.0)
    add_node!(net, "e", fast_length_m + 1000, 0.0)
    big = (capacity_vph = _BIG_CAPACITY, lanes = 100)
    add_link!(net, "orig", "s", "o"; length_m = 100, freespeed_mps, big...)
    add_link!(net, "top1", "o", "a"; length_m = fast_length_m / 2, freespeed_mps, capacity_vph = fast_capacity_vph, lanes = 10)
    add_link!(net, "top2", "a", "d"; length_m = fast_length_m / 2, freespeed_mps, big...)
    add_link!(net, "bot1", "o", "b"; length_m = slow_length_m / 2, freespeed_mps, big...)
    add_link!(net, "bot2", "b", "d"; length_m = slow_length_m / 2, freespeed_mps, big...)
    add_link!(net, "dest", "d", "e"; length_m = 100, freespeed_mps, big...)
    return net
end

"""
    grid_network(nx, ny; spacing_m = 200, freespeed_mps = 13.89, capacity_vph = 1800,
                 lanes = 1) -> Network

An `nx × ny` grid of nodes named `"i_j"` with links in both directions
between neighbours, named `"i_j>k_l"`.
"""
function grid_network(nx::Integer, ny::Integer; spacing_m::Real = 200, freespeed_mps::Real = 13.89,
                      capacity_vph::Real = 1800, lanes::Real = 1)
    net = Network(; name = "grid$(nx)x$(ny)")
    for j in 1:ny, i in 1:nx
        add_node!(net, "$(i)_$(j)", spacing_m * (i - 1), spacing_m * (j - 1))
    end
    for j in 1:ny, i in 1:nx, (di, dj) in ((1, 0), (0, 1), (-1, 0), (0, -1))
        k, l = i + di, j + dj
        (1 <= k <= nx && 1 <= l <= ny) || continue
        add_link!(net, "$(i)_$(j)>$(k)_$(l)", "$(i)_$(j)", "$(k)_$(l)";
                  length_m = spacing_m, freespeed_mps, capacity_vph, lanes)
    end
    return net
end

export add_trips!

"""
    add_trips!(pop, net, n; route, departure = 0.0, headway = 0.0, mode = :car,
               prefix = "p", from = :home, to = :work) -> Vector{Int32}

Add `n` persons, each with the plan `from → leg(mode, route) → to`, where
`route` is a vector of link names or ids. Person `k` (1-based) leaves at
`departure + (k - 1) * headway`. Returns the new person ids.
"""
function add_trips!(pop::Population, net::Network, n::Integer; route, departure::Real = 0.0,
                    headway::Real = 0.0, mode::Symbol = :car, prefix::AbstractString = "p",
                    from::Symbol = :home, to::Symbol = :work)
    r = Int32[link_id(net, l) for l in route]
    start = num_persons(pop)
    return map(1:n) do k
        plan = Plan([Activity(from, r[1]; end_time = departure + (k - 1) * headway),
                     Leg(mode; route = copy(r)),
                     Activity(to, r[end])])
        add_person!(pop, "$(prefix)$(start + k)"; plans = [plan])
    end
end
