export TravelTimes, TravelTimeCollector, Router, update!, link_travel_time, route_travel_time
export shortest_path, route!, route_plan!
export ETATree, eta_to!, eta_from!, eta

"""
    TravelTimes(network; bin = 900.0, nbins = 120)

Time-dependent link travel times in seconds: `times[k, link]` holds the
time to cross `link` when entering it during `[(k-1)*bin, k*bin)`. Times
before the first slot use the first, times after the last use the last.
Starts at free flow; [`update!`](@ref) blends in times experienced in a
simulation (from a [`TravelTimeCollector`](@ref) or an [`EventLog`](@ref)).

Travel times never go below free flow; the A* heuristic of
[`shortest_path`](@ref) relies on it. Keep that if you write `times` directly.
"""
struct TravelTimes
    bin::Float64
    times::Matrix{Float64}
    freeflow::Vector{Float64}
end

function TravelTimes(net::Network; bin::Real = 900.0, nbins::Integer = 30 * 4)
    bin > 0 && nbins > 0 || throw(ArgumentError("bin and nbins must be > 0"))
    ff = Float64[freeflow_time(l) for l in net.links]
    return TravelTimes(Float64(bin), repeat(permutedims(ff), nbins), ff)
end

Base.show(io::IO, tt::TravelTimes) =
    print(io, "TravelTimes(", size(tt.times, 2), " links, ", size(tt.times, 1), " × ", tt.bin, " s)")

@inline _bin(bin::Float64, nbins::Int, t::Float64) = clamp(floor(Int, t / bin) + 1, 1, nbins)

"Travel time of `link` for a vehicle entering it at time `t`."
@inline link_travel_time(tt::TravelTimes, link::Integer, t::Real) =
    @inbounds tt.times[_bin(tt.bin, size(tt.times, 1), Float64(t)), link]
@inline link_travel_time(::Nothing, ff::Vector{Float64}, link::Integer, ::Real) = @inbounds ff[link]
@inline link_travel_time(tt::TravelTimes, ::Vector{Float64}, link::Integer, t::Real) = link_travel_time(tt, link, t)

"""
    TravelTimeCollector(network; bin = 900.0, nbins = 120, alpha = 1.0)

Event handler that records the time each vehicle takes to cross each link
(from its [`LinkEnter`](@ref) to its [`LinkLeave`](@ref)), binned by entry
time. Departure and arrival links are not counted, as the vehicle does not
cross them whole. Feed the result into a [`TravelTimes`](@ref) with
[`update!`](@ref), which applies the smoothing factor `alpha`:
`new = (1 - alpha) * old + alpha * observed`.
"""
struct TravelTimeCollector
    bin::Float64
    alpha::Float64
    sum::Matrix{Float64}
    count::Matrix{Int32}
    enter_time::Vector{Float64}
    enter_link::Vector{Int32}
end

function TravelTimeCollector(net::Network; bin::Real = 900.0, nbins::Integer = 30 * 4, alpha::Real = 1.0)
    0 < alpha <= 1 || throw(ArgumentError("alpha must be in (0, 1]"))
    n = num_links(net)
    return TravelTimeCollector(Float64(bin), Float64(alpha), zeros(nbins, n), zeros(Int32, nbins, n),
                               Float64[], Int32[])
end

function handle!(c::TravelTimeCollector, e::LinkEnter)
    v = e.vehicle
    if v > length(c.enter_link)
        n = max(v, 2 * length(c.enter_link))
        resize!(c.enter_time, n)
        old = length(c.enter_link)
        resize!(c.enter_link, n)
        fill!(view(c.enter_link, old+1:n), 0)
    end
    @inbounds c.enter_time[v] = e.time
    @inbounds c.enter_link[v] = e.link
    return nothing
end

function handle!(c::TravelTimeCollector, e::LinkLeave)
    v = e.vehicle
    (v <= length(c.enter_link) && @inbounds(c.enter_link[v]) == e.link) || return nothing
    @inbounds begin
        k = _bin(c.bin, size(c.sum, 1), c.enter_time[v])
        c.sum[k, e.link] += e.time - c.enter_time[v]
        c.count[k, e.link] += 1
        c.enter_link[v] = 0
    end
    return nothing
end

function handle!(c::TravelTimeCollector, e::VehicleLeavesTraffic)
    e.vehicle <= length(c.enter_link) && (@inbounds c.enter_link[e.vehicle] = 0)
    return nothing
end

function reset!(c::TravelTimeCollector)
    fill!(c.sum, 0.0)
    fill!(c.count, 0)
    fill!(c.enter_link, 0)
    return c
end

"""
    update!(tt::TravelTimes, collector::TravelTimeCollector; alpha = collector.alpha) -> tt
    update!(tt::TravelTimes, log::EventLog; alpha = 1.0) -> tt

Blend observed mean link travel times into `tt`: `new = (1 - alpha) * old +
alpha * observed`. A slot nobody entered observes free flow; observations
are floored at free flow. The collector's `bin` and slot count must match.
"""
function update!(tt::TravelTimes, c::TravelTimeCollector; alpha::Real = c.alpha)
    size(c.sum) == size(tt.times) && c.bin == tt.bin ||
        throw(ArgumentError("collector bins $(size(c.sum, 1)) × $(c.bin) s do not match $(tt)"))
    a = Float64(alpha)
    @inbounds for l in axes(tt.times, 2)
        ff = tt.freeflow[l]
        for k in axes(tt.times, 1)
            n = c.count[k, l]
            obs = n == 0 ? ff : max(ff, c.sum[k, l] / n)
            tt.times[k, l] = (1 - a) * tt.times[k, l] + a * obs
        end
    end
    return tt
end

function update!(tt::TravelTimes, log::EventLog; alpha::Real = 1.0)
    nbins, nlinks = size(tt.times)
    c = TravelTimeCollector(Float64(tt.bin), Float64(alpha), zeros(nbins, nlinks), zeros(Int32, nbins, nlinks),
                            Float64[], Int32[])
    for e in log.events
        handle!(c, e)
    end
    return update!(tt, c)
end

"""
    route_travel_time(network, route, departure_time; travel_times = nothing) -> Float64

Time from leaving the end of `route[1]` at `departure_time` to reaching the
end of `route[end]`, entering each link at the time the previous one is
left. Free flow when `travel_times` is `nothing`.
"""
function route_travel_time(net::Network, route::AbstractVector{<:Integer}, t0::Real;
                           tt::Union{Nothing,TravelTimes} = nothing, travel_times = tt)
    t = Float64(t0)
    for k in 2:length(route)
        l = route[k]
        t += travel_times === nothing ? freeflow_time(net.links[l]) : link_travel_time(travel_times, l, t)
    end
    return t - t0
end

# --- router -----------------------------------------------------------------

"""
    Router(network)

Reusable shortest-path search state for `network`: compact adjacency,
per-mode link masks and preallocated labels and heap, so repeated
[`shortest_path`](@ref) calls do not allocate beyond the returned route.
Not thread-safe: use one `Router` per thread.
"""
mutable struct Router
    net::Network
    out_ptr::Vector{Int32}
    out_link::Vector{Int32}
    link_to::Vector{Int32}
    freeflow::Vector{Float64}
    x::Vector{Float64}
    y::Vector{Float64}
    hspeed::Float64
    masks::Dict{Symbol,BitVector}
    arr::Vector{Float64}
    pred::Vector{Int32}
    seen::Vector{UInt32}
    done::Vector{UInt32}
    stamp::UInt32
    heap_key::Vector{Float64}
    heap_node::Vector{Int32}
end

function Router(net::Network)
    nn = num_nodes(net)
    out_ptr = Vector{Int32}(undef, nn + 1)
    out_ptr[1] = 1
    for n in 1:nn
        out_ptr[n+1] = out_ptr[n] + length(net.out_links[n])
    end
    out_link = reduce(vcat, net.out_links; init = Int32[])
    x = Float64[n.x for n in net.nodes]
    y = Float64[n.y for n in net.nodes]
    # Fastest straight-line progress any link allows: dist / hspeed never
    # overestimates the remaining time, so A* stays exact.
    hspeed = 0.0
    for l in net.links
        d = hypot(x[l.to] - x[l.from], y[l.to] - y[l.from])
        hspeed = max(hspeed, d / freeflow_time(l))
    end
    (isfinite(hspeed) && all(isfinite, x) && all(isfinite, y)) || (hspeed = Inf)
    return Router(net, out_ptr, out_link, Int32[l.to for l in net.links], Float64[freeflow_time(l) for l in net.links],
                  x, y, hspeed, Dict{Symbol,BitVector}(), zeros(nn), zeros(Int32, nn), zeros(UInt32, nn),
                  zeros(UInt32, nn), UInt32(0), Float64[], Int32[])
end

Base.show(io::IO, r::Router) = print(io, "Router(", r.net, ")")

_mask(r::Router, mode::Symbol) =
    get!(() -> BitVector(hasmode(l, mode) for l in r.net.links), r.masks, mode)

function _next_stamp!(r::Router)
    if r.stamp == typemax(UInt32)
        fill!(r.seen, 0)
        fill!(r.done, 0)
        r.stamp = 0
    end
    r.stamp += 1
    return r.stamp
end

@inline function _heap_push!(r::Router, key::Float64, node::Int32)
    k, v = r.heap_key, r.heap_node
    push!(k, key)
    push!(v, node)
    i = length(k)
    @inbounds while i > 1
        p = i >> 1
        k[p] <= key && break
        k[i] = k[p]
        v[i] = v[p]
        i = p
    end
    @inbounds k[i] = key
    @inbounds v[i] = node
    return nothing
end

@inline function _heap_pop!(r::Router)
    k, v = r.heap_key, r.heap_node
    @inbounds node = v[1]
    @inbounds lastk = k[end]
    @inbounds lastv = v[end]
    pop!(k)
    pop!(v)
    n = length(k)
    if n > 0
        i = 1
        @inbounds while true
            c = 2i
            c > n && break
            (c < n && k[c+1] < k[c]) && (c += 1)
            k[c] >= lastk && break
            k[i] = k[c]
            v[i] = v[c]
            i = c
        end
        @inbounds k[i] = lastk
        @inbounds v[i] = lastv
    end
    return node
end

# Earliest arrival at node `target` leaving node `source` at `t0`; labels
# are left in `r.arr` / `r.pred` for `_collect_route`. `Inf` if unreachable.
function _search!(r::Router, source::Int32, target::Int32, t0::Float64, tt, mask::BitVector, astar::Bool)
    stamp = _next_stamp!(r)
    empty!(r.heap_key)
    empty!(r.heap_node)
    arr, pred, seen, done = r.arr, r.pred, r.seen, r.done
    x, y = r.x, r.y
    use_h = astar && isfinite(r.hspeed)
    hs = use_h ? 1 / r.hspeed : 0.0
    @inbounds tx, ty = x[target], y[target]
    @inbounds begin
        arr[source] = t0
        pred[source] = 0
        seen[source] = stamp
    end
    _heap_push!(r, use_h ? t0 + hypot(x[source] - tx, y[source] - ty) * hs : t0, source)
    ff = r.freeflow
    while !isempty(r.heap_key)
        u = _heap_pop!(r)
        @inbounds done[u] == stamp && continue
        @inbounds done[u] = stamp
        u == target && return @inbounds arr[u]
        @inbounds tu = arr[u]
        @inbounds for j in r.out_ptr[u]:(r.out_ptr[u+1]-1)
            l = r.out_link[j]
            mask[l] || continue
            v = r.link_to[l]
            done[v] == stamp && continue
            tv = tu + link_travel_time(tt, ff, l, tu)
            if seen[v] != stamp || tv < arr[v]
                seen[v] = stamp
                arr[v] = tv
                pred[v] = l
                _heap_push!(r, use_h ? tv + hypot(x[v] - tx, y[v] - ty) * hs : tv, v)
            end
        end
    end
    return Inf
end

function _collect_route(r::Router, from::Int32, to::Int32, source::Int32, target::Int32)
    n = 0
    v = target
    @inbounds while v != source
        n += 1
        v = r.net.links[r.pred[v]].from
    end
    route = Vector{Int32}(undef, n + 2)
    route[1] = from
    route[end] = to
    v = target
    i = n + 1
    @inbounds while v != source
        l = r.pred[v]
        route[i] = l
        i -= 1
        v = r.net.links[l].from
    end
    return route
end

# Route and arrival time at the end of `to`; `(Int32[], Inf)` if unreachable.
function _route(r::Router, from::Int32, to::Int32, t0::Float64, tt, mode::Symbol, astar::Bool)
    links = r.net.links
    from == to && return Int32[from], t0
    source, target = links[from].to, links[to].from
    if source == target
        tarr = t0
    else
        tarr = _search!(r, source, target, t0, tt, _mask(r, mode), astar)
        isfinite(tarr) || return Int32[], Inf
    end
    route = source == target ? Int32[from, to] : _collect_route(r, from, to, source, target)
    return route, tarr + link_travel_time(tt, r.freeflow, to, tarr)
end

"""
    shortest_path(router_or_network, from_link, to_link, departure_time;
                  travel_times = nothing, mode = :car, astar = true) -> Vector{Int32}

Least-travel-time route as link ids, starting with `from_link` and ending
with `to_link` (the route convention of [`Leg`](@ref)): the vehicle leaves
the end of `from_link` at `departure_time` and the route minimises its
arrival at the end of `to_link`. Link times come from `travel_times`
([`TravelTimes`](@ref), looked up at the time each link is entered) or are
free flow when `nothing`. Intermediate links must allow `mode`. Returns an
empty vector when `to_link` is unreachable.

Time-dependent Dijkstra over nodes, with an A* straight-line bound unless
`astar = false`; both give the same cost. Pass a [`Router`](@ref) for
repeated queries; the `Network` method builds one per call. `tt` is
accepted as a short alias of `travel_times`.
"""
function shortest_path(r::Router, from::Integer, to::Integer, t0::Real;
                       tt::Union{Nothing,TravelTimes} = nothing, travel_times::Union{Nothing,TravelTimes} = tt,
                       mode::Symbol = :car, astar::Bool = true)
    f, g = link_id(r.net, from), link_id(r.net, to)
    return first(_route(r, f, g, Float64(t0), travel_times, mode, astar))
end
shortest_path(net::Network, from, to, t0::Real; kw...) =
    shortest_path(Router(net), link_id(net, from), link_id(net, to), t0; kw...)

"""
    route_plan!(router, plan; travel_times = nothing, modes = (:car,),
                reroute = false, start_time = 0.0) -> plan

Route the legs of `plan` whose mode is in `modes` and whose route is empty
(every such leg when `reroute = true`). Each leg departs at its
`departure_time` if set, otherwise when the previous activity ends, with
activity times propagated along the plan using routed travel times.
Throws if a leg's destination is unreachable.
"""
function route_plan!(r::Router, plan::Plan; tt::Union{Nothing,TravelTimes} = nothing,
                     travel_times::Union{Nothing,TravelTimes} = tt, modes = (:car,), reroute::Bool = false,
                     start_time::Real = 0.0)
    els = plan.elements
    t = Float64(start_time)
    for i in 2:2:length(els)-1
        leg = els[i]::Leg
        from = els[i-1]::Activity
        to = els[i+1]::Activity
        tend = _activity_end_time(from, t)
        t = isfinite(leg.departure_time) ? leg.departure_time : isfinite(tend) ? max(tend, t) : t
        if leg.mode in modes
            if isempty(leg.route) || reroute
                route, tarr = _route(r, from.link, to.link, t, travel_times, leg.mode, true)
                isempty(route) && throw(ArgumentError(
                    "no $(leg.mode) route from link $(r.net.links[from.link].name) to $(r.net.links[to.link].name)"))
                leg.route = route
                t = tarr
            else
                t += route_travel_time(r.net, leg.route, t; travel_times)
            end
        elseif isfinite(leg.travel_time)
            t += leg.travel_time
        end
    end
    return plan
end

"""
    route!(population, network; travel_times = nothing, modes = (:car,),
           reroute = false, threaded = Threads.nthreads() > 1, rng = nothing) -> population

Route the selected plan of every person with [`route_plan!`](@ref). With
`threaded`, persons are split into one chunk per thread, each with its own
[`Router`](@ref); the result is identical to a serial run. Routing is
deterministic, so `rng` is accepted for API symmetry and unused.
"""
function route!(pop::Population, net::Network; tt::Union{Nothing,TravelTimes} = nothing,
                travel_times::Union{Nothing,TravelTimes} = tt, modes = (:car,), reroute::Bool = false,
                threaded::Bool = Threads.nthreads() > 1, rng = nothing, start_time::Real = 0.0)
    persons = pop.persons
    work(r, range) = for k in range
        p = persons[k]
        isempty(p.plans) || route_plan!(r, selected_plan(p); travel_times, modes, reroute, start_time)
    end
    n = length(persons)
    nchunks = threaded ? min(Threads.nthreads(), cld(n, 64)) : 1
    if nchunks <= 1
        work(Router(net), 1:n)
    else
        chunks = collect(Iterators.partition(1:n, cld(n, nchunks)))
        tasks = [Threads.@spawn work(Router(net), c) for c in chunks]
        foreach(fetch, tasks)
    end
    return pop
end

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
