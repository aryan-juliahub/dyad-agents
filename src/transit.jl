export TransitStop, TransitRoute, Departure, TransitLine, TransitSchedule
export add_stop!, add_line!, add_route!, stop_link, stop_id, line_id, num_stops, num_lines, num_routes, num_departures
export transit_network_mode, route_is_contiguous, parse_gtfs_time, read_gtfs

"""
    TransitStop(id, name, title, x, y, node, link)

A stop facility. `id` is the 1-based index in `schedule.stops`, `name` the
external id (GTFS `stop_id`), `title` the human-readable name. `x`, `y` are in
the network CRS. `node` is the network node the stop is snapped to and `link`
the default link serving it (a link of the stop's network mode ending at
`node`); both are `0` when the stop is not snapped. A route may serve the stop
from another link into `node`, see [`TransitRoute`](@ref).
"""
struct TransitStop
    id::Int32
    name::String
    title::String
    x::Float64
    y::Float64
    node::Int32
    link::Int32
end

"""
    Departure(time, vehicle, trip)

One run of a [`TransitRoute`](@ref): leaves the first stop at `time` (seconds
since midnight of the service day, may exceed 86400) with vehicle `vehicle`.
`trip` is the source trip id (GTFS `trip_id`).
"""
struct Departure
    time::Float64
    vehicle::String
    trip::String
end

"""
    TransitRoute

A stop pattern of a [`TransitLine`](@ref) with fixed run times, and its runs.

- `id`, `name`: index in `schedule.routes` and external id
- `line`: id of the owning line; `mode`: `:rail`, `:bus` or `:tram`
- `stops`: stop ids in visiting order
- `links`: the network route driven, first link to last (the [`Leg`](@ref)
  convention); consecutive links are contiguous
- `stop_index`: position in `links` of the link serving each stop, so the
  vehicle serves `stops[k]` at the end of `links[stop_index[k]]`
- `arrival_offsets`, `departure_offsets`: seconds after the departure time
  at which the vehicle arrives at / leaves each stop
- `departures`: runs, sorted by time
"""
struct TransitRoute
    id::Int32
    name::String
    line::Int32
    mode::Symbol
    stops::Vector{Int32}
    links::Vector{Int32}
    stop_index::Vector{Int32}
    arrival_offsets::Vector{Float64}
    departure_offsets::Vector{Float64}
    departures::Vector{Departure}
end

"Link serving the `k`-th stop of `route`."
stop_link(r::TransitRoute, k::Integer) = r.links[r.stop_index[k]]

"""
    TransitLine(id, name, short_name, long_name, mode, color, routes)

A public transport line (GTFS route): `name` is the external id, `routes`
the ids of its [`TransitRoute`](@ref)s.
"""
struct TransitLine
    id::Int32
    name::String
    short_name::String
    long_name::String
    mode::Symbol
    color::String
    routes::Vector{Int32}
end

"""
    TransitSchedule()

Stops, lines, routes and departures. Build by hand with [`add_stop!`](@ref),
[`add_line!`](@ref) and [`add_route!`](@ref), or from GTFS with
[`read_gtfs`](@ref). Rail routes run on `:rail` links; bus and tram routes
run on road links that allow `:bus` (see [`transit_network_mode`](@ref)).
`service_date` is the day the schedule was filtered for, or `nothing`.
"""
struct TransitSchedule
    stops::Vector{TransitStop}
    lines::Vector{TransitLine}
    routes::Vector{TransitRoute}
    stop_index::Dict{String,Int32}
    line_index::Dict{String,Int32}
    route_index::Dict{String,Int32}
    service_date::Union{Date,Nothing}
end

TransitSchedule(; service_date::Union{Date,Nothing} = nothing) = TransitSchedule(
    TransitStop[], TransitLine[], TransitRoute[], Dict{String,Int32}(), Dict{String,Int32}(),
    Dict{String,Int32}(), service_date)

num_stops(s::TransitSchedule) = length(s.stops)
num_lines(s::TransitSchedule) = length(s.lines)
num_routes(s::TransitSchedule) = length(s.routes)
"Total number of departures over all routes."
num_departures(s::TransitSchedule) = sum((length(r.departures) for r in s.routes); init = 0)

function Base.show(io::IO, s::TransitSchedule)
    print(io, "TransitSchedule(", num_stops(s), " stops, ", num_lines(s), " lines, ", num_routes(s),
          " routes, ", num_departures(s), " departures",
          s.service_date === nothing ? "" : ", " * string(s.service_date), ")")
end

"Internal id of the stop with external id `name`."
stop_id(s::TransitSchedule, name::AbstractString) = get(() -> throw(KeyError(name)), s.stop_index, name)
"Internal id of the line with external id `name`."
line_id(s::TransitSchedule, name::AbstractString) = get(() -> throw(KeyError(name)), s.line_index, name)

"""
    transit_network_mode(mode) -> Symbol

Network mode whose links a transit vehicle of `mode` drives on: `:rail` for
`:rail`, `:bus` for `:bus` and `:tram` (trams share the street network).
"""
transit_network_mode(m::Symbol) = m === :rail ? :rail : :bus

"""
    add_stop!(schedule, name, x, y; title = name, node = 0, link = 0) -> Int32
"""
function add_stop!(s::TransitSchedule, name::AbstractString, x::Real, y::Real;
                   title::AbstractString = name, node::Integer = 0, link::Integer = 0)
    haskey(s.stop_index, name) && throw(ArgumentError("duplicate stop id $(repr(name))"))
    id = Int32(num_stops(s) + 1)
    push!(s.stops, TransitStop(id, String(name), String(title), x, y, node, link))
    s.stop_index[String(name)] = id
    return id
end

"""
    add_line!(schedule, name; mode, short_name = "", long_name = "", color = "") -> Int32
"""
function add_line!(s::TransitSchedule, name::AbstractString; mode::Symbol, short_name::AbstractString = "",
                   long_name::AbstractString = "", color::AbstractString = "")
    haskey(s.line_index, name) && throw(ArgumentError("duplicate line id $(repr(name))"))
    mode in MODES || throw(ArgumentError("unknown mode $(repr(mode))"))
    id = Int32(num_lines(s) + 1)
    push!(s.lines, TransitLine(id, String(name), String(short_name), String(long_name), mode, String(color), Int32[]))
    s.line_index[String(name)] = id
    return id
end

"""
    add_route!(schedule, line, name; stops, links, stop_index, arrival_offsets,
               departure_offsets = arrival_offsets, departures = Departure[]) -> Int32

Append a route to `line` (id or external id). `stops` are stop ids;
`stop_index[k]` is the position in `links` serving `stops[k]` and must be
non-decreasing. Departures are sorted by time.
"""
function add_route!(s::TransitSchedule, line, name::AbstractString; stops::AbstractVector{<:Integer},
                    links::AbstractVector{<:Integer}, stop_index::AbstractVector{<:Integer},
                    arrival_offsets::AbstractVector{<:Real}, departure_offsets::AbstractVector{<:Real} = arrival_offsets,
                    departures::AbstractVector{Departure} = Departure[])
    haskey(s.route_index, name) && throw(ArgumentError("duplicate route id $(repr(name))"))
    lid = line isa AbstractString ? line_id(s, line) : Int32(line)
    n = length(stops)
    n >= 2 || throw(ArgumentError("route $(repr(name)) needs at least two stops"))
    length(stop_index) == length(arrival_offsets) == length(departure_offsets) == n ||
        throw(ArgumentError("route $(repr(name)): stops, stop_index and offsets differ in length"))
    issorted(stop_index) && all(i -> 1 <= i <= length(links), stop_index) ||
        throw(ArgumentError("route $(repr(name)): stop_index must be non-decreasing positions in links"))
    all(st -> 1 <= st <= num_stops(s), stops) || throw(ArgumentError("route $(repr(name)): unknown stop id"))
    id = Int32(num_routes(s) + 1)
    push!(s.routes, TransitRoute(id, String(name), lid, s.lines[lid].mode, Int32.(stops), Int32.(links),
                                 Int32.(stop_index), Float64.(arrival_offsets), Float64.(departure_offsets),
                                 sort(collect(departures); by = d -> d.time)))
    push!(s.lines[lid].routes, id)
    s.route_index[String(name)] = id
    return id
end

"`true` if every link of `route` starts where the previous one ends."
route_is_contiguous(net::Network, r::TransitRoute) =
    all(net.links[r.links[i]].to == net.links[r.links[i+1]].from for i in 1:length(r.links)-1)

# --- GTFS ------------------------------------------------------------------

"""
    parse_gtfs_time(s) -> Float64

Seconds since midnight of the service day for a GTFS `H:MM:SS` time; hours
may be 24 or more for trips running past midnight. Empty or missing gives `NaN`.
"""
function parse_gtfs_time(s)
    (s === missing || isempty(strip(s))) && return NaN
    p = split(strip(s), ':')
    length(p) == 3 || throw(ArgumentError("bad GTFS time $(repr(s))"))
    return 3600.0 * parse(Int, p[1]) + 60.0 * parse(Int, p[2]) + parse(Int, p[3])
end

const _GTFS_ROUTE_TYPES = Dict(0 => :tram, 1 => :rail, 2 => :rail, 3 => :bus, 5 => :tram, 7 => :tram,
                               11 => :bus, 12 => :rail)

function _gtfs_mode(route_type::AbstractString)
    t = parse(Int, strip(route_type))
    haskey(_GTFS_ROUTE_TYPES, t) && return _GTFS_ROUTE_TYPES[t]
    100 <= t < 200 && return :rail   # extended types: railway services
    400 <= t < 500 && return :rail   # urban railway
    700 <= t < 800 && return :bus
    900 <= t < 1000 && return :tram
    return nothing
end

const _GTFS_FILES = ("stops.txt", "routes.txt", "trips.txt", "stop_times.txt", "calendar.txt", "calendar_dates.txt")

# Reads GTFS tables from a folder or a .zip (entries may sit in a subfolder).
function _gtfs_reader(path::AbstractString)
    if isdir(path)
        return name -> (f = joinpath(path, name); isfile(f) ? _gtfs_csv(f) : nothing)
    end
    isfile(path) || throw(ArgumentError("GTFS path $(repr(path)) is neither a folder nor a file"))
    zr = ZipFile.Reader(path)
    try
        files = Dict{String,Vector{UInt8}}()
        for f in zr.files
            b = basename(f.name)
            b in _GTFS_FILES && !haskey(files, b) && (files[b] = read(f))
        end
        return name -> haskey(files, name) ? _gtfs_csv(files[name]) : nothing
    finally
        close(zr)
    end
end

_gtfs_csv(src) = CSV.File(src; types = String, stringtype = String, pool = false, strict = true,
                          normalizenames = false)

_gcol(row, c::Symbol) = (v = get(row, c, missing); v === missing ? "" : strip(v))

function _active_services(table, date::Date)
    active = Set{String}()
    cal = table("calendar.txt")
    if cal !== nothing
        wd = (:monday, :tuesday, :wednesday, :thursday, :friday, :saturday, :sunday)[dayofweek(date)]
        d = parse(Int, Dates.format(date, "yyyymmdd"))
        for r in cal
            parse(Int, _gcol(r, :start_date)) <= d <= parse(Int, _gcol(r, :end_date)) &&
                _gcol(r, wd) == "1" && push!(active, _gcol(r, :service_id))
        end
    end
    cd = table("calendar_dates.txt")
    if cd !== nothing
        ds = Dates.format(date, "yyyymmdd")
        for r in cd
            _gcol(r, :date) == ds || continue
            e = _gcol(r, :exception_type)
            e == "1" ? push!(active, _gcol(r, :service_id)) :
            e == "2" ? delete!(active, _gcol(r, :service_id)) : nothing
        end
    end
    cal === nothing && cd === nothing && throw(ArgumentError("GTFS feed has neither calendar.txt nor calendar_dates.txt"))
    return active
end

# Affine map lon/lat -> network x/y, least-squares fitted on the nodes that
# carry both; exact for a linear CRS and sub-metre for TM over a city.
function _lonlat_projection(net::Network)
    ns = [n for n in net.nodes if isfinite(n.lon) && isfinite(n.lat)]
    length(ns) >= 3 || throw(ArgumentError(
        "read_gtfs: the network needs lon/lat on its nodes to place stops; pass `project` instead"))
    lon0 = sum(n.lon for n in ns) / length(ns)
    lat0 = sum(n.lat for n in ns) / length(ns)
    A = [[n.lon - lon0 for n in ns] [n.lat - lat0 for n in ns] ones(length(ns))]
    cx = A \ [n.x for n in ns]
    cy = A \ [n.y for n in ns]
    return (lon, lat) -> (cx[1] * (lon - lon0) + cx[2] * (lat - lat0) + cx[3],
                          cy[1] * (lon - lon0) + cy[2] * (lat - lat0) + cy[3])
end

_has_in(net, n, mask) = any(l -> net.links[l].modes & mask != 0, net.in_links[n])
_has_out(net, n, mask) = any(l -> net.links[l].modes & mask != 0, net.out_links[n])

function _snap_node(net::Network, candidates::Vector{Int32}, x, y)
    best, bd = Int32(0), Inf
    for n in candidates
        d = hypot(net.nodes[n].x - x, net.nodes[n].y - y)
        d < bd && ((best, bd) = (n, d))
    end
    return best
end

function _seg_dist(net::Network, l::Link, x, y)
    a, b = net.nodes[l.from], net.nodes[l.to]
    dx, dy = b.x - a.x, b.y - a.y
    L2 = dx^2 + dy^2
    t = L2 == 0 ? 0.0 : clamp(((x - a.x) * dx + (y - a.y) * dy) / L2, 0.0, 1.0)
    return hypot(a.x + t * dx - x, a.y + t * dy - y)
end

"Link of `mask` into `node` nearest to (x, y); ties go to the lowest id."
function _nearest_inlink(net::Network, node::Int32, mask::UInt16, x, y)
    best, bd = Int32(0), Inf
    for l in sort(net.in_links[node])
        net.links[l].modes & mask == 0 && continue
        d = _seg_dist(net, net.links[l], x, y)
        d < bd && ((best, bd) = (l, d))
    end
    return best
end

# Free-flow Dijkstra over links allowing `mask`; returns the link ids from
# `src` to `dst` (empty if src == dst, `nothing` if unreachable).
# Private fallback until the routing module provides shortest paths.
struct _TransitRouter
    dist::Vector{Float64}
    pred::Vector{Int32}
    touched::Vector{Int32}
end
_TransitRouter(net::Network) = _TransitRouter(fill(Inf, num_nodes(net)), zeros(Int32, num_nodes(net)), Int32[])

function _node_path(r::_TransitRouter, net::Network, src::Int32, dst::Int32, mask::UInt16)
    src == dst && return Int32[]
    for n in r.touched
        r.dist[n] = Inf
        r.pred[n] = 0
    end
    empty!(r.touched)
    heap = BinaryMinHeap{Tuple{Float64,Int32}}()
    r.dist[src] = 0.0
    push!(r.touched, src)
    push!(heap, (0.0, src))
    while !isempty(heap)
        d, n = pop!(heap)
        d > r.dist[n] && continue
        n == dst && break
        for l in net.out_links[n]
            link = net.links[l]
            link.modes & mask == 0 && continue
            nd = d + freeflow_time(link)
            if nd < r.dist[link.to]
                isinf(r.dist[link.to]) && push!(r.touched, link.to)
                r.dist[link.to] = nd
                r.pred[link.to] = l
                push!(heap, (nd, link.to))
            end
        end
    end
    isinf(r.dist[dst]) && return nothing
    path = Int32[]
    n = dst
    while n != src
        l = r.pred[n]
        push!(path, l)
        n = net.links[l].from
    end
    return reverse!(path)
end

function _fill_times!(arr::Vector{Float64}, dep::Vector{Float64}, xs, ys)
    for i in eachindex(arr)
        isnan(arr[i]) && (arr[i] = dep[i])
        isnan(dep[i]) && (dep[i] = arr[i])
    end
    known = findall(!isnan, arr)
    (isempty(known) || first(known) != 1 || last(known) != length(arr)) &&
        throw(ArgumentError("first and last stop of a trip need times"))
    cum = zeros(length(xs))
    for i in 2:length(xs)
        cum[i] = cum[i-1] + hypot(xs[i] - xs[i-1], ys[i] - ys[i-1])
    end
    for (a, b) in zip(known, known[2:end]), i in a+1:b-1
        f = cum[b] == cum[a] ? (i - a) / (b - a) : (cum[i] - cum[a]) / (cum[b] - cum[a])
        arr[i] = dep[i] = round(dep[a] + f * (arr[b] - dep[a]))  # GTFS resolution is 1 s
    end
    return arr, dep
end

"""
    read_gtfs(path; net, service_date = nothing, modes = (:rail, :bus, :tram),
              project = nothing) -> TransitSchedule

Import a GTFS feed from a folder or `.zip`: `stops.txt`, `routes.txt`,
`trips.txt`, `stop_times.txt` and `calendar.txt` and/or `calendar_dates.txt`.

- `service_date::Date`: keep only trips whose service runs that day
  (calendar weekday and date range, then `calendar_dates` additions and
  removals). `nothing` keeps every trip.
- `modes`: transit modes to import. GTFS `route_type` maps 0→`:tram`,
  1, 2→`:rail`, 3→`:bus` (and the extended types likewise).
- Stops are snapped to the nearest node of `net` that has links of
  [`transit_network_mode`](@ref) in and out. Coordinates are placed with
  `project(lon, lat) -> (x, y)`, by default an affine map fitted on the
  network nodes' lon/lat.
- Trips with the same line, stop sequence and run times become one
  [`TransitRoute`](@ref) with one [`Departure`](@ref) per trip; the vehicle
  id is the trip id. The links between consecutive stops are the free-flow
  fastest path. Times are seconds after midnight of the service day and may
  exceed 86400; missing intermediate times are interpolated by distance
  and rounded to the second.

Trips whose stops cannot be connected on the network are skipped with a
warning.
"""
function read_gtfs(path::AbstractString; net::Network, service_date::Union{Date,Nothing} = nothing,
                   modes = (:rail, :bus, :tram), project = nothing)
    table = _gtfs_reader(path)
    req(name) = (t = table(name); t === nothing ? throw(ArgumentError("GTFS feed lacks $name")) : t)
    proj = project === nothing ? _lonlat_projection(net) : project
    wanted = Set{Symbol}(modes)

    lines = Tuple{String,String,String,Symbol,String}[]
    linemode = Dict{String,Symbol}()
    for r in req("routes.txt")
        m = _gtfs_mode(_gcol(r, :route_type))
        (m === nothing || !(m in wanted)) && continue
        id = _gcol(r, :route_id)
        push!(lines, (id, _gcol(r, :route_short_name), _gcol(r, :route_long_name), m, _gcol(r, :route_color)))
        linemode[id] = m
    end

    active = service_date === nothing ? nothing : _active_services(table, service_date)
    trip_line = Dict{String,String}()
    trip_order = String[]
    for r in req("trips.txt")
        rid = _gcol(r, :route_id)
        haskey(linemode, rid) || continue
        active === nothing || _gcol(r, :service_id) in active || continue
        tid = _gcol(r, :trip_id)
        trip_line[tid] = rid
        push!(trip_order, tid)
    end

    stimes = Dict{String,Vector{Tuple{Int,String,Float64,Float64}}}()
    for r in req("stop_times.txt")
        tid = _gcol(r, :trip_id)
        haskey(trip_line, tid) || continue
        push!(get!(Vector{Tuple{Int,String,Float64,Float64}}, stimes, tid),
              (parse(Int, _gcol(r, :stop_sequence)), _gcol(r, :stop_id),
               parse_gtfs_time(get(r, :arrival_time, missing)), parse_gtfs_time(get(r, :departure_time, missing))))
    end

    stop_mode = Dict{String,Symbol}()
    for tid in trip_order, st in get(stimes, tid, ())
        get!(stop_mode, st[2], transit_network_mode(linemode[trip_line[tid]]))
    end

    sched = TransitSchedule(; service_date)
    cands = Dict{Symbol,Vector{Int32}}()
    stopxy = Dict{String,Tuple{Float64,Float64}}()
    for r in req("stops.txt")
        sid = _gcol(r, :stop_id)
        haskey(stop_mode, sid) || continue
        x, y = proj(parse(Float64, _gcol(r, :stop_lon)), parse(Float64, _gcol(r, :stop_lat)))
        nm = stop_mode[sid]
        mask = modemask(nm)
        c = get!(cands, nm) do
            Int32[n for n in Int32(1):Int32(num_nodes(net)) if _has_in(net, n, mask) && _has_out(net, n, mask)]
        end
        isempty(c) && throw(ArgumentError("read_gtfs: network has no $nm links for stop $(repr(sid))"))
        node = _snap_node(net, c, x, y)
        add_stop!(sched, sid, x, y; title = _gcol(r, :stop_name), node, link = _nearest_inlink(net, node, mask, x, y))
        stopxy[sid] = (x, y)
    end

    router = _TransitRouter(net)
    segcache = Dict{Tuple{Int32,Int32,UInt16},Union{Nothing,Vector{Int32}}}()
    pattern_key = Dict{Tuple{String,Vector{Int32},Vector{Float64},Vector{Float64}},Int}()
    patterns = Tuple{String,Vector{Int32},Vector{Float64},Vector{Float64},Vector{Departure}}[]
    for tid in trip_order
        sts = sort!(get(stimes, tid, Tuple{Int,String,Float64,Float64}[]); by = first)
        length(sts) >= 2 || continue
        stops = Int32[stop_id(sched, s[2]) for s in sts]
        arr, dep = [s[3] for s in sts], [s[4] for s in sts]
        _fill_times!(arr, dep, [sched.stops[i].x for i in stops], [sched.stops[i].y for i in stops])
        t0 = dep[1]
        key = (trip_line[tid], stops, arr .- t0, dep .- t0)
        k = get!(pattern_key, key) do
            push!(patterns, (key..., Departure[]))
            length(patterns)
        end
        push!(patterns[k][5], Departure(t0, tid, tid))
    end

    used = Set(first(p) for p in patterns)
    for (id, short, long, m, color) in lines
        id in used && add_line!(sched, id; mode = m, short_name = short, long_name = long, color)
    end
    linkcache = Dict{Tuple{String,Vector{Int32}},Union{Nothing,Tuple{Vector{Int32},Vector{Int32}}}}()
    nroute = Dict{String,Int}()
    skipped = 0
    for (rid, stops, arr, dep, deps) in patterns
        mask = modemask(transit_network_mode(linemode[rid]))
        lr = get!(linkcache, (rid, stops)) do
            _pattern_links(net, sched, router, segcache, stops, mask)
        end
        if lr === nothing
            skipped += length(deps)
            continue
        end
        n = nroute[rid] = get(nroute, rid, 0) + 1
        add_route!(sched, rid, "$(rid)_$(n)"; stops, links = lr[1], stop_index = lr[2],
                   arrival_offsets = arr, departure_offsets = dep, departures = deps)
    end
    skipped > 0 && @warn "read_gtfs: skipped $skipped trips whose stops are not connected on the network"
    return sched
end

function _pattern_links(net, sched, router, segcache, stops, mask)
    nodes = [sched.stops[s].node for s in stops]
    segs = Vector{Vector{Int32}}(undef, length(stops) - 1)
    for k in 1:length(stops)-1
        seg = get!(segcache, (nodes[k], nodes[k+1], mask)) do
            _node_path(router, net, nodes[k], nodes[k+1], mask)
        end
        seg === nothing && return nothing
        segs[k] = seg
    end
    firstseg = findfirst(!isempty, segs)
    s1 = sched.stops[stops[1]]
    # Start on a link into the first stop that does not reverse the first link driven.
    l0 = s1.link
    if firstseg !== nothing
        back = net.links[segs[firstseg][1]].to
        ins = sort([l for l in net.in_links[s1.node] if net.links[l].modes & mask != 0])
        alt = findfirst(l -> net.links[l].from != back, ins)
        alt === nothing || net.links[l0].from != back || (l0 = ins[alt])
    end
    links = Int32[l0]
    idx = Int32[1]
    for seg in segs
        append!(links, seg)
        push!(idx, length(links))
    end
    return links, idx
end

"""
    TransitAgent

Planned: transit vehicles as agents with a passenger capacity
(`VehicleType.capacity`); boarding and alighting at stops, denied boarding
when full. New events (e.g. `TransitDriverStarts`, `VehicleArrivesAtFacility`,
`VehicleDepartsAtFacility`) subtype [`Event`](@ref).
"""
function TransitAgent end
