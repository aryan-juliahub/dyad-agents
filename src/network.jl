export Node, Link, Network, MODES, DEFAULT_CELL_SIZE
export add_node!, add_link!, node_id, link_id, outlinks, inlinks, link_between, links_between
export num_nodes, num_links, freeflow_time, storage_capacity, hasmode, modes, modemask
export read_network_csv, write_network_csv, read_matsim_network

"""
Modes a link can allow. A link stores its modes as a `UInt16` bitmask where
bit `i` (1-based) stands for `MODES[i]`; use [`modemask`](@ref),
[`hasmode`](@ref) and [`modes`](@ref) rather than the bits.
"""
const MODES = (:car, :truck, :bus, :tram, :rail, :pt, :walk, :bike, :taxi, :freight, :emergency)

"Space one vehicle occupies in a jam, in metres (MATSim default)."
const DEFAULT_CELL_SIZE = 7.5

"""
    modemask(modes) -> UInt16

Bitmask for an iterable of mode `Symbol`s (or one `Symbol`). Throws for a mode
not in [`MODES`](@ref).
"""
function modemask(ms)
    mask = UInt16(0)
    for m in ms
        i = findfirst(==(Symbol(m)), MODES)
        i === nothing && throw(ArgumentError("unknown mode $(repr(m)); known modes: $(MODES)"))
        mask |= UInt16(1) << (i - 1)
    end
    return mask
end
modemask(m::Symbol) = modemask((m,))
modemask(m::UInt16) = m

"""
    Node(id, name, x, y, lon, lat)

A network node. `id` is the 1-based index in `network.nodes`; `name` is the
external id (string, as in input files). `x`, `y` are metres in the
scenario's projected CRS; `lon`, `lat` are WGS84 degrees or `NaN` if unknown.
"""
struct Node
    id::Int32
    name::String
    x::Float64
    y::Float64
    lon::Float64
    lat::Float64
end

"""
    Link(id, name, from, to, length_m, freespeed_mps, lanes, capacity_vph, modes)

A directed link from node `from` to node `to` (node ids). `id` is the 1-based
index in `network.links`; `name` is the external id.

- `length_m`: length in metres
- `freespeed_mps`: free-flow speed in m/s
- `lanes`: number of lanes (may be fractional, as in MATSim `permlanes`)
- `capacity_vph`: outflow capacity in vehicles (PCE) per hour, full population
- `modes`: allowed modes as a bitmask over [`MODES`](@ref)

Storage capacity is derived, see [`storage_capacity`](@ref).
"""
struct Link
    id::Int32
    name::String
    from::Int32
    to::Int32
    length_m::Float64
    freespeed_mps::Float64
    lanes::Float64
    capacity_vph::Float64
    modes::UInt16
end

"Free-flow travel time of `link` in seconds."
freeflow_time(l::Link) = l.length_m / l.freespeed_mps

"""
    storage_capacity(link; cell_size = DEFAULT_CELL_SIZE) -> Float64

Number of vehicles (PCE) the link holds when jammed: `length_m * lanes / cell_size`.
The simulator applies its storage capacity factor and a floor on top of this.
"""
storage_capacity(l::Link; cell_size::Real = DEFAULT_CELL_SIZE) = l.length_m * l.lanes / cell_size

"`true` if `link` allows `mode`."
hasmode(l::Link, m::Symbol) = (l.modes & modemask(m)) != 0

"Allowed modes of `link` as a vector of symbols, in [`MODES`](@ref) order."
modes(l::Link) = Symbol[MODES[i] for i in eachindex(MODES) if (l.modes >> (i - 1)) & 1 == 1]

"""
    Network(; name = "", crs = "")

A directed road / rail network. Fields:

- `nodes::Vector{Node}`, `links::Vector{Link}`: indexed by internal id
- `node_index`, `link_index`: external name → internal id
- `graph::SimpleDiGraph{Int32}`: one vertex per node, one edge per connected
  node pair (parallel links share an edge)
- `edge_links`: `(from, to)` node pair → link ids on that edge, in insertion order
- `out_links`, `in_links`: per node, link ids leaving / entering it
- `crs`: free-form CRS label of `x`, `y` (e.g. `"EPSG:3763"`)

Build with [`add_node!`](@ref) and [`add_link!`](@ref), or read with
[`read_network_csv`](@ref) / [`read_matsim_network`](@ref).
"""
struct Network
    name::String
    crs::String
    nodes::Vector{Node}
    links::Vector{Link}
    node_index::Dict{String,Int32}
    link_index::Dict{String,Int32}
    graph::SimpleDiGraph{Int32}
    edge_links::Dict{Tuple{Int32,Int32},Vector{Int32}}
    out_links::Vector{Vector{Int32}}
    in_links::Vector{Vector{Int32}}
end

Network(; name::AbstractString = "", crs::AbstractString = "") = Network(
    String(name), String(crs), Node[], Link[], Dict{String,Int32}(), Dict{String,Int32}(),
    SimpleDiGraph{Int32}(), Dict{Tuple{Int32,Int32},Vector{Int32}}(), Vector{Int32}[], Vector{Int32}[],
)

num_nodes(net::Network) = length(net.nodes)
num_links(net::Network) = length(net.links)

function Base.show(io::IO, net::Network)
    print(io, "Network(", isempty(net.name) ? "" : repr(net.name) * ", ",
          num_nodes(net), " nodes, ", num_links(net), " links)")
end

"Internal id of the node with external name `name`."
node_id(net::Network, name::AbstractString) = get(() -> throw(KeyError(name)), net.node_index, name)
node_id(net::Network, id::Integer) = (1 <= id <= num_nodes(net) || throw(BoundsError(net.nodes, id)); Int32(id))

"Internal id of the link with external name `name`."
link_id(net::Network, name::AbstractString) = get(() -> throw(KeyError(name)), net.link_index, name)
link_id(net::Network, id::Integer) = (1 <= id <= num_links(net) || throw(BoundsError(net.links, id)); Int32(id))

"""
    add_node!(net, name, x, y; lon = NaN, lat = NaN) -> Int32

Append a node and return its internal id. `name` must be unique.
"""
function add_node!(net::Network, name::AbstractString, x::Real, y::Real; lon::Real = NaN, lat::Real = NaN)
    haskey(net.node_index, name) && throw(ArgumentError("duplicate node id $(repr(name))"))
    id = Int32(num_nodes(net) + 1)
    push!(net.nodes, Node(id, String(name), x, y, lon, lat))
    net.node_index[String(name)] = id
    add_vertex!(net.graph)
    push!(net.out_links, Int32[])
    push!(net.in_links, Int32[])
    return id
end

"""
    add_link!(net, name, from, to; length_m, freespeed_mps, capacity_vph,
              lanes = 1, modes = (:car,)) -> Int32

Append a directed link between nodes `from` and `to` (internal ids or
external names) and return its internal id. `name` must be unique; parallel
links between the same nodes are allowed.
"""
function add_link!(net::Network, name::AbstractString, from, to;
                   length_m::Real, freespeed_mps::Real, capacity_vph::Real,
                   lanes::Real = 1, modes = (:car,))
    haskey(net.link_index, name) && throw(ArgumentError("duplicate link id $(repr(name))"))
    f = node_id(net, from)
    t = node_id(net, to)
    length_m > 0 || throw(ArgumentError("link $(repr(name)): length_m must be > 0"))
    freespeed_mps > 0 || throw(ArgumentError("link $(repr(name)): freespeed_mps must be > 0"))
    capacity_vph > 0 || throw(ArgumentError("link $(repr(name)): capacity_vph must be > 0"))
    lanes > 0 || throw(ArgumentError("link $(repr(name)): lanes must be > 0"))
    id = Int32(num_links(net) + 1)
    push!(net.links, Link(id, String(name), f, t, length_m, freespeed_mps, lanes, capacity_vph, modemask(modes)))
    net.link_index[String(name)] = id
    add_edge!(net.graph, f, t)
    push!(get!(Vector{Int32}, net.edge_links, (f, t)), id)
    push!(net.out_links[f], id)
    push!(net.in_links[t], id)
    return id
end

"Link ids leaving `node` (internal id or name)."
outlinks(net::Network, node) = net.out_links[node_id(net, node)]
"Link ids entering `node` (internal id or name)."
inlinks(net::Network, node) = net.in_links[node_id(net, node)]

"All link ids from node `from` to node `to`, in insertion order (empty if none)."
links_between(net::Network, from, to) = get(net.edge_links, (node_id(net, from), node_id(net, to)), Int32[])

"""
    link_between(net, from, to) -> Union{Int32,Nothing}

The first link from node `from` to node `to`, or `nothing`. See
[`links_between`](@ref) for parallel links.
"""
function link_between(net::Network, from, to)
    ls = links_between(net, from, to)
    return isempty(ls) ? nothing : first(ls)
end

# --- CSV format (docs/formats.md) ------------------------------------------

_csvfloat(v) = v === missing ? NaN : Float64(v)
_csvstr(v) = v === missing ? "" : string(v)

function _parse_modes(s::AbstractString)
    parts = filter(!isempty, strip.(split(s, (';', ',', ' '))))
    return isempty(parts) ? (:car,) : Symbol.(parts)
end

"""
    read_network_csv(dir; name = basename(dir), crs = "") -> Network
    read_network_csv(nodes_path, links_path; name = "", crs = "") -> Network

Read the CSV network format (`nodes.csv`, `links.csv`) described in
`docs/formats.md`. Gzipped files are read transparently; in a folder,
`nodes.csv.gz` / `links.csv.gz` are used when the plain files are absent.
Columns not in the format are ignored.
"""
read_network_csv(dir::AbstractString; name::AbstractString = basename(rstrip(dir, '/')), crs::AbstractString = "") =
    read_network_csv(_csv_or_gz(dir, "nodes.csv"), _csv_or_gz(dir, "links.csv"); name, crs)

function _csv_or_gz(dir, file)
    p = joinpath(dir, file)
    return !isfile(p) && isfile(p * ".gz") ? p * ".gz" : p
end

function read_network_csv(nodes_path::AbstractString, links_path::AbstractString;
                          name::AbstractString = "", crs::AbstractString = "")
    net = Network(; name, crs)
    nodes = CSV.File(nodes_path; types = Dict(:id => String), strict = true)
    hasll = :lon in propertynames(nodes) && :lat in propertynames(nodes)
    for r in nodes
        add_node!(net, r.id, r.x, r.y;
                  lon = hasll ? _csvfloat(r.lon) : NaN, lat = hasll ? _csvfloat(r.lat) : NaN)
    end
    links = CSV.File(links_path; types = Dict(:id => String, :from => String, :to => String, :modes => String),
                     strict = true)
    haslanes = :lanes in propertynames(links)
    hasmodes = :modes in propertynames(links)
    for r in links
        add_link!(net, r.id, r.from, r.to;
                  length_m = r.length_m, freespeed_mps = r.freespeed_mps, capacity_vph = r.capacity_vph,
                  lanes = haslanes && r.lanes !== missing ? r.lanes : 1.0,
                  modes = hasmodes ? _parse_modes(_csvstr(r.modes)) : (:car,))
    end
    return net
end

"""
    write_network_csv(dir, net)

Write `net` as `dir/nodes.csv` and `dir/links.csv` (created if needed).
"""
function write_network_csv(dir::AbstractString, net::Network)
    mkpath(dir)
    ns = net.nodes
    CSV.write(joinpath(dir, "nodes.csv"),
              (id = [n.name for n in ns], x = [n.x for n in ns], y = [n.y for n in ns],
               lon = [n.lon for n in ns], lat = [n.lat for n in ns]))
    ls = net.links
    CSV.write(joinpath(dir, "links.csv"),
              (id = [l.name for l in ls], from = [ns[l.from].name for l in ls], to = [ns[l.to].name for l in ls],
               length_m = [l.length_m for l in ls], freespeed_mps = [l.freespeed_mps for l in ls],
               lanes = [l.lanes for l in ls], capacity_vph = [l.capacity_vph for l in ls],
               modes = [join(modes(l), ';') for l in ls]))
    return dir
end

# --- MATSim network.xml -----------------------------------------------------

const _MATSIM_MODE_ALIASES = Dict("train" => :rail, "subway" => :rail, "metro" => :rail,
                                  "bicycle" => :bike, "ride" => :car)

function _matsim_modes(s::AbstractString, unknown::Set{String})
    out = Symbol[]
    for m in filter(!isempty, strip.(split(s, (',', ' '))))
        sym = get(_MATSIM_MODE_ALIASES, m, Symbol(m))
        sym in MODES ? push!(out, sym) : push!(unknown, m)
    end
    return unique!(out)
end

"""
    read_matsim_network(path; crs = "") -> Network

Import a MATSim `network.xml` (v1/v2, uncompressed). Reads `<node id x y>`
and `<link id from to length freespeed capacity permlanes modes>`;
`capacity` is converted from vehicles per `capperiod` to vehicles per hour.
Mode names outside [`MODES`](@ref) are dropped with a warning (`train`,
`subway`, `metro` map to `:rail`); a link left with no mode is skipped.
Link and node `<attributes>` are ignored.
"""
function read_matsim_network(path::AbstractString; crs::AbstractString = "")
    netname = ""
    capperiod = 3600.0
    nodes = Tuple{String,Float64,Float64}[]
    links = Dict{String,String}[]
    foreach_xml(path) do tag, _
        tag.closing && return
        if tag.name == "network"
            netname = get(tag.attrs, "name", "")
        elseif tag.name == "links"
            capperiod = parse_matsim_time(get(tag.attrs, "capperiod", "01:00:00"))
        elseif tag.name == "node"
            push!(nodes, (tag.attrs["id"], parse(Float64, tag.attrs["x"]), parse(Float64, tag.attrs["y"])))
        elseif tag.name == "link"
            push!(links, tag.attrs)
        end
    end
    net = Network(; name = netname, crs)
    for (id, x, y) in nodes
        add_node!(net, id, x, y)
    end
    unknown = Set{String}()
    skipped = 0
    for a in links
        ms = _matsim_modes(get(a, "modes", "car"), unknown)
        if isempty(ms)
            skipped += 1
            continue
        end
        add_link!(net, a["id"], a["from"], a["to"];
                  length_m = max(parse(Float64, a["length"]), 1e-3),
                  freespeed_mps = parse(Float64, a["freespeed"]),
                  capacity_vph = parse(Float64, a["capacity"]) * 3600 / capperiod,
                  lanes = parse(Float64, get(a, "permlanes", "1")),
                  modes = ms)
    end
    isempty(unknown) || @warn "read_matsim_network: dropped unknown modes $(sort!(collect(unknown)))"
    skipped > 0 && @warn "read_matsim_network: skipped $skipped links with no supported mode"
    return net
end
