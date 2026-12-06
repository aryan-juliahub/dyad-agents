# Loaders for the Lisbon scenario. Usage, from the repository root:
#   using DyadAgents, Dates
#   include("scenarios/lisbon/lisbon.jl")
#   net = load_lisbon_network()
#   pt = load_lisbon_transit(; net, service_date = Date(2026, 12, 9))
#   fac = load_lisbon_facilities(net)
using DyadAgents
using Dates: Date

const LISBON_DIR = @__DIR__

"""
    load_lisbon_network() -> Network

Road network (OSM drive network, `car truck bus taxi freight emergency`,
plus `walk` off motorways and trunks), the Metro as a `rail`-only
subnetwork, and `walk` links joining each station to the nearest road node.
"""
load_lisbon_network() = read_network_csv(joinpath(LISBON_DIR, "network"); name = "lisbon", crs = "EPSG:3763")

"""
    load_lisbon_transit(; net, service_date, gtfs_dir = scenarios/lisbon/gtfs,
                        feeds = ("metro", "carris"), modes = (:rail, :bus, :tram))

One [`TransitSchedule`](@ref) per feed, as a `NamedTuple` keyed by feed
name, filtered to `service_date`. Run `fetch_gtfs.jl` first; feeds missing
from `gtfs_dir` raise an error naming the script.
"""
function load_lisbon_transit(; net::Network, service_date::Date, gtfs_dir = joinpath(LISBON_DIR, "gtfs"),
                             feeds = ("metro", "carris"), modes = (:rail, :bus, :tram))
    scheds = map(feeds) do f
        path = joinpath(gtfs_dir, f, "gtfs.zip")
        isfile(path) || error("missing $path; run `julia $(joinpath(LISBON_DIR, "fetch_gtfs.jl")) $f`")
        read_gtfs(path; net, service_date, modes)
    end
    return NamedTuple{Tuple(Symbol.(feeds))}(scheds)
end

function _lisbon_table(net::Network, parts...)
    rows = DyadAgents.CSV.File(joinpath(LISBON_DIR, parts...); stringtype = String,
                               types = Dict(:link => String, :entry_link => String, :exit_link => String), validate = false)
    return map(rows) do r
        nt = NamedTuple(r)
        haskey(nt, :link) ? merge(nt, (link = link_id(net, nt.link),)) : nt
    end
end

"""
    load_lisbon_facilities(net) -> NamedTuple

Point tables as vectors of `NamedTuple` rows, with `link` converted to the
internal link id of `net`: `waste_facilities`, `bins` (CML recycling
points), `hospitals`, `fire_stations`. `gateways` keeps external link ids in
`entry_link` / `exit_link`.
"""
load_lisbon_facilities(net::Network) = (
    waste_facilities = _lisbon_table(net, "waste", "facilities.csv"),
    bins = _lisbon_table(net, "waste", "bins.csv"),
    hospitals = _lisbon_table(net, "services", "hospitals.csv"),
    fire_stations = _lisbon_table(net, "services", "fire_stations.csv"),
    gateways = _lisbon_table(net, "network", "gateways.csv"),
)
