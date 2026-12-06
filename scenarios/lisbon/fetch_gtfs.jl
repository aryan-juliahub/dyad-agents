# Download the Metro de Lisboa and Carris GTFS feeds into scenarios/lisbon/gtfs/.
# The feeds carry no open licence, so they stay local (gtfs/ is gitignored).
# Usage: julia scenarios/lisbon/fetch_gtfs.jl [metro] [carris]
using Downloads

const FEEDS = Dict(
    "metro" => "https://www.metrolisboa.pt/google_transit/googleTransit.zip",
    "carris" => "https://gateway.carris.pt/gateway/gtfs/api/v2.8/GTFS",
)

function fetch_gtfs(names = sort(collect(keys(FEEDS))); dir = joinpath(@__DIR__, "gtfs"))
    for name in names
        url = FEEDS[name]
        out = joinpath(dir, name, "gtfs.zip")
        mkpath(dirname(out))
        tmp = out * ".part"
        @info "downloading $name GTFS" url
        Downloads.download(url, tmp)
        open(tmp) do io
            read(io, 2) == b"PK" || error("$name: response from $url is not a zip file")
        end
        mv(tmp, out; force = true)
        @info "saved" out bytes = filesize(out)
    end
end

abspath(PROGRAM_FILE) == @__FILE__ && fetch_gtfs(isempty(ARGS) ? sort(collect(keys(FEEDS))) : ARGS)
