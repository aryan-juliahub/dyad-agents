using Dates: Date

const GTFS_MINI = joinpath(@__DIR__, "fixtures", "gtfs_mini")

# Coordinates are an exact affine image of lon/lat, matching the fixture:
# x = (lon + 9.2) * 1e5, y = (lat - 38.7) * 1e5.
function gtfs_test_network()
    net = Network(; name = "gtfs-test")
    for (name, x, y) in (("n1", 0, 0), ("n2", 200, 0), ("n3", 400, 0), ("n4", 600, 0), ("n5", 200, 200),
                         ("n6", 500, 950), ("r1", 0, 1000), ("r2", 500, 1000), ("r3", 1000, 1000))
        add_node!(net, name, x, y; lon = x / 1e5 - 9.2, lat = y / 1e5 + 38.7)
    end
    function both!(a, b, modes, v)
        L = hypot(net.nodes[node_id(net, a)].x - net.nodes[node_id(net, b)].x,
                  net.nodes[node_id(net, a)].y - net.nodes[node_id(net, b)].y)
        add_link!(net, "$a>$b", a, b; length_m = L, freespeed_mps = v, capacity_vph = 1000, modes)
        add_link!(net, "$b>$a", b, a; length_m = L, freespeed_mps = v, capacity_vph = 1000, modes)
    end
    both!("n1", "n2", (:car, :bus), 10)
    both!("n2", "n3", (:car, :bus), 10)
    both!("n3", "n4", (:car, :bus), 10)
    both!("n2", "n5", (:car,), 10)
    both!("n4", "n6", (:car, :bus), 10)
    both!("r1", "r2", (:rail,), 20)
    both!("r2", "r3", (:rail,), 20)
    return net
end

route_of(s, stops) = only(r for r in s.routes if [s.stops[i].name for i in r.stops] == stops)
linknames(net, r) = [net.links[l].name for l in r.links]

@testset "transit schedule" begin
    @testset "parse_gtfs_time" begin
        @test parse_gtfs_time("07:02:30") == 7 * 3600 + 2 * 60 + 30
        @test parse_gtfs_time("24:10:00") == 86400 + 600
        @test parse_gtfs_time("5:00:00") == 18000
        @test isnan(parse_gtfs_time(""))
        @test isnan(parse_gtfs_time(missing))
    end

    net = gtfs_test_network()
    L(name) = link_id(net, name)

    @testset "weekday" begin
        s = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 9))  # Wednesday
        @test s.service_date == Date(2026, 12, 9)
        @test (num_stops(s), num_lines(s), num_routes(s), num_departures(s)) == (6, 2, 4, 5)
        @test [l.name for l in s.lines] == ["R1", "M1"]
        @test s.lines[line_id(s, "R1")].mode == :bus
        @test s.lines[line_id(s, "M1")].mode == :rail
        @test s.lines[line_id(s, "R1")].long_name == "Cais, via Centro"
        @test s.stops[stop_id(s, "S2")].title == "Praça, Central"

        # Bus stops snap to road nodes, rail stops to rail nodes even when a
        # road node (n6) is nearer, as for P2.
        nodename(st) = net.nodes[s.stops[stop_id(s, st)].node].name
        @test [nodename(st) for st in ("S1", "S2", "S3", "P1", "P2", "P3")] == ["n1", "n2", "n4", "r1", "r2", "r3"]
        @test s.stops[stop_id(s, "S1")].link == L("n2>n1")
        @test s.stops[stop_id(s, "S2")].link == L("n1>n2")  # tie with n3>n2 at 12 m; lower id
        @test s.stops[stop_id(s, "S3")].link == L("n3>n4")  # 5 m, n6>n4 is 9.4 m away
        @test s.stops[stop_id(s, "P2")].link == L("r1>r2")
        @test s.stops[stop_id(s, "P1")].x ≈ 0 atol = 1e-6
        @test s.stops[stop_id(s, "P2")].y ≈ 970 atol = 1e-6

        fwd = route_of(s, ["S1", "S2", "S3"])
        @test fwd.mode == :bus
        @test [d.time for d in fwd.departures] == [7 * 3600, 7.5 * 3600]
        @test [d.vehicle for d in fwd.departures] == ["b1", "b2"]
        @test fwd.arrival_offsets == [0, 120, 300]
        @test fwd.departure_offsets == [0, 150, 300]
        @test linknames(net, fwd) == ["n2>n1", "n1>n2", "n2>n3", "n3>n4"]
        @test fwd.stop_index == [1, 2, 4]
        @test [stop_link(fwd, k) for k in 1:3] == [L("n2>n1"), L("n1>n2"), L("n3>n4")]

        # Stop sequence is ordered by stop_sequence, not file order; the start
        # link avoids reversing onto the first link driven.
        rev = route_of(s, ["S3", "S2", "S1"])
        @test only(rev.departures).time == 8 * 3600
        @test linknames(net, rev) == ["n6>n4", "n4>n3", "n3>n2", "n2>n1"]
        @test rev.stop_index == [1, 3, 4]

        m1 = route_of(s, ["P1", "P2", "P3"])
        @test only(m1.departures).time == 23 * 3600 + 50 * 60
        @test m1.arrival_offsets == [0, 600, 1200]  # P2 interpolated halfway by distance
        @test linknames(net, m1) == ["r2>r1", "r1>r2", "r2>r3"]
        @test all(hasmode(net.links[l], :rail) for l in m1.links)

        m2 = route_of(s, ["P3", "P2", "P1"])
        @test only(m2.departures).time == 24 * 3600 + 30 * 60
        @test m2.departure_offsets == [0, 330, 600]
        @test only(m2.departures).time + m2.arrival_offsets[end] == 88800

        for r in s.routes
            @test route_is_contiguous(net, r)
            @test issorted(r.stop_index)
            @test all(net.links[stop_link(r, k)].to == s.stops[r.stops[k]].node for k in eachindex(r.stops))
            @test all(hasmode(net.links[l], transit_network_mode(r.mode)) for l in r.links)
        end
    end

    @testset "calendar exceptions" begin
        # Tue 2026-12-08: weekday service removed, weekend service added.
        hol = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 8))
        @test sort([d.trip for r in hol.routes for d in r.departures]) == ["b4", "m3"]
        @test num_stops(hol) == 5
        b4 = route_of(hol, ["S2", "S1"])
        @test linknames(net, b4) == ["n3>n2", "n2>n1"]

        tue = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 15))
        @test sort([d.trip for r in tue.routes for d in r.departures]) == ["b1", "b2", "b3", "m1", "m2"]
        sat = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 12))
        @test sort([d.trip for r in sat.routes for d in r.departures]) == ["b4", "m3"]
        @test num_departures(read_gtfs(GTFS_MINI; net, service_date = Date(2027, 1, 6))) == 0
    end

    @testset "all trips, mode filter, zip" begin
        s = read_gtfs(GTFS_MINI; net)
        @test s.service_date === nothing
        @test (num_routes(s), num_departures(s)) == (5, 7)
        # m1 and m3 share stops and run times, so they are one route.
        @test [d.trip for d in route_of(s, ["P1", "P2", "P3"]).departures] == ["m3", "m1"]

        rail = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 9), modes = (:rail,))
        @test [l.name for l in rail.lines] == ["M1"]
        @test num_stops(rail) == 3

        dir = mktempdir()
        zpath = joinpath(dir, "gtfs.zip")
        w = DyadAgents.ZipFile.Writer(zpath)
        for f in readdir(GTFS_MINI)
            io = DyadAgents.ZipFile.addfile(w, "feed/" * f; method = DyadAgents.ZipFile.Deflate)
            write(io, read(joinpath(GTFS_MINI, f)))
        end
        close(w)
        z = read_gtfs(zpath; net, service_date = Date(2026, 12, 9))
        d = read_gtfs(GTFS_MINI; net, service_date = Date(2026, 12, 9))
        @test [(r.name, r.links, r.stop_index, r.arrival_offsets, r.departures) for r in z.routes] ==
              [(r.name, r.links, r.stop_index, r.arrival_offsets, r.departures) for r in d.routes]
    end

    @testset "hand-built schedule" begin
        s = TransitSchedule()
        a = add_stop!(s, "a", 0, 0)
        b = add_stop!(s, "b", 400, 0)
        add_line!(s, "X"; mode = :bus)
        add_route!(s, "X", "X1"; stops = [a, b], links = [L("n2>n1"), L("n1>n2"), L("n2>n3")], stop_index = [1, 3],
                   arrival_offsets = [0, 40], departures = [Departure(200, "v2", "t2"), Departure(100, "v1", "t1")])
        r = only(s.routes)
        @test [d.time for d in r.departures] == [100, 200]
        @test route_is_contiguous(net, r)
        @test_throws ArgumentError add_route!(s, "X", "X2"; stops = [a, b], links = [L("n1>n2")],
                                              stop_index = [1, 2], arrival_offsets = [0, 1])
        @test_throws ArgumentError add_stop!(s, "a", 1, 1)
    end
end

const LISBON_NET = joinpath(@__DIR__, "..", "scenarios", "lisbon", "network")

if isfile(joinpath(LISBON_NET, "links.csv.gz"))
    @testset "Lisbon network" begin
        net = read_network_csv(LISBON_NET)
        mode_scc(m) = begin
            ls = [l for l in net.links if hasmode(l, m)]
            ns = sort!(unique!(vcat([l.from for l in ls], [l.to for l in ls])))
            ix = Dict(n => i for (i, n) in enumerate(ns))
            g = SimpleDiGraph(length(ns))
            for l in ls
                add_edge!(g, ix[l.from], ix[l.to])
            end
            length(ls), length(strongly_connected_components(g))
        end
        ncar, scc_car = mode_scc(:car)
        @test ncar > 30_000
        @test scc_car == 1
        nrail, scc_rail = mode_scc(:rail)
        @test nrail == 2 * (17 + 12 + 12 + 11)  # Azul, Amarela, Verde, Vermelha hops, both directions
        @test scc_rail == 1
        @test all(l -> !hasmode(l, :car), (l for l in net.links if hasmode(l, :rail)))

        # Every station is reachable on foot from the road network.
        for n in net.nodes
            startswith(n.name, "metro_") || continue
            @test any(l -> hasmode(net.links[l], :walk), outlinks(net, n.id))
            @test any(l -> hasmode(net.links[l], :walk), inlinks(net, n.id))
        end

        gw = DyadAgents.CSV.File(joinpath(LISBON_NET, "gateways.csv"); types = String)
        @test length(gw) == 6
        for r in gw, col in (:entry_link, :exit_link)
            @test haskey(net.link_index, getproperty(r, col))
            @test hasmode(net.links[link_id(net, getproperty(r, col))], :car)
        end
    end
end
