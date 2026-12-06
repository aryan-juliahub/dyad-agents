@testset "network construction" begin
    net = Network(; name = "t", crs = "EPSG:3763")
    a = add_node!(net, "a", 0, 0; lon = -9.14, lat = 38.72)
    b = add_node!(net, "b", 300, 400)
    c = add_node!(net, "c", 300, 0)
    ab = add_link!(net, "ab", "a", "b"; length_m = 500, freespeed_mps = 10, capacity_vph = 1800, lanes = 2)
    ab2 = add_link!(net, "ab2", a, b; length_m = 600, freespeed_mps = 10, capacity_vph = 900, modes = (:car, :bus))
    bc = add_link!(net, "bc", b, c; length_m = 400, freespeed_mps = 8, capacity_vph = 900, modes = [:walk])
    @test num_nodes(net) == 3 && num_links(net) == 3
    @test Graphs.ne(net.graph) == 2
    @test outlinks(net, "a") == [ab, ab2]
    @test inlinks(net, b) == [ab, ab2]
    @test link_between(net, "a", "b") == ab
    @test links_between(net, a, b) == [ab, ab2]
    @test link_between(net, "b", "a") === nothing
    @test link_id(net, "bc") == bc
    @test storage_capacity(net.links[ab]) ≈ 500 * 2 / 7.5
    @test freeflow_time(net.links[bc]) ≈ 50
    @test hasmode(net.links[ab2], :bus) && !hasmode(net.links[ab], :bus)
    @test modes(net.links[bc]) == [:walk]
    @test_throws ArgumentError add_node!(net, "a", 1, 1)
    @test_throws ArgumentError add_link!(net, "zz", a, b; length_m = 1, freespeed_mps = 1, capacity_vph = 1, modes = (:hovercraft,))
    @test_throws KeyError add_link!(net, "zz", "a", "nope"; length_m = 1, freespeed_mps = 1, capacity_vph = 1)
end

@testset "network CSV roundtrip" begin
    net = grid_network(3, 2; capacity_vph = 1200)
    add_link!(net, "busway", "1_1", "3_2"; length_m = 450.5, freespeed_mps = 7.5, capacity_vph = 600,
              lanes = 0.5, modes = (:bus, :tram))
    dir = mktempdir()
    write_network_csv(dir, net)
    net2 = read_network_csv(dir)
    @test num_nodes(net2) == num_nodes(net) && num_links(net2) == num_links(net)
    for (n1, n2) in zip(net.nodes, net2.nodes)
        @test (n1.id, n1.name, n1.x, n1.y) == (n2.id, n2.name, n2.x, n2.y)
        @test isnan(n2.lon) && isnan(n2.lat)
    end
    @test net.links == net2.links
    @test collect(Graphs.edges(net.graph)) == collect(Graphs.edges(net2.graph))
end

@testset "MATSim network.xml import" begin
    net = @test_logs (:warn, r"hovercraft") (:warn, r"skipped 1") read_matsim_network(joinpath(@__DIR__, "fixtures", "matsim_network.xml"))
    @test net.name == "tiny test network"
    @test num_nodes(net) == 3 && num_links(net) == 3
    @test net.nodes[3].x == 500.0 && net.nodes[3].y == 866.0
    l12 = net.links[link_id(net, "1_2")]
    @test l12.capacity_vph ≈ 3600.0
    @test l12.lanes == 2.0 && l12.freespeed_mps == 13.89
    @test modes(l12) == [:car, :pt]
    @test modes(net.links[link_id(net, "3_1")]) == [:rail]
    @test net.links[link_id(net, "2_3")].capacity_vph ≈ 600.0
    @test parse_matsim_time("07:30:15") == 27015.0
    @test parse_matsim_time("25:00") == 90000.0
    @test isnan(parse_matsim_time("undefined"))
end
