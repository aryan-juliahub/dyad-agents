function _small_population(net)
    pop = Population()
    add_vehicle_type!(pop, VehicleType(:van; capacity = 2, pce = 1.5, max_speed_mps = 25.0, length_m = 9.0))
    v = add_vehicle!(pop, "van1", :van)
    plan = Plan([Activity(:home, link_id(net, "1_1>2_1"); x = 10.0, y = 0.0, end_time = 7.5 * 3600),
                 Leg(:car; route = [link_id(net, "1_1>2_1"), link_id(net, "2_1>2_2")]),
                 Activity(:work, link_id(net, "2_1>2_2"); max_duration = 8 * 3600),
                 Leg(:walk; travel_time = 600.0),
                 Activity(:home, link_id(net, "1_1>2_1"))]; score = 3.25)
    p = add_person!(pop, "alice"; attributes = Dict{String,Any}("age" => 34, "parish" => "Arroios"), plans = [plan])
    assign_vehicle!(pop, p, :car, v)
    add_person!(pop, "bob"; plans = [Plan([Activity(:home, 1)])])
    return pop
end

@testset "population model" begin
    net = grid_network(2, 2)
    pop = _small_population(net)
    alice = pop.persons[person_id(pop, "alice")]
    @test length(activities(selected_plan(alice))) == 3
    @test length(legs(selected_plan(alice))) == 2
    @test pce(pop.vehicles[alice.vehicles[:car]]) == 1.5
    @test capacity(pop.vehicles[1]) == 2 && max_speed(pop.vehicles[1]) == 25.0
    @test validate_plan(selected_plan(alice), net) === nothing
    bad = Plan([Activity(:home, 2), Leg(:car; route = [2, 3]), Activity(:work, 3)])
    @test_throws ArgumentError validate_plan(bad, net)
    @test_throws ArgumentError validate_plan(Plan([Activity(:home, 1), Activity(:work, 2)]), net)
    @test_throws ArgumentError add_person!(pop, "alice")
    big = Population()
    add_trips!(big, net, 1000; route = ["1_1>2_1"])
    s1 = sample_population(big, 0.1; rng = StableRNG(7))
    s2 = sample_population(big, 0.1; rng = StableRNG(7))
    @test [p.name for p in s1.persons] == [p.name for p in s2.persons]
    @test 60 < num_persons(s1) < 140
    @test all(p -> p.id == s1.person_index[p.name], s1.persons)
end

@testset "population JSON roundtrip" begin
    net = grid_network(2, 2)
    pop = _small_population(net)
    path = joinpath(mktempdir(), "population.json")
    write_population_json(path, pop, net)
    pop2 = read_population_json(path, net)
    @test num_persons(pop2) == 2
    @test pop2.vehicle_types[:van] == pop.vehicle_types[:van]
    @test [v.name for v in pop2.vehicles] == ["van1"]
    a1, a2 = pop.persons[1], pop2.persons[1]
    @test a2.attributes == a1.attributes
    @test a2.vehicles == a1.vehicles
    p1, p2 = selected_plan(a1), selected_plan(a2)
    @test p2.score == p1.score
    @test isequal(activities(p2), activities(p1))
    @test all(((l1, l2),) -> l1.mode == l2.mode && l1.route == l2.route &&
                             isequal(l1.travel_time, l2.travel_time), zip(legs(p1), legs(p2)))
end

@testset "MATSim plans.xml import" begin
    net = @test_logs (:warn,) (:warn,) read_matsim_network(joinpath(@__DIR__, "fixtures", "matsim_network.xml"))
    pop = read_matsim_plans(joinpath(@__DIR__, "fixtures", "matsim_plans.xml"), net)
    @test num_persons(pop) == 2
    alice = pop.persons[person_id(pop, "alice")]
    @test alice.attributes == Dict{String,Any}("age" => 34, "parish" => "Arroios")
    @test length(alice.plans) == 2 && alice.selected == 2
    @test alice.plans[1].score == 12.5
    @test alice.plans[1].elements[2].travel_time == 1200.0
    plan = selected_plan(alice)
    @test plan.elements[1].end_time == 27000.0
    @test plan.elements[2].route == [link_id(net, "1_2"), link_id(net, "2_3")]
    @test plan.elements[3].max_duration == 8 * 3600.0
    @test isempty(plan.elements[4].route)
    @test validate_plan(plan, net) === nothing
    bob = pop.persons[person_id(pop, "bob")]
    @test bob.attributes["age"] == "70"
    @test length(selected_plan(bob).elements) == 1
    @test length(read_matsim_plans(joinpath(@__DIR__, "fixtures", "matsim_plans.xml"), net;
                                   selected_only = true).persons[1].plans) == 1
end
