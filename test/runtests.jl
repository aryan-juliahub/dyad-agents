using DyadAgents
using DyadAgents: parse_matsim_time
using Graphs
using StableRNGs
using Test

@testset "DyadAgents" begin
    include("test_network.jl")
    include("test_population.jl")
    include("test_events.jl")
    include("test_qsim.jl")
    include("test_routing.jl")
    include("test_transit_schedule.jl")
    include("test_synthpop.jl")
end
