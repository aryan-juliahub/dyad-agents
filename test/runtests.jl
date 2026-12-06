using DyadAgents
using DyadAgents: parse_matsim_time
using Graphs
using StableRNGs
using Test

# Core files run first in dependency order; any other test_*.jl runs after, sorted by name.
const CORE_TESTS = ["test_network.jl", "test_population.jl", "test_events.jl", "test_qsim.jl"]

@testset "DyadAgents" begin
    for f in CORE_TESTS
        include(f)
    end
    for f in sort(filter(f -> startswith(f, "test_") && endswith(f, ".jl") && f ∉ CORE_TESTS,
                         readdir(@__DIR__)))
        include(f)
    end
end
