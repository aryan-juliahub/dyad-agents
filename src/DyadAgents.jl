"""
    DyadAgents

MATSim-style agent-based city simulation: a queue-based traffic simulator
(`QSim`), daily activity plans, transit, waste collection, freight and
services, and co-evolutionary replanning. Designed to co-simulate with a
Dyad / ModelingToolkit city model through the `DyadAgentsMTKExt` extension.

Conventions (see `CONTRIBUTING.md`): SI units, times in seconds since
midnight, internal ids are 1-based `Int32` indices into the owning vector,
external ids are strings, and all randomness comes from an RNG passed in.
"""
module DyadAgents

using Random
using Dates: Date, Dates, dayofweek
using StableRNGs: StableRNG
using DataStructures: BinaryMinHeap, Deque
using Graphs: Graphs, SimpleDiGraph, add_edge!, add_vertex!, nv, ne
import CSV
import CodecZlib
import JSON
import ZipFile

include("xml.jl")
include("network.jl")
include("population.jl")
include("events.jl")
include("routing.jl")
include("qsim.jl")
include("controllers.jl")
include("synthpop.jl")
include("transit.jl")
include("transit_sim.jl")
include("waste.jl")
include("services.jl")
include("scoring.jl")
include("replanning.jl")
include("output.jl")
include("toy.jl")
include("coupling.jl")

end
