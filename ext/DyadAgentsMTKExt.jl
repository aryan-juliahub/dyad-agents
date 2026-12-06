"""
    DyadAgentsMTKExt

Co-simulation of DyadAgents with a Dyad / ModelingToolkit model.
Stub until milestone M3: it will add a method to [`DyadAgents.couple!`](@ref)
that steps a `QSim` and an `OrdinaryDiffEq` integrator in lock-step,
exchanging values every Δt through `SymbolicIndexingInterface.getu` and
`setp` accessors built once before the loop. Inputs into the model must be
unbound parameters (bound parameters cannot be set).
"""
module DyadAgentsMTKExt

using DyadAgents
using ModelingToolkit
using OrdinaryDiffEq
using SymbolicIndexingInterface

end
