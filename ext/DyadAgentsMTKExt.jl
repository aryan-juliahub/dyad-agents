"""
    DyadAgentsMTKExt

Co-simulation physics backed by a ModelingToolkit (or Dyad) model:
methods for [`DyadAgents.MTKPhysics`](@ref) and the physics protocol
(`physics_read`, `physics_write!`, `physics_step!`) over a SciMLBase
integrator. Inputs must be unbound parameters (bound ones cannot be set).
"""
module DyadAgentsMTKExt

using DyadAgents
import DyadAgents: MTKPhysics, physics_read, physics_write!, physics_step!
using ModelingToolkit: ODEProblem
using SciMLBase: SciMLBase
using SymbolicIndexingInterface: setp, getu

struct MTKPhysicsModel{I,S,G}
    integ::I
    setters::S
    getters::G
end

Base.show(io::IO, m::MTKPhysicsModel) =
    print(io, "MTKPhysics(t = ", m.integ.t, ", inputs = ", collect(keys(m.setters)),
          ", readbacks = ", collect(keys(m.getters)), ")")

"""
    MTKPhysics(sys_or_prob; inputs, readbacks, tspan = (0.0, 86400.0), alg = nothing,
               abstol = 1e-6, reltol = 1e-6, kwargs...)

Build the integrator once from a compiled ModelingToolkit system (an
`ODEProblem` over `tspan` with default values) or from a ready problem,
and the `setp` / `getu` accessors once. `inputs` maps input names to an
unbound parameter or a vector of them; `readbacks` maps readback names to
a variable, observed variable or vector of them. `alg = nothing` uses
SciMLBase's default solver (load OrdinaryDiffEqDefault for it). Extra
keyword arguments go to `SciMLBase.init`.
"""
function MTKPhysics(sys_or_prob; inputs::AbstractDict, readbacks::AbstractDict, tspan = (0.0, 86400.0),
                    alg = nothing, abstol::Real = 1e-6, reltol::Real = 1e-6, kwargs...)
    prob = sys_or_prob isa SciMLBase.AbstractODEProblem ? sys_or_prob : ODEProblem(sys_or_prob, [], tspan)
    opts = (; abstol, reltol, save_everystep = false, kwargs...)
    integ = alg === nothing ? SciMLBase.init(prob; opts...) : SciMLBase.init(prob, alg; opts...)
    setters = Dict{String,Any}(String(k) => setp(integ, v) for (k, v) in inputs)
    getters = Dict{String,Any}(String(k) => getu(integ, v) for (k, v) in readbacks)
    return MTKPhysicsModel(integ, setters, getters)
end

physics_read(m::MTKPhysicsModel) = Dict{String,Any}(k => copy(g(m.integ)) for (k, g) in m.getters)

function physics_write!(m::MTKPhysicsModel, values::AbstractDict)
    for (k, v) in values
        haskey(m.setters, k) || throw(KeyError(k))
        m.setters[k](m.integ, v)
    end
    SciMLBase.u_modified!(m.integ, true)
    return m
end

function physics_step!(m::MTKPhysicsModel, Δt::Real)
    SciMLBase.step!(m.integ, Δt, true)
    rc = m.integ.sol.retcode
    rc == SciMLBase.ReturnCode.Default || SciMLBase.successful_retcode(rc) ||
        error("physics integration failed at t = $(m.integ.t): $rc")
    return m
end

end
