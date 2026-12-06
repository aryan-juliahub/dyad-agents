export couple!

"""
    couple!(abm, integ; exchange = 300.0, inputs, outputs, until)

Planned co-simulation loop between an agent simulation `abm` (a [`QSim`](@ref)
or a scenario wrapping one) and an ODE integrator `integ` built from a
Dyad / ModelingToolkit model. Implemented by the `DyadAgentsMTKExt` package
extension, which loads when ModelingToolkit, OrdinaryDiffEq and
SymbolicIndexingInterface are all loaded.

Every `exchange` seconds of simulated time:

1. read physics from `integ` with prebuilt `getu` accessors (`outputs`:
   a vector of `symbol => (abm, value) -> nothing` callbacks, e.g. bus voltage,
   ambient temperature, plant bunker level);
2. `step!(abm, exchange)`;
3. write agent aggregates into unbound parameters with prebuilt `setp`
   accessors (`inputs`: a vector of `symbol => abm -> value`, e.g. people
   present per parish, waste delivered, EV charging load);
4. `OrdinaryDiffEq.step!(integ, exchange, true)`.

No method exists yet; the extension is a stub until milestone M3.
"""
function couple! end
