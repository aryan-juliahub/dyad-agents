# Co-simulation with a physics model

`src/coupling.jl` runs a `QSim` in lock-step with a continuous-time model
(a Dyad / ModelingToolkit city model, or anything else), exchanging values
every `Δt` seconds of simulated time. The engine has no ModelingToolkit
dependency; `ext/DyadAgentsMTKExt.jl` adds `MTKPhysics` when
ModelingToolkit, SciMLBase and SymbolicIndexingInterface are loaded.

```julia
pc = subscribe!(sim.bus, PresenceCounter(pop, zone_of_link, nzones))
rule = ZoneCapacityRule(links_by_zone, l -> 0.5; key = :outage, trigger = v -> v < 9500)
spec = CouplingSpec(
    inputs = [CouplingInput("N_ext", (sim, t0, t1) -> 10 .* mean_presence!(pc, t0, t1))],
    readbacks = [CouplingReadback("v_bus", rule)])
phys = MTKPhysics(sys; inputs = Dict("N_ext" => [sys.a.N_ext, sys.b.N_ext]),
                  readbacks = Dict("v_bus" => [sys.a.v, sys.b.v]), alg = DefaultODEAlgorithm())
cosim = run_cosim!(Cosim(sim, spec; Δt = 300), phys; until = 86400)
cosim_series(cosim.log, "v_bus")
```

## The loop

`run_cosim!(cosim, physics; until)` repeats `exchange!` until the agents
reach `until` (the last exchange is shortened to end there). One exchange
from the agents' time `t0` to `t1 = t0 + Δt`:

| step | call |
|---|---|
| 1. read physics | `vals = physics_read(physics)` |
| 2. apply readbacks | `applier(sim, vals[name], t0)` for each `CouplingReadback` |
| 3. step agents | `step!(sim, Δt)` |
| 4. compute inputs | `getter(sim, t0, t1)` for each `CouplingInput` |
| 5. write | `physics_write!(physics, inputs)` |
| 6. step physics | `physics_step!(physics, Δt)` |

So the physics integrates `[t0, t1)` with the agents' values for that same
interval (averages, if the getters average), and the agents react to the
physics state at `t0`. A readback therefore reaches the agents one
exchange after the physics produced it. The physics clock must start at
the agents' time.

Every exchange appends one row to `cosim.log` (`CosimLog`): `t`, the
readback values, the input values, and the wall time of the agent side
(steps 1–4) and the physics side (5–6). `cosim_series(log, name)` returns
one series; `write_cosim_csv(io, log)` writes all of them, vector values
as `name[i]` columns.

## Physics protocol

Any object with three methods is a physics model:

| method | does |
|---|---|
| `physics_read(p)` | readback values, a `Dict{String}` or `NamedTuple` |
| `physics_write!(p, values::Dict{String})` | set inputs; they hold until the next write |
| `physics_step!(p, Δt)` | advance by `Δt` |

`MockPhysics(update!; inputs, outputs)` is a pure-Julia one for tests:
`physics_step!` calls `update!(outputs, inputs, t, Δt)`, and every call
is recorded in `m.calls`.

`MTKPhysics(sys_or_prob; inputs, readbacks, tspan, alg, abstol, reltol)`
(extension) takes a compiled system (it builds `ODEProblem(sys, [],
tspan)` from the defaults) or a ready `ODEProblem`, initialises the
integrator once and builds one `setp` per input and one `getu` per
readback once. Each value may be one symbolic variable or a vector of
them. After a write it calls `u_modified!(integ, true)`, so the solver
does not reuse derivative information from before the change; a step is
`step!(integ, Δt, true)`, which stops exactly at the next exchange. Inputs
must be parameters without a binding. Pick a stiff solver (`FBDF`) when
inputs can make the model stiff: on `LisbonCoupled` with a feeder fault
the default auto-switching solver took millions of steps per hour. Unknown input names raise a
`KeyError`; a failed integration raises an error.

## Helpers for inputs

| type | measures | per exchange |
|---|---|---|
| `PresenceCounter(pop, zone_of_link, nzones; travellers = :origin)` | persons per zone from `ActivityStart`, `ActivityEnd`, `PersonStuck`, starting from each plan's first activity | `mean_presence!(pc, t0, t1)`: exact time average; `presence(pc)`: now |
| `EventRate(kind, field; zone_of, nzones)` | sum of `e.data[field]` (or count) of `ControllerEvent`s of `kind`, optionally per zone | `rate!(r, t0, t1)`: sum / `(t1 - t0)` |
| `IntervalSampler(f, interval)` | `f(sim, t)` every `interval` s (a ticking controller; `add_controller!`) | `mean_sample!(s, default)`: mean of the samples |

Each restarts its average when read, so read it once per exchange.

`PresenceCounter` puts a person where their current activity is. With
`travellers = :origin` a person on a leg still counts at the activity they
left, so `sum(presence) + outside` is the number of persons with a plan
at every instant; with `:none` they count as `travelling` until they
arrive. `people_accounted(pc)` returns `(zones, outside, travelling,
lost, total)`; `total` is invariant.

## Helpers for readbacks

`ZoneCapacityRule(links_by_zone, factor_of_link; key, trigger)` turns one
value per zone into capacity changes: when `trigger(value)` becomes
`true` for a zone, the capacity factor `key` (`push_capacity_factor!`,
see `qsim.jl`) is pushed on every link of the zone with
`factor_of_link(l)`; when it becomes `false`, it is popped. Unchanged
zones are left alone, so applying the same values again changes nothing,
and other keys on the same link (`:double_parking`) are untouched. Each
change emits `ControllerEvent :<key>_start` / `:<key>_end` with
`(zone,)` and is logged in `rule.changes`. The rule is callable as a
`CouplingReadback` applier.

## Lisbon

`scenarios/lisbon/cosim/` couples a Lisbon weekday with dyad-city's
`LisbonCoupled` model (interface in dyad-city's `docs/coupling.md`). It
has its own environment, because DyadCity needs the Dyad registries and
is not a dependency of DyadAgents:

```sh
julia scenarios/lisbon/fetch_gtfs.jl metro
julia --project=scenarios/lisbon/cosim -e 'using Pkg; Pkg.develop(path = "<dyad-city checkout>"); Pkg.instantiate()'
julia --project=scenarios/lisbon/cosim scenarios/lisbon/cosim/run_cosim.jl
```

| file | holds |
|---|---|
| `adapters.jl` | `parish_of_links`; inputs `presence_input` (`N_ext`), `EVCharging` + `ev_input` (`P_ext`), `waste_input` (`m_ext`); readbacks `OutageResponse` (`v_bus`), `HeatResponse` (`T_amb`), `ValorsulGate` (`valorsul.S`) |
| `setup.jl`, `waste_setup.jl` | the population, congested car routes, fleets and waste collection of the services and waste demos, as functions |
| `run_cosim.jl` | a baseline day and a day with a grid fault; writes `RESULTS.md` |

Adapters:

- **People** (`N_ext`): a `PresenceCounter` over the parish of each link
  (upstream node's `parish` column), time-averaged, × 1 / sample.
  In-commuters count once they are at an activity in the city.
- **Charging** (`P_ext`): a share of the vans and taxis is electric. Each
  kilometre driven adds to a vehicle's energy deficit; while it stands at
  a charger (vans back at the depot, taxis idle) it draws the charger
  power until the deficit is gone, sampled every 60 s at its link's
  parish.
- **Waste** (`m_ext`): `EventRate(:truck_unload, :kg)` from the
  `WasteSystem`'s trucks.
- **Outage** (`v_bus`): below the threshold, a `ZoneCapacityRule` sets
  `:outage` = 0.5 on the parish's road links (traffic lights out) and 0
  on its Metro links (trains stop); routing travel times on its roads are
  multiplied by 3 so fleet dispatch and routing avoid it, and fleet
  vehicles driving through it are rerouted. All undone on recovery.
- **Heat** (`T_amb`): above 30 °C walking is 15 % slower in the running
  day; `heat_modifier` gives a `beta_trav_modifier` penalty for walk and
  bike legs in the hot hours, for the next iteration's scoring.
- **Valorsul** (`valorsul.S`): bunker fill above 95 % closes the plant
  (`gate.open[] = false`, the `WasteSystem`'s `unload_open`); trucks
  arriving are refused and retry; it reopens below 90 %.
