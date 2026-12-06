# Contributing to DyadAgents.jl

## Running the tests

```sh
julia --project=. -e 'using Pkg; Pkg.test()'
```

CI runs the same on Julia 1.10 and the latest 1.x. The engine needs only
the General registry; ModelingToolkit, OrdinaryDiffEq and
SymbolicIndexingInterface are weak dependencies used by
`ext/DyadAgentsMTKExt.jl` alone, and the test suite does not load them.

## Module map (`src/`)

| File | Holds | Status |
|---|---|---|
| `xml.jl` | `foreach_xml` streaming tokenizer, `parse_matsim_time` | done |
| `network.jl` | `Network`, `Node`, `Link`, `MODES`, `add_node!`, `add_link!`, `outlinks`, `inlinks`, `link_between`, `storage_capacity`, CSV I/O, `read_matsim_network` | done |
| `population.jl` | `Activity`, `Leg`, `Plan`, `Person`, `Vehicle`, `VehicleType`, `Population`, `validate_plan`, `sample_population`, JSON I/O, `read_matsim_plans` | done |
| `events.jl` | `Event` and core events, `EventBus`, `subscribe!`, `emit!`, `handle!`, `reset!`, `EventLog`, `write_events_csv`, `LinkVolumeCounter`, `TripCounter` | done |
| `qsim.jl` | `SimConfig`, `QSim`, `run!`, `step!`, link queues, teleporting | basic, M0 |
| `routing.jl` | `TravelTimes`, `shortest_path`, `route!` | stub (M1) |
| `transit.jl` | `TransitSchedule`, `read_gtfs`, transit agents | stub (M2) |
| `waste.jl` | `Bin`, `Truck`, `dispatch!` | stub (M2) |
| `services.jl` | `FreightTour`, `TaxiFleet`, `EmergencyService` | stub (M2) |
| `replanning.jl` | `score`, `iterate!` | stub (M2) |
| `output.jl` | `kpis`, `PositionSampler` | stub (M1/M4) |
| `coupling.jl` | `couple!` generic function (methods in the extension) | stub (M3) |
| `toy.jl` | `bottleneck_network`, `chain_network`, `pigou_network`, `grid_network`, `add_trips!` | done |

Each file carries its own `export` lines, so parallel work rarely touches
`src/DyadAgents.jl`. When you implement a stub, replace the `function X end`
declaration and add the exports at the top of that file.

## Conventions

- **Units:** SI throughout: metres, seconds, m/s. Link capacity is PCE per
  hour (`capacity_vph`), the one non-SI unit, kept because every source
  quotes it that way.
- **Time:** `Float64` seconds since midnight of the simulated day; values
  past 86400 are fine. Undefined times are `NaN`.
- **Ids:** every object has an internal `Int32` id equal to its index in
  its owning vector (`net.links[id]`, `pop.persons[id]`), and an external
  `name::String` that files use. Look names up with `link_id`, `node_id`,
  `person_id`, `vehicle_id`. Events and routes carry internal ids.
- **Routes** include the departure link first and the arrival link last
  (see `Leg` and `docs/formats.md`).
- **Determinism:** never call `rand()` without an RNG. Functions that need
  randomness take an `rng::AbstractRNG` (tests use `StableRNG`). The same
  inputs and seed must give an identical event stream; there is a test
  for it.
- **No globals:** no mutable module-level state. Configuration goes in
  structs (`SimConfig`) passed explicitly.
- **Events:** new subsystems report through new `Event` subtypes
  (first field `time::Float64`) and define `event_type`. They observe the
  simulation by subscribing handlers to `sim.bus`. Built-in handlers must
  ignore events they don't know (the `handle!` fallback does this).
- **Comments:** only where the code can't say it; at most three lines,
  stating the invariant. Bug history and issue numbers go in commit
  messages.
- **Commits:** Conventional Commits (`feat(qsim): …`, `fix(network): …`),
  bodies wrapped at 72 columns.
- **Tests:** deterministic, analytical where possible (queueing formulas,
  conservation). Mutation-check the key assertion of a new test: break
  the code on purpose, see the test fail, then revert.
