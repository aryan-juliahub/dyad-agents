# Contributing to DyadAgents.jl

## Running the tests

```sh
julia --project=. -e 'using Pkg; Pkg.test()'
```

CI runs the same on Julia 1.10 and the latest 1.x. The engine needs only
the General registry; ModelingToolkit, SciMLBase and
SymbolicIndexingInterface are weak dependencies used by
`ext/DyadAgentsMTKExt.jl` alone, and the test suite does not load them.

## Module map (`src/`)

| File | Holds | Status |
|---|---|---|
| `DyadAgents.jl` | the module: dependencies and the `include` of every file below, in order | done |
| `xml.jl` | `foreach_xml` streaming tokenizer, `parse_matsim_time` | done |
| `network.jl` | `Network`, `Node`, `Link`, `MODES`, `add_node!`, `add_link!`, `outlinks`, `inlinks`, `link_between`, `storage_capacity`, CSV I/O, `read_matsim_network` | done |
| `population.jl` | `Activity`, `Leg`, `Plan`, `Person`, `Vehicle`, `VehicleType`, `Population`, `validate_plan`, `sample_population`, JSON I/O (plain or `.gz`), `read_matsim_plans` | done |
| `events.jl` | `Event` and core events, `EventBus`, `subscribe!`, `emit!`, `handle!`, `reset!`, `EventLog`, `write_events_csv`, `LinkVolumeCounter`, `TripCounter` | done |
| `routing.jl` | `TravelTimes`, `TravelTimeCollector`, `Router`, `shortest_path`, `route!`, `route_plan!`; one-to-all `ETATree`, `eta_to!`, `eta_from!`, `eta` | done |
| `qsim.jl` | `SimConfig`, `QSim`, `run!`, `step!`, link queues, teleporting, departure handlers, link capacity (`link_capacity`, `set_link_capacity!`, `push_capacity_factor!`, `pop_capacity_factor!`) | done |
| `controllers.jl` | dynamic vehicles: `VehicleController`, tasks (`DriveTo`, `Stop`, `Wait`, `Park`, `Retire`), callbacks, `tick_phase`, `poke!`, `reroute!`, vehicle queries incl. `time_left_on_link`; see `docs/controllers.md` | done |
| `synthpop.jl` | `Zone`, `Gateway`, `SynthPopConfig`, `generate_population`, gravity calibration, `population_summary` | done |
| `transit.jl` | `TransitSchedule`, stops, lines, routes, departures, `read_gtfs` | done |
| `transit_sim.jl` | `TransitEngine` (vehicles running the schedule, boarding and alighting), `TransitRouter`/`pt_route`, `TransitStats` | done |
| `waste.jl` | bins and sensors (`Bin`, `BinSensor`), waste generation (`PresenceGeneration`, `ProfileGeneration`), `Truck`, `Sector`, strategies (`FixedRounds`, `ThresholdDispatch`, `PredictiveDispatch`, `dispatch!`), `WasteSystem`, `add_waste_system!`, tour planning (savings, insertion, 2-opt), `WasteStats`; see `docs/waste.md` | done |
| `services.jl`, `services/` | freight (`FreightFleet`, VRPTW), taxi and ride-hailing (`TaxiFleet`), emergency (`EmergencyService`), shared helpers in `services/common.jl`; see `docs/services.md` | done |
| `scoring.jl` | MATSim Charypar–Nagel scoring: `ScoringParams`, `ScoringFunction`, `score!`, `person_score` | done |
| `replanning.jl` | plan strategies (`BestScore`, `ChangeExpBeta`, `ReRoute`, `TimeAllocationMutator`, `SubtourModeChoice`, …), `replan!`, `iterate!`; see `docs/replanning.md` | done |
| `output.jl` | `PositionSampler` (positions every n s for animation, bin fill), `read_positions`, `kpis` | done |
| `toy.jl` | `bottleneck_network`, `chain_network`, `pigou_network`, `grid_network`, `add_trips!` | done |
| `coupling.jl` | co-simulation: `CouplingSpec`, `Cosim`, `run_cosim!`, `CosimLog`, physics protocol, `MockPhysics`; `PresenceCounter`, `EventRate`, `IntervalSampler`, `ZoneCapacityRule`; `MTKPhysics` in `ext/DyadAgentsMTKExt.jl`; see `docs/coupling.md` | done |

Files are included in the order of this table, so a file can use the
types of every file above it. `ext/DyadAgentsMTKExt.jl` (`MTKPhysics`)
loads when ModelingToolkit, SciMLBase and SymbolicIndexingInterface are.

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
