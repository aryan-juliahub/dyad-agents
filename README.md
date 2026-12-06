<p align="center">
  <img src="assets/hero_agents.png" alt="dyad-agents · Lisbon: agent-based city simulation, co-simulated with Dyad" width="100%">
</p>

# DyadAgents.jl

[![CI](https://github.com/aryan-juliahub/dyad-agents/actions/workflows/CI.yml/badge.svg)](https://github.com/aryan-juliahub/dyad-agents/actions/workflows/CI.yml)

**A city simulated one person and one vehicle at a time.** DyadAgents is an
agent-based transport and city-services simulator in Julia, in the spirit of
[MATSim](https://matsim.org) and [Eclipse SUMO](https://eclipse.dev/sumo/).
People follow daily activity plans, drive through a queue-based traffic
model, ride Metro trains and buses that run real timetables, and adapt their
routes from day to day. Waste trucks, delivery vans, taxis and ambulances
share the same road queues. A Lisbon scenario runs the 24 parishes on the
OpenStreetMap network, and it can run live against
[dyad-city](https://github.com/aryan-juliahub/dyad-city)'s Dyad model of the
city's power grid, buildings and waste plant: people moving around change
the electrical load, and a grid fault puts traffic lights out and stops the
Metro.

<p align="center">
  <img src="assets/lisbon_agents_day.gif" alt="A simulated weekday in Lisbon: cars, Metro trains, buses, taxis, freight vans, emergency units and waste trucks on the road network" width="90%">
</p>
<p align="center"><sub>A weekday in Lisbon, 06:00 to 06:00. Full-resolution video: <a href="assets/lisbon_agents_day.mp4">lisbon_agents_day.mp4</a></sub></p>

## What's simulated

| Agents | Module | Key Lisbon data |
|---|---|---|
| 🧑 **Residents and commuters** with daily plans and replanning | `population.jl`, `synthpop.jl`, `qsim.jl`, `routing.jl`, `scoring.jl`, `replanning.jl` | 545,796 residents (INE Censos 2021) and 322,405 in-commuters through 6 gateways; mode shares fitted to IMOB 2017; 10 % sample of 86,821 persons committed |
| 🚇 **Metro, buses, trams** | `transit.jl`, `transit_sim.jl` | Metro de Lisboa: 4 lines, 50 stations on rail links built from OSM; Carris buses and trams from GTFS (downloaded locally, not committed) |
| 🗑️ **Waste bins and trucks**, fixed / threshold / predictive dispatch | `waste.jl` | 13,645 containers (synthetic, 1 per 40 residents), 66 trucks from the Olivais depot, unloading at Valorsul; 779 t/day from dyad-city |
| 📦 **Freight vans** (VRPTW) | `services.jl`, `services/` | 5,453 deliveries a day (10 % sample) from 4 estimated depots |
| 🚕 **Taxis and ride-hailing** | `services.jl`, `services/` | 3,500 taxi licences, ~10,000 ride-hailing drivers (estimates), scaled to the sample |
| 🚑 **Emergency services** with priority | `services.jl`, `services/` | 25 stations, 29 ambulances, 20 fire engines, 5 emergency departments (OSM) |
| 🔌 **Co-simulation with Dyad** | `coupling.jl`, `ext/DyadAgentsMTKExt.jl` | dyad-city's `LisbonCoupled`: 24 parishes' 10 kV grid, buildings, climate, Valorsul plant |

Each subsystem has a page with its model and API: [docs/](docs/README.md).

## Architecture

```mermaid
flowchart LR
    subgraph engine["DyadAgents engine"]
        net["network.jl<br/>population.jl<br/>events.jl"] --> qsim["QSim<br/>queue-based traffic"]
        routing["routing.jl<br/>replanning.jl"] --> qsim
        qsim --> ctrl["controllers.jl<br/>dynamic vehicles"]
        ctrl --> transit["transit_sim.jl<br/>Metro, buses"]
        ctrl --> waste["waste.jl<br/>bins, trucks"]
        ctrl --> services["services.jl<br/>vans, taxis, emergency"]
    end
    qsim <--> cosim["Cosim<br/>coupling.jl"]
    cosim <-->|every 300 s| mtk["MTKPhysics<br/>(package extension)"]
    mtk <--> city["dyad-city<br/>LisbonCoupled<br/>(Dyad → ModelingToolkit)"]
```

Dyad models are acausal equation systems: they compile to one fixed set of
ODEs, with no events and no structure that changes while they run. A trip
starting, a truck tipping its load or a train stopping is exactly what such
a model cannot hold. So the agents run in Julia, in their own discrete-event
engine, and step the Dyad-compiled ODE integrator forward every 300 s of
simulated time, exchanging values each time:

| Direction | Value | What it carries |
|---|---|---|
| agents → Dyad | `<parish>.district.N_ext` | people present in each parish (time average over the exchange) |
| agents → Dyad | `<parish>.ev.P_ext` | charging power of electric vans, taxis and ride-hailing cars |
| agents → Dyad | `trucks.m_ext` | waste tipped at Valorsul by the trucks, kg/s |
| Dyad → agents | `<parish>.v_bus` | bus voltage below 9,500 V: an outage, road capacity × 0.5 (lights out), Metro stopped, routing avoids the parish |
| Dyad → agents | `climate.T_amb` | heat above 30 °C slows walking and penalises walking and cycling |
| Dyad → agents | `valorsul.S` | plant bunker fill above 95 %: trucks are turned away until it drops below 90 % |

The engine depends only on the General registry. ModelingToolkit support
lives in a package extension, so the core installs and tests without Dyad.
How the loop works and how to couple your own model:
[docs/coupling.md](docs/coupling.md).

## Results

Every number below is copied from a committed results file or from the
caption of the figure it describes. The runs use the 10 % sample, scaled
× 10 where a city-wide figure is quoted.

| | Headline | Value | Source |
|---|---|---|---|
| 🚗 | Cars on the network at 08:30 | **108,160** | [hero image](assets/hero_agents.png) |
| 🚦 | Primary-or-larger links below half free-flow speed, 08:30 | **935 of 4,707** | [congestion_peak](assets/congestion_peak.png) |
| 🗑️ | Predictive dispatch vs fixed rounds: truck-km / services / overflow bin-hours | **+11 % / −24 % / −33 %** | [waste/RESULTS.md](scenarios/lisbon/waste/RESULTS.md) |
| 🚑 | Emergency response, priority on vs off: mean / within 8 min | **3.60 vs 5.70 min / 97.5 % vs 86.9 %** | [services/RESULTS.md](scenarios/lisbon/services/RESULTS.md) |
| 📦 | Freight deliveries on time, double parking on / off | **90.6 % / 94.3 %** | [services/RESULTS.md](scenarios/lisbon/services/RESULTS.md) |
| ⚡ | Arroios fault: lowest bus voltage, baseline vs fault | **9,774 V vs 8,956 V** | [cosim/RESULTS.md](scenarios/lisbon/cosim/RESULTS.md) |
| 🚇 | Arroios fault: Metro mean wait / trains through Arroios | **1.37 → 8.92 min / 327 → 0** | [cosim/RESULTS.md](scenarios/lisbon/cosim/RESULTS.md) |

**Rush hour.** At 08:30, after three days of rerouting, 935 of the 4,707
used primary-or-larger links run below half their free-flow speed. The
network is too congested for Lisbon (see [Limitations](#limitations)).

<img src="assets/congestion_peak.png" alt="Lisbon road links at 08:30, coloured by speed as a share of free-flow speed">

**Who is on the move.** People travelling at any moment, by mode. The peak
is 183,446 people at 09–10 h, 79 % of them driving. Cars dominate partly
because the uncalibrated sample stays congested, so every car trip lasts
long.

<img src="assets/modes_by_hour.png" alt="People travelling by mode, hour by hour over a day">

**Metro.** Mean passengers on board after each station in the morning peak.
The fullest section carries 183 people (23 % of an 800-place train): the
model under-predicts Metro use, 114,390 boardings in the day against the
~484,000 passengers Metro reports.

<img src="assets/metro_load.png" alt="Metro load along each of the four lines in the morning peak">

**Waste collection.** Three nights, 66 trucks, 13,645 containers. In Lisbon,
predictive dispatch drives **11 % more** truck-km than fixed rounds, because
each Valorsul round trip is about 30 km and a fixed round already fills its
truck before unloading. What it buys is 24 % fewer container services, at
59 % mean fill instead of 48 %, and 33 % fewer overflow bin-hours (84 → 56).
A threshold dispatcher with only a 1 h look-ahead misses containers that
overflow the next day and does worse than the status quo (220 bin-hours).

<img src="assets/waste_strategies.png" alt="Truck-km, containers serviced, mean fill and overflow bin-hours for four collection strategies">

**Emergency priority.** Letting ambulances and fire engines leave each link
at free-flow speed, ahead of the queue. In the services demo (237
incidents) the mean response falls from 5.70 to 3.60 min, and in the peak
hours from 8.81 to 3.97 min. The figure comes from the lighter showcase run
(cars and emergency units only, 244 incidents): mean 3.6 vs 4.5 min, 98 %
vs 94 % within 8 min.

<img src="assets/emergency_priority.png" alt="Cumulative distribution and histogram of emergency response times with priority on and off">

**Replanning.** On the Pigou network, 1,200 drivers choose between a short
route with a 360 veh/h bottleneck and a long free one. `ChangeExpBeta` with
5 % `ReRoute` settles at 0.646 of drivers on the short route, against the
analytical Wardrop share of 0.642.

<img src="assets/equilibrium.png" alt="Share of drivers on the short route and mean plan score over 100 iterations">

**Grid fault, co-simulated.** From 17:00 to 19:00, five of the six 10 kV
feeders into Arroios open in dyad-city's model. The bus sags to 8,956 V; at
the next exchange the agents see an outage: 913 Arroios road links lose half
their capacity, 14 Metro rail links stop, trains through Arroios drop from
327 to 0, the mean Metro wait goes from 1.37 to 8.92 min, and 41 fleet
vehicles are rerouted around the parish. Details and the 5-minute voltage
trace: [cosim/RESULTS.md](scenarios/lisbon/cosim/RESULTS.md).

## Quickstart

You need Julia 1.10 or later.

```julia
] add https://github.com/aryan-juliahub/dyad-agents
```

A 5 × 5 grid, 300 drivers going corner to corner, routed and simulated:

```julia
using DyadAgents, StableRNGs

net = grid_network(5, 5; spacing_m = 200, capacity_vph = 600)   # 25 nodes, 80 links
pop = Population()
rng = StableRNG(1)
for k in 1:300                                   # 300 commuters, corner to corner
    home, work = link_id(net, "1_1>2_1"), link_id(net, "4_5>5_5")
    leave = 8 * 3600 + 3 * k + rand(rng, 0:60)   # 08:00 onwards, a few seconds apart
    add_person!(pop, "p$k"; plans = [Plan([Activity(:home, home; end_time = leave),
                                           Leg(:car), Activity(:work, work)])])
end
route!(pop, net)                                 # shortest paths at free flow

sim = QSim(net, pop)
trips = subscribe!(sim.bus, TripCounter())
run!(sim)
println("arrived: ", arrived(trips), " of ", num_persons(pop))
println("mean car trip: ", round(mean_travel_time(trips, :car) / 60; digits = 1), " min")
```

```
arrived: 300 of 300
mean car trip: 9.1 min
```

The trip takes about 2 minutes at free flow; the rest is queueing at the
600 veh/h links. Add `EventLog()` and `write_events_csv` to get every event,
or `iterate!` (see [docs/replanning.md](docs/replanning.md)) to let the
drivers spread over the grid.

### Lisbon

The network, facilities and 10 % population are committed. The transit
feeds are not; fetch them once (they land in the gitignored
`scenarios/lisbon/gtfs/`):

```sh
git clone https://github.com/aryan-juliahub/dyad-agents && cd dyad-agents
julia --project=. -e 'using Pkg; Pkg.instantiate()'
julia scenarios/lisbon/fetch_gtfs.jl              # Metro and Carris; or name one: metro | carris

julia -t auto --project=. scenarios/lisbon/waste_demo.jl      # writes waste/RESULTS.md (~2 min)
julia -t 8 --project=. scenarios/lisbon/services_demo.jl      # writes services/RESULTS.md
julia --project=. scenarios/lisbon/transit_demo.jl            # Metro day vs published ridership
julia -t 8 --project=. scenarios/lisbon/showcase.jl           # every agent family, sampled for the figures
```

Environment variables: `WASTE_TRAFFIC=1` drives the persons' cars in the
waste demo's queues, `WASTE_ONLY=fixed,predictive` runs a subset of
strategies, `GTFS_DIR` (showcase) and `LISBON_GTFS` (co-simulation) read
the feeds from elsewhere. Figures and the animation are rebuilt from the
showcase output with `scripts/make_showcase.jl` (its own environment in
`scripts/`).

**Co-simulation with dyad-city.** It has its own environment in
`scenarios/lisbon/cosim/`, because DyadCity needs the Dyad package registry
(installed with [Dyad Studio](https://help.juliahub.com/dyad/stable/)) and
a dyad-city checkout on its `feat/agent-coupling` branch, which holds
`LisbonCoupled`:

```sh
julia scenarios/lisbon/fetch_gtfs.jl metro
julia --project=scenarios/lisbon/cosim -e 'using Pkg; Pkg.develop(path = "<dyad-city checkout>"); Pkg.instantiate()'
julia --project=scenarios/lisbon/cosim scenarios/lisbon/cosim/run_cosim.jl
```

See [docs/coupling.md](docs/coupling.md) and
[CONTRIBUTING.md](CONTRIBUTING.md) for the module map and conventions.

## Validation

`Pkg.test()` runs 50,239 assertions (about 35 s), on Julia 1.10 and the
latest 1.x in CI. They need only the General registry. The ModelingToolkit
extension has an opt-in test (`DYADAGENTS_TEST_MTK=1`, see
`test/test_coupling_mtk.jl`). The tests check behaviour against values
derived by hand or from theory, among them:

- **Bottleneck:** vehicles leave at the capacity headway, and the last
  one's exit time matches the deterministic queue.
- **Spillback:** a full downstream link holds vehicles upstream, its
  occupancy never exceeds storage, and the jam discharges at capacity.
- **Wardrop equilibrium:** on the Pigou network, replanning converges to the
  analytical route split within 2 percentage points.
- **Transit wait:** under uniform arrivals the mean wait is half the headway
  (H/2) and matches the exact door-open timeline; denied boarding, FIFO and
  the dwell formula by hand.
- **Waste mass balance:** initial + generated = in bins + overflowed + in
  trucks + delivered, at every sample; fixed rounds on a 4-bin ring by hand.
- **Emergency priority:** response times on a congested corridor against a
  hand-calculated timeline.
- **Determinism:** the same inputs and seed give an identical event stream.

## Limitations

These are demonstration scenarios, not a calibrated model of Lisbon.

- **Metro ridership is under-predicted:** about 114,000 boardings a day
  against the ~484,000 Metro reports. Suburban rail commuters are not
  modelled, Carris buses run their timetable but carry no passengers yet,
  and the run uses a 10 % sample.
- **The road network is heavily congested.** Even after three days of
  rerouting the mean car trip is about 80 minutes (77.6 min in
  [services/RESULTS.md](scenarios/lisbon/services/RESULTS.md)). Link
  capacities come from OSM road classes and are not calibrated, and there
  is no departure-time or mode replanning in the Lisbon runs yet.
- **Synthetic waste containers.** CML publishes no residual-waste container
  layer, so 13,645 containers are placed one per 40 residents along
  residential roads.
- **Estimated fleets and depots.** Truck, van, taxi, ride-hailing and
  emergency fleet sizes, depot sites and demand rates are assumptions,
  labelled in each RESULTS file.
- **No turn restrictions or traffic signals.** Junctions are free; delay
  comes from link capacity and storage only.
- **DC-equivalent grid on the Dyad side.** dyad-city models the 10 kV grid
  without reactive power, phase angles or protection, so the outage is a
  voltage threshold, not a protection trip.

## Related

- [dyad-city](https://github.com/aryan-juliahub/dyad-city): the acausal Dyad
  model of Lisbon's power, water, buildings, solar, commuting and waste that
  this package co-simulates with.
- [MATSim](https://matsim.org) and [Eclipse SUMO](https://eclipse.dev/sumo/)
  inspired the plan, queue and replanning design. DyadAgents is not
  affiliated with either project.

## Attribution and licences

**Code** is under the [MIT licence](LICENSE).

**Data and assets** keep their own terms:

| Material | Source | Terms |
|---|---|---|
| Road and Metro network, gateways, hospitals, fire stations, parish boundaries, map backgrounds | © OpenStreetMap contributors | [ODbL 1.0](https://www.openstreetmap.org/copyright) |
| Recycling points, ecocentres (`waste/bins.csv`, CML rows of `waste/facilities.csv`) | Câmara Municipal de Lisboa | CC0, credit requested |
| Population, households (via dyad-city) | INE, Censos 2021 | credit required |
| Mode share targets | IMOB 2017 (INE mobility survey) | credit required |
| Waste tonnage (via dyad-city) | CML Higiene Urbana | credit required |
| Transit timetables | Metro de Lisboa and Carris GTFS | not redistributed |
| Inter font (in figures) | Rasmus Andersson | SIL OFL 1.1 |

**GTFS.** Transit vehicles in the animation and the Metro load figure are
simulated from Metro de Lisboa and Carris GTFS timetables; the feeds
themselves are not redistributed (download with
[scenarios/lisbon/fetch_gtfs.jl](scenarios/lisbon/fetch_gtfs.jl)).

Full details: [scenarios/lisbon/ATTRIBUTION.md](scenarios/lisbon/ATTRIBUTION.md)
and [assets/ATTRIBUTION.md](assets/ATTRIBUTION.md).
