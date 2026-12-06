# Freight, taxis and emergency services

`src/services.jl` adds three fleets that run as dynamic vehicles in the
same link queues as the population's cars (see `docs/controllers.md`):
delivery vans, taxis or ride-hailing cars, and ambulances and fire
engines. Each fleet is one `VehicleController`. It keeps its own state and
reports through `ControllerEvent`s, and a `*_kpis` function summarises a
run.

```julia
using DyadAgents, StableRNGs
net = grid_network(6, 6; spacing_m = 200, freespeed_mps = 10)
sim = QSim(net, pop)                       # pop: routed population, or Population()

# freight
dep = FreightDepot("d", 17; vans = 5, payload_kg = 1000, open = 6.5 * 3600, close = 19 * 3600)
demand = generate_freight_demand(zones; config = FreightDemandConfig(sample = 0.1), rng = StableRNG(1))
tours, unrouted = plan_freight_tours(net, [dep], demand)
vans = FreightFleet(net, [dep], demand, tours; double_parking = true)
add_freight_vans!(sim, vans)

# taxis
reqs = synthetic_ride_requests(zones, 500; network = net, rng = StableRNG(2))
taxis = TaxiFleet(net, reqs; dispatcher = :nearest_idle, interval = 30, max_wait = 900)
add_taxis!(sim, taxis, start_links)

# emergency
inc = poisson_incidents(zones; config = IncidentConfig(), rng = StableRNG(3))
ems = EmergencyService(net, [EmergencyStation("s1", 40; ambulances = 2, engines = 1)], inc; eds = [55])
add_emergency_units!(sim, ems; priority = true)

run!(sim)
freight_kpis(vans); taxi_kpis(taxis; until = 86400); emergency_kpis(ems; until = 86400)
```

`zones` are the [`Zone`](@ref)s of `src/synthpop.jl`: their `population`,
`jobs` and link pools drive the demand generators.

## Travel times and ETAs

Dispatchers rank many vehicles against one request. An `ETATree(net;
mode)` does that with one search: `eta_to!(tree, link, t; travel_times)`
searches backwards from `link`, and then `eta(tree, l)` is the time from
the end of link `l` to the end of `link`; `eta(tree, sim, veh)` adds the
time dynamic vehicle `veh` still needs to reach the end of its current
link (`time_left_on_link`). `eta_from!` searches forwards.
Both follow the routing convention: from the end of the start link to the
end of the target link, so the target link's time counts. Link times are
frozen at the query time `t` (time-sliced), from a `TravelTimes`, or free
flow when `travel_times = nothing`. `travel_time_matrix(net, links, t)`
runs one forward search per row; the VRP planner uses it. `ETATree`
lives in `routing.jl`, next to `Router`.

The vehicles themselves drive with the simulation's router and
`QSim(...; travel_times)`, so a dispatcher ETA and the real drive differ
only through congestion that differs from the travel times.

## Freight

| Type / function | Does |
|---|---|
| `FreightDemand(id, link, kg; open, close, service_s, kind)` | one delivery, with a time window for the start of service |
| `FreightDemandConfig` | rates and receiver profiles (below) |
| `generate_freight_demand(zones; config, rng)` | a day of deliveries |
| `FreightDepot(name, link; vans, payload_kg, open, close)` | a depot and its van fleet |
| `solve_vrptw(T, kg, open, close, service; capacity, vehicles, depot_open, depot_close)` | VRP with time windows on a matrix |
| `plan_freight_tours(net, depots, demands; travel_times)` | assign demands to the nearest depot, plan each depot's tours |
| `FreightTour` | a van's stops, planned service starts, return time, load |
| `FreightFleet(net, depots, demands, tours; double_parking, double_parking_factor)` | controller running the tours |
| `add_freight_vans!(sim, fleet; vehicle_type = FREIGHT_VAN)` | one van per tour, leaving at the depot's opening time |
| `freight_kpis(fleet)` | vans, deliveries, on-time rate, late deliveries, vehicle-km, stops per van, tour length |

**Demand.** Per zone, B2B deliveries are Poisson with mean `b2b_per_job ×
jobs × sample` (default 0.06 per job per day) and B2C parcels Poisson
with mean `b2c_per_resident × population × sample` (0.04). 60 % of B2B
deliveries go to shops (`shop_links`, window 07–11 h), the rest to offices
(`work_links`, 08–18 h); B2C to homes (`home_links`, 09–20 h). Weights
are exponential with means 25 kg (B2B) and 3 kg (B2C); service takes
300 s or 120 s. All are `FreightDemandConfig` fields; the defaults are
estimates.

**Planning.** `solve_vrptw` builds routes one at a time (Solomon's
sequential insertion): seed with the unrouted stop farthest from the depot,
then repeatedly insert the stop and position adding the least driving time
among those that keep the van within capacity, every window and the
depot's closing time. The window check is O(1) per position using each
stop's latest feasible service start. A finished route is improved by
2-opt moves that stay feasible. Stops no route can take, or that would
need more than `vehicles` routes, come back as `unrouted`. The planner
uses travel times at the depot's opening time.

**Execution.** Each van drives (`DriveTo`) to its next stop, waits for
the window if early (`Stop` tag `:wait`), serves (`Stop` tag `:deliver`),
and after the last stop drives back and retires. Stops are off the lane.
With `double_parking = true`, the link a van serves from has its outflow
capacity multiplied by `double_parking_factor` (default 0.5) for as long
as any van stands there, as the capacity factor `:double_parking` (see
`push_capacity_factor!`), which stacks with other factors on the link.
`FREIGHT_VAN` is `VehicleType(:freight; pce = 1.5)`; the payload lives on
the depot. Events: `:delivery` `(demand, late_s)`, `:depot_return` `(tour,)`.

A delivery is on time if service starts by `close`. Planned tours are
feasible on the planning travel times; lateness comes from congestion.

## Taxi and ride-hailing

| Type / function | Does |
|---|---|
| `RideRequest(id, time, from, to; person)` | a customer's request |
| `synthetic_ride_requests(zones, n; network, rng, profile, t0, t1, beta)` | requests from an hourly profile and a gravity OD |
| `connect_persons!(sim, fleet; mode = :taxi)` | serve the persons' `:taxi` legs through the departure hook |
| `ride_requests(pop; mode = :taxi)` | one request per `:taxi` leg of the plans, precomputed |
| `TaxiFleet(net, requests; dispatcher, interval, max_wait, board_s, alight_s, travel_times, rebalance, stands)` | the fleet controller |
| `add_taxis!(sim, fleet, start_links; vehicle_type, start_time)` | add idle cars |
| `taxi_kpis(fleet; until)`, `ride_status(fleet)` | KPIs, per-request status |

**Dispatch.** Every `interval` seconds (default 30) the fleet releases
the requests made so far into a FIFO queue and rejects queued requests
older than `max_wait`. Then:

- `:nearest_idle`: oldest request first, each takes the free car with the
  smallest ETA to the pickup (one backward search per request).
- `:batch`: ETAs of the oldest queued requests (at most twice the number
  of free cars) × free cars; the smallest ETA in the matrix is assigned
  first, then the next among the rest (greedy matching).

Free cars are idle ones and cars rebalancing (which are rerouted). A car
that drops off while requests queue takes the oldest one at once rather
than waiting for the next tick. Wait time = arrival at the pickup −
request time. Pooling is not modelled.

**Rebalancing** (`rebalance = true`). Every `rebalance_interval`, idle
cars are counted by nearest stand (straight line). Each stand's share
blends `stand_weights` with the last hour's pickups; a car idle for at
least `rebalance_min_idle` moves from a stand with more than its share + 1
to the nearest stand short by more than half a car.

**KPIs.** `generated`, `served`, `rejected`, `pending` (= generated −
served − rejected: requests queued, assigned or on board, or made after
the last tick), wait mean and quantiles, shares picked up within 5 and
10 min, `vehicle_km`, `empty_km_share`, `occupancy` (share of km with a
passenger) and `utilisation` (share of fleet time from assignment to
drop-off). Kilometres come from the `LinkEnter` events of the fleet's
cars.

**Persons as customers.** `connect_persons!(sim, fleet; mode = :taxi)`
registers the fleet as the simulation's departure handler for the
teleported `mode` (`set_departure_handler!`). When a person starts such a
leg, the fleet queues a request (`person` set) for the next dispatch; the
person counts as travelling until the car drops them off, then
`resume_plan!` continues their plan. A person whose request is rejected
travels on as if teleported (beeline time from the rejection, resumed at
the first dispatch tick after it). Requests from persons and synthetic
requests can share one fleet. `ride_requests(pop)` still turns plans into
a precomputed request list, for runs that teleport the persons.

## Emergency services

| Type / function | Does |
|---|---|
| `EmergencyStation(name, link; ambulances, engines)` | a station |
| `Incident(id, time, link, kind; on_scene_s, transport)` | an incident, `:medical` or `:fire` |
| `IncidentConfig`, `poisson_incidents(zones; config, t0, t1, rng)` | Poisson incidents per zone |
| `ambulance_type(; priority, pce)`, `fire_engine_type(; priority, pce)` | unit vehicle types |
| `EmergencyService(net, stations, incidents; eds, interval, handover_s, travel_times)` | the controller |
| `add_emergency_units!(sim, service; priority = true)` | add the stations' units |
| `emergency_kpis(service; until)`, `response_times(service)` | KPIs |

**Incidents.** Per zone and kind, the count in `[t0, t1)` is Poisson with
mean `rate / 1000 × population × sample × (share of the hourly profile in
the window)`; defaults 0.35 medical and 0.08 fire incidents per 1000
residents per day, uniform in time. Places are drawn from `home_links`.
70 % of medical incidents need transport.

**Dispatch.** Every `interval` (default 10 s), queued incidents, oldest
first, get the available unit of their kind (ambulance for medical,
engine for fire) with the smallest ETA. Units at their station and units
driving back to it are available. A unit drives to the scene, stays
`on_scene_s`, takes a patient to the ED with the smallest ETA from the
scene (`transport = true`) and stays `handover_s` there, then returns to
its station. With `priority = true` the units pass link queues
(`docs/controllers.md`, priority vehicles).

**KPIs.** `response` = dispatch → on scene; `call_to_scene` also counts
the wait for a unit and the dispatch interval. `within_8min`,
`within_15min` are shares of reached incidents by response; utilisation is
the share of unit time away from the station on a call.

## Simplifications

- ETAs freeze link times at the query time. A car already driving
  (rebalancing, or a unit returning) adds the rest of its free-flow time
  on its current link, but not the queue ahead of it.
- Dispatch runs at the start of a step, before stops end, so a unit that
  clears at `t` is dispatchable at the next tick (taxis take a queued
  request at once when they become free).
- Double parking changes outflow capacity only, not storage.
- No ride pooling, no driver shifts or breaks (cars serve from their start
  time to the end), no van reloading during the day, one shipment per
  stop.

## Controller API notes

Gaps found while building on `docs/controllers.md`, and the workaround
used here:

| Missing | Workaround here | Change that would remove it |
|---|---|---|
| `poke!` from inside `on_idle` leaves the vehicle's wake flag set once the returned task starts, so later pokes are ignored | never poke the vehicle whose `on_idle` is running | clear `wake_pending` when a task is started, or ignore self-pokes |
| one-to-all search | `ETATree` in `services/common.jl` | move it into `routing.jl` next to `Router` |
| current capacity of a link | restore `net.links[l].capacity_vph` | `link_capacity(sim, l)` getter, or stacked capacity factors |
| time left on the current link | ETA from the link's end | `vehicle_exit_time(sim, v)` |
| ticks after wake-ups | taxis self-assign in `on_idle` | optional `tick_phase = :after_wakeups` |

## Lisbon

`scenarios/lisbon/services_demo.jl` runs a weekday with the 10 %
population and all three services, with emergency priority on and off;
the results and every assumption are in
`scenarios/lisbon/services/RESULTS.md`.
