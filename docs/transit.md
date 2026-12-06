# Public transport

`transit.jl` holds the timetable (`TransitSchedule`, built by hand or with
`read_gtfs`). `transit_sim.jl` runs it: vehicles drive the timetable
through the queue simulation, and persons' `:pt` legs ride them.

```julia
sim = QSim(net, pop; config = SimConfig(network_modes = [:car]))
stats = subscribe!(sim.bus, TransitStats(schedule))
eng = TransitEngine(sim, schedule; config = TransitConfig(), router_config = TransitRouterConfig())
run!(sim)
boardings(stats; line = 1), mean_wait(stats), load_profile(stats, 3)
```

## Vehicles

`TransitEngine` is one [controller](controllers.md) for the whole fleet.
Each vehicle serves a **block**: runs (`Departure`s of `TransitRoute`s) of
one line, chained greedily in start order. A run joins the vehicle that
became free last among those that can drive (free flow) from the end of
their previous run to its first stop and still have `min_layover` s to
spare; otherwise it gets a new vehicle. `blocking = false` gives every run
its own vehicle.

For each run a vehicle

1. reaches the first stop `start_lead` s before departure (driving there
   from the previous run if needed) and waits for the departure time;
2. drives the route's links to the next stop (`DriveTo` with the route's
   precomputed links);
3. at each stop lets passengers off, then on, and stops for
   `max(min_dwell, boardings·t_board + alightings·t_alight)`; with
   `hold_early` it also waits for the scheduled departure;
4. after the last stop starts its next run or retires.

Vehicle types come per mode from `TransitConfig.vehicle_types`
(`line_vehicle_types` overrides by line id):

| mode | passengers | PCE |
|---|---:|---:|
| `:bus` | 90 | 2.5 |
| `:tram` | 60 | 3 |
| `:rail` (6-car Metro train) | 800 | 1 |

Rail vehicles drive on `:rail` links, which cars don't use. Buses and trams
drive on road links in the same queues as cars, so congestion delays them.
For a population sample, set `capacity_scale` and `pce_scale` to the sample
fraction, as with the link capacity factors.

## Passengers

`TransitEngine` registers itself for `:pt` legs with
`set_departure_handler!` (see below). When a `:pt` leg starts:

1. `TransitRouter` plans the trip at the departure time: earliest arrival
   by the **connection scan algorithm** over all runs, with walking access
   to stops within `access_radius`, transfers (`min_transfer` at the same
   stop, `max(min_transfer, walk)` to stops within `transfer_radius`) and
   egress. Walking the whole way is a candidate too. Walk time is
   beeline × `beeline_factor` / `walk_speed`.
2. The person walks (teleported) to the boarding stop and queues there.
3. A vehicle of the planned route, or with `any_route_of_line` any vehicle
   of the same line that serves the alighting stop, takes queued passengers
   first come, first served while it has room. Each passenger left behind
   by a full vehicle is a denied boarding; they wait for the next one.
   Passengers who arrive while a vehicle stands at the stop board at once.
4. The passenger alights at the planned stop, walks or transfers, and at
   the destination resumes the plan.

A trip with no transit option that is longer than `walk_only_max` m
(beeline) is teleported at `fallback_speed`, so missing coverage doesn't
create hours-long walks.

`pt_route(router, (x1, y1), (x2, y2), t)` returns the plan as a `PtRoute`
of `PtSegment`s (`:walk`, `:ride` with route and board/alight positions,
or `:teleport`), with planned times.

## Events and statistics

| Event | Data |
|---|---|
| `PersonEntersVehicle`, `PersonLeavesVehicle` | person, vehicle |
| `ControllerEvent :waiting_for_pt` | person, stop, route, line |
| `ControllerEvent :pt_board` | person, stop, route, line, pos, wait |
| `ControllerEvent :pt_alight` | person, stop, route, line, pos, distance_m |
| `ControllerEvent :denied_boarding` | person, stop, route, line |
| `ControllerEvent :vehicle_at_stop` | stop, route, line, pos, scheduled, delay, alighted, boarded, load |
| `ControllerEvent :vehicle_leaves_stop` | stop, route, line, pos, boarded, load |

`:vehicle_at_stop` counts boardings and load when the vehicle arrives.
Passengers who reach the stop while the doors are open (at the first stop,
while the vehicle waits for its departure time) board later, so
`:vehicle_leaves_stop` carries all boardings of the stop and the load the
vehicle departs with. It is not emitted at the last stop of a run.

`VehicleArrivesStop`/`VehicleDepartsStop` (tag `:pt_stop`) mark the dwell.

`TransitStats(schedule)` subscribes to these:
`boardings(stats; stop, route, line, hour)`, `alightings`,
`load_profile(stats, route)` (mean load after each stop), `mean_wait`,
`denied_boardings(stats; stop)`, `passenger_km`, `trips_served`.
`passenger_counts(engine)` gives passengers walking, waiting, riding and
arrived.

## The departure hook in `QSim`

```julia
set_departure_handler!(sim, mode, handler)        # mode must be teleported
handle_departure!(handler, sim, person, leg_index, t)   # called by the sim
resume_plan!(sim, person, t)                      # called by the handler
```

A handed-off person counts as teleporting (`agents_en_route`) until the
handler calls `resume_plan!`, which arrives at the next activity's link and
continues the plan. Without a handler, legs teleport as before.

## Simplifications

- Walking is teleported; stops have no capacity.
- Passengers board in the order they arrived, all doors at once; boarding
  during the dwell doesn't lengthen it.
- Plans are made once, at departure, with the timetable, not with live
  vehicle positions. A missed run means waiting for the next vehicle of
  the line, not replanning.
- Deadheads use the free-flow time for blocking; the vehicle then drives
  in traffic and may start the next run late.

## Lisbon

`scenarios/lisbon/transit_demo.jl` runs the Metro for a weekday with the
10 % population's `:pt` legs and prints boardings per line and station.
It needs the Metro GTFS, fetched locally with `fetch_gtfs.jl` (the feed is
not redistributable).
