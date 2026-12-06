# Dynamic vehicles and controllers

Persons follow plans that are fixed before the run. Taxis, waste trucks,
delivery vans, buses and ambulances don't: something decides where they go
next while the simulation runs. In DyadAgents that something is a
**controller**. A dynamic vehicle drives in the same link queues as the
persons' cars: it waits behind them, they wait behind it, and its PCE
counts against flow and storage like any other vehicle.

The engine knows nothing about passengers, bins or patients. Controllers
keep that state themselves and report it with `ControllerEvent`s.

## The pieces

```julia
abstract type VehicleController end

veh = add_dynamic_vehicle!(sim, ctrl, vehicle_type; start_link, start_time = sim_time(sim),
                           mode = :car)          # -> vehicle id (Int32)
```

`vehicle_type` is a `VehicleType` or a key of `population.vehicle_types`.
The returned id is the id used in events; dynamic vehicles are numbered
after the population's vehicles and the persons' private cars. Many
vehicles may share one controller (a fleet), and a controller may hold any
state it likes.

### Callbacks

Define methods for your controller type. All are optional.

| Callback | When | Returns |
|---|---|---|
| `on_idle(ctrl, sim, veh, t)` | the vehicle has nothing to do: at `start_time`, after an arrival, after a stop, when poked | a task, or `nothing` (= `Wait()`) |
| `on_arrival(ctrl, sim, veh, link, t)` | the vehicle reached the end of its `DriveTo` link; runs before `on_idle` | ignored |
| `on_stop_end(ctrl, sim, veh, tag, t)` | a `Stop` ended; runs before `on_idle` | ignored |
| `tick!(ctrl, sim, t)` | at the start of a step (or after its wake-ups, see `tick_phase`), only if `wants_tick(ctrl) == true` | ignored |
| `wants_tick(ctrl)` | once, at registration | `Bool`, default `false` |
| `tick_interval(ctrl)` | once, at registration | seconds between ticks, default `0` = every step |
| `tick_phase(ctrl)` | once, at registration | `:start` (default) or `:after_wakeups`; see [Order within a step](#order-within-a-step) |

`every(ctrl, Δt)` wraps a controller so that its `tick!` runs every `Δt`
seconds, starting when it is registered, and forwards everything else.
Register the vehicles with the wrapper (`ctrl.inner` is your controller).
A controller with no vehicles of its own (a demand generator, say) can
still tick: `add_controller!(sim, ctrl)`.

Only `on_idle` gives orders. Keep a per-vehicle task list in the
controller and pop from it there; the worked example below does this.

### Tasks

| Task | Effect | State while it lasts |
|---|---|---|
| `DriveTo(link; route = nothing)` | drive to the end of `link` (id or name). Without `route` the sim's router finds the fastest path under its travel times at departure. Already on `link`: arrives at once. | `:driving` |
| `Stop(duration; tag = :dwell)` | stand at the end of the current link for `duration` s, **off the lane**: no storage used, nobody blocked | `:stopped` |
| `Wait()` | idle until `poke!` | `:idle` |
| `Park()` | out of service until `poke!` | `:parked` |
| `Retire()` | gone for good; no more callbacks | `:retired` |

A vehicle departs like a person's car: it is placed at the downstream end
of its current link (in the link's departure queue, which uses no storage)
and leaves through that link's outflow capacity. It arrives at the end of
the destination link without using outflow capacity.

`Stop` emits `VehicleArrivesStop(time, vehicle, link, tag)` at its start
and `VehicleDepartsStop(...)` at its end. A drive emits the usual
`VehicleEntersTraffic`, `LinkLeave`, `LinkEnter` and `VehicleLeavesTraffic`
with `person = 0`, so link volume counters and the travel time collector
see dynamic vehicles too.

### Control and queries

| Function | Does |
|---|---|
| `poke!(sim, veh)` | wake an `:idle` or `:parked` vehicle; `on_idle` runs in the current step when called from `tick!`, from another vehicle's wake-up or between `step!` calls, else in the next step. Ignored in other states, and when a vehicle pokes itself from its own `on_idle` (the returned task is what happens next) |
| `reroute!(sim, veh, link; route = nothing)` | send a driving vehicle elsewhere. It finishes its current link, then follows the new route |
| `emit!(sim, event)` | report an event on `sim.bus` |
| `sim_time(sim)` | current time |
| `vehicle_state(sim, veh)` | `:idle`, `:driving`, `:stopped`, `:parked`, `:retired` |
| `vehicle_link(sim, veh)` | link being crossed (driving) or stood at |
| `vehicle_route(sim, veh)` | remaining route from the current link (empty unless driving) |
| `vehicle_controller(sim, veh)`, `dynamic_vehicles(sim)` | lookups |
| `router(sim)`, `travel_times(sim)` | the `Router` (built on first use, or passed as `QSim(...; router)`) and the `TravelTimes` (`QSim(...; travel_times)`, `nothing` = free flow) used by `DriveTo` |

For domain events, use `ControllerEvent(time, vehicle, kind::Symbol,
data::NamedTuple)` (`vehicle = 0` if it concerns no single vehicle), e.g.
`ControllerEvent(t, v, :bin_emptied, (bin = 17, kg = 42.0))`. No change to
`events.jl` is needed; CSV output puts `kind` and `data` in the `extra`
column.

## Order within a step

At time `t` the simulation:

1. calls `tick!` of every due controller with `tick_phase = :start` (the
   default);
2. processes wake-ups due by `t`, in schedule order: activity ends, stop
   ends, start times and pokes (pokes made here are processed in this same
   pass);
3. calls `tick!` of every due controller with `tick_phase = :after_wakeups`,
   then processes the pokes it made;
4. moves vehicles through nodes. Arrivals call `on_arrival` and `on_idle`
   right away, so a vehicle can arrive and leave again in the same step.

So a `:start` dispatcher sees a vehicle whose stop ends at `t` as
`:stopped`, and can only send it at its next tick; an `:after_wakeups`
dispatcher sees it idle and sends it in this step. Vehicles that arrive
in step 4 are idle only from the next step for both. Opt in with
`DyadAgents.tick_phase(::MyDispatcher) = :after_wakeups`; `every`
forwards it.

A chain of tasks that takes no time (e.g. `DriveTo` the current link in a
loop) is cut off with an error after 10 000 tasks.

## Priority vehicles

`VehicleType(:ambulance; priority = true)` marks a vehicle type as
emergency. On every link a priority vehicle

- leaves as soon as its free-flow time on the link has passed, ahead of
  the queue;
- takes no outflow capacity slot and uses no storage, and is not held
  back by a full next link.

This models traffic pulling over. The simplification: other traffic is not
slowed by it at all, and it is never slowed by a jam beyond its own speed
cap. Persons' plan vehicles of a priority type behave the same.

## Other simplifications

- Dynamic vehicles are never removed as stuck, even with
  `SimConfig(remove_stuck = true)`; after `stuck_time` they are pushed on
  like persons' cars are by default.
- A vehicle stops at the end of a link, never mid-link.
- `reroute!` takes effect at the next link boundary; a new destination
  equal to the current link makes the vehicle arrive at its end.
- `is_finished(sim)` ignores idle and parked vehicles (they may wait
  forever) but counts driving ones and pending stop ends and wake-ups.

## Performance

Without dynamic vehicles nothing changes: no ticker list to walk, no
priority queue to check beyond one `isempty` per active link. The 100 000
vehicle bottleneck benchmark (`bench/bottleneck.jl`) runs in the same
0.06–0.10 s as before, and a test asserts it stays under 0.5 s.

## Worked example: a taxi dispatcher

One taxi waits on `"in"` of `bottleneck_network()` (`"in"` 50 s,
`"bottleneck"` 100 s, `"out"` 50 s at free flow). A customer calls at
t = 100 s for a ride from `"bottleneck"` to `"out"`. The dispatcher looks
for work once a minute.

```julia
using DyadAgents

struct Request
    time::Float64   # when the customer calls
    from::String    # pickup link
    to::String      # drop-off link
end

mutable struct TaxiDispatch <: VehicleController
    requests::Vector{Request}               # future calls, sorted by time
    open::Vector{Request}                   # called, not yet assigned
    tasks::Dict{Int32,Vector{VehicleTask}}  # vehicle => its remaining tasks
    fleet::Vector{Int32}
end
TaxiDispatch(requests) = TaxiDispatch(requests, Request[], Dict(), Int32[])

# Every minute: collect new calls and hand each to an idle taxi.
function DyadAgents.tick!(c::TaxiDispatch, sim, t)
    while !isempty(c.requests) && c.requests[1].time <= t
        push!(c.open, popfirst!(c.requests))
    end
    for v in c.fleet
        isempty(c.open) && break
        vehicle_state(sim, v) == :idle && isempty(get(c.tasks, v, VehicleTask[])) || continue
        r = popfirst!(c.open)
        c.tasks[v] = [DriveTo(r.from), Stop(30; tag = :pickup), DriveTo(r.to), Stop(30; tag = :dropoff)]
        emit!(sim, ControllerEvent(t, v, :assigned, (called = r.time,)))
        poke!(sim, v)
    end
end

DyadAgents.on_idle(c::TaxiDispatch, sim, v, t) =
    isempty(get(c.tasks, v, VehicleTask[])) ? Wait() : popfirst!(c.tasks[v])

DyadAgents.on_stop_end(c::TaxiDispatch, sim, v, tag, t) =
    emit!(sim, ControllerEvent(t, v, tag, (link = vehicle_link(sim, v),)))

net = bottleneck_network()
sim = QSim(net, Population())
log = subscribe!(sim.bus, EventLog())
taxis = every(TaxiDispatch([Request(100.0, "bottleneck", "out")]), 60.0)
push!(taxis.inner.fleet, add_dynamic_vehicle!(sim, taxis, DEFAULT_CAR; start_link = "in"))
run!(sim; until = 3600)
```

`wants_tick` comes from `every`. The event log, by hand:

| t (s) | event | why |
|---|---|---|
| 120 | `ControllerEvent :assigned` | first dispatcher tick after the call (ticks at 0, 60, 120, …) |
| 120 | `vehicle enters traffic`, `left link` in, `entered link` bottleneck | the poke is handled in the same step |
| 220 | `vehicle leaves traffic`, `VehicleArrivesStop :pickup` | 100 s on the bottleneck |
| 250 | `VehicleDepartsStop`, `ControllerEvent :pickup`, enters traffic, enters out | 30 s dwell |
| 300 | leaves traffic, `VehicleArrivesStop :dropoff` | 50 s on out |
| 330 | `VehicleDepartsStop`, `ControllerEvent :dropoff` | then idle, waiting for the next call |

The same pattern carries over to the other domains:

- **Waste trucks:** tasks `DriveTo(bin_link)`, `Stop(service_s; tag = :collect)`;
  `on_stop_end` adds the bin's load and, when full, queues
  `DriveTo(plant)`, `Stop(unload_s; tag = :unload)`.
- **Buses and trains:** one vehicle per run, a fixed task list of
  `DriveTo(stop_link)` + `Stop(dwell; tag = :stop)`; board and alight in
  `on_arrival`/`on_stop_end`, `Retire()` at the end of the run.
- **Emergency vehicles:** a priority vehicle type; the dispatcher's
  `tick!` picks the nearest idle unit and pokes it, and `reroute!`
  redirects a returning unit to a new call.

The example is also a test in `test/test_controllers.jl`.
