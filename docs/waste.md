# Waste collection

`src/waste.jl` simulates municipal waste collection in real time. Bins fill
from the people present around them, sensors report their fill, and
refuse trucks drive through the same link queues as the persons' cars,
directed by a collection strategy. The strategy can be fixed nightly
rounds, or a dispatcher that reads the sensors and re-plans as bins fill.

Everything runs inside one [`QSim`](../src/qsim.jl) through the controller
API (`docs/controllers.md`): a `WasteSystem` is the `VehicleController` of
every truck and ticks every `update_interval` seconds.

```julia
using DyadAgents
net = grid_network(4, 3; spacing_m = 400)
links = Int32[1, 5, 9, 13]
bins = [Bin("b$i", l; capacity_l = 1100) for (i, l) in enumerate(links)]
trucks = [Truck("t1"; depot = 2, unload = 20)]                 # night shift 21:00–05:00
gen = ProfileGeneration(links, fill(40.0, 4))                    # 40 residents per link
sys = WasteSystem(net, bins, trucks; generation = gen, strategy = ThresholdDispatch())
sim = QSim(net, Population())
add_waste_system!(sim, sys)
stats = subscribe!(sim.bus, WasteStats(sys))
run!(sim; until = 3 * 86400)
waste_summary(stats, 3 * 86400)      # truck_km, truck_hours, overflow_bin_hours, co2_kg, …
```

## Bins and sensors

`Bin(name, link; fraction, capacity_l = 1100, density = 0.12, capacity_kg, fill, parish, x, y, sensor)`

- **Capacity.** `capacity_kg` is `capacity_l × density` unless given. At
  0.12 kg/L, a 1,100 L container holds 132 kg of loose residual waste.
- **Fill.** `fill` is in kg and never exceeds the capacity. Waste that
  arrives when the bin is full goes to `overflow_kg` (litter around the
  bin). Trucks never collect it.
- **Overflow.** A bin overflows from its first spilled kilogram until it
  is emptied. `overflow_s` adds up how long that lasted.
- **Fractions.** `fraction` is one of `:mixed`, `:paper`, `:plastic`,
  `:glass`, `:organic`. Trucks collect a single fraction.

`BinSensor(; period = 900, noise = 0.03, step = 0.05, fail_rate = 0, min_window = 3h, prior_rate = 0, offset = 0)`

- **Reports.** Every `period` seconds, starting at `offset`, the sensor
  reports the fill fraction. It adds Gaussian noise of σ `noise`, rounds
  to multiples of `step` and clamps the result to [0, 1].
- **Failures.** A sensor fails at `fail_rate` failures per second. A
  failed sensor stops reporting until a truck services the bin.
- **Forecast.** The dispatcher sees only the reports. It forecasts the
  fill as the last reading plus `rate × elapsed` (`forecast_fill(bin, t)`).
  `rate` is the least-squares slope of the readings since the last
  service, blended with `prior_rate` by weight `span / 1 day`. At each
  service the truck weighs the bin, and `prior_rate` becomes the bin's
  average rate over the cycle just ended. The blend stops a few
  evening-peak hours from passing for the daily rate.

## Waste generation

`generate!(f, generation, t)` reports the waste produced on each link
since the last call, as calls `f(link, kg)`. The system splits that waste
by fraction (`shares`, default all `:mixed`). It drops each part into the
least full bin among those on the link and its `k_nearest` (3) nearest
others of the fraction. If all of them are full, the rest overflows.

**`PresenceGeneration(net, pop; weights, rate, scale, links)`**: waste
from the people who are there.

- **Presence.** It is an event handler: `ActivityStart` and `ActivityEnd`
  keep a count of the persons at activities on each link. Persons start
  at the first activity of their plan. Persons travelling produce nothing.
- **Rate.** A link produces `rate × scale × Σ weights[type]` kg/s.
  `DEFAULT_ACTIVITY_WEIGHTS`: home 1, shop 0.4, work 0.3, leisure 0.3,
  errand 0.3, school 0.2. `scale` is `1 / sample`.
- **Counted links.** Only links with `links[l] == true` produce waste. In
  Lisbon this mask is the in-city links, so in-commuters' homes count for
  nothing.
- **Calibration.** `calibrate!(gen, kg_per_day; person_seconds)` sets
  `rate` so that a day with `person_seconds[type]` produces `kg_per_day`
  (`presence_rate` is the pure formula). `gen.ps_type` records the
  person-seconds seen so far. Calibrate on a one-day run, as the Lisbon
  demo does.

**`ProfileGeneration(links, population; kg_per_capita_day, amplitude = 0.5, t_peak = 20h)`**:
dyad-city's diurnal formula, for runs without persons:

    m(t) = P · kg / 86400 · (1 + a · cos(2π (t − t_peak) / 86400))

It is integrated exactly between calls (`profile_kg`), so any whole day
gives `P · kg`.

## Trucks

`Truck(name; depot, unload, fraction, capacity_kg = 10_000, service_s = 45, unload_s = 900, unload_extra_m = 0, shifts = [(21h, 29h)], max_shift_s = 8h, full_fraction = 0.95, vehicle_type = waste_truck_type())`

- **Vehicle.** `waste_truck_type(; pce = 2.5)` is a `:truck` with a speed
  cap of 80 km/h. In a population sample of fraction f, use `pce = 2.5f`.
- **Shifts.** Daily windows `(start, end)` in seconds since midnight;
  `end` may pass midnight. A truck is parked at its depot outside its
  shifts and logs no hours.
- **Service.** Each bin takes `service_s` seconds: the truck stops at the
  end of the bin's link, off the lane. When the bin holds more than the
  truck has room for, the truck takes what fits, goes to unload, and
  comes back for the rest.
- **Unload.** The truck unloads at `unload` once `full_fraction` of its
  capacity is used, and at the end of its work. For a plant off the
  network, use the nearest link and put the transfer in `unload_s`
  (time) and `unload_extra_m` (distance, both ways; counted in truck-km).
- **Shift end.** Before each bin the truck checks that it can serve the
  bin, unload and reach the depot `slack` seconds before its shift ends.
  If it can't, it drops the rest of its route (`:round_cut`) and heads
  home. A truck that arrives after the end anyway is flagged
  (`:shift_end` with `late = true`).

## Strategies

| Strategy | Picks bins | Routes |
|---|---|---|
| `FixedRounds(; rounds)` | all of the truck's round, every shift | `fixed_rounds`: per sector, a nearest-neighbour tour of all bins from the depot, 2-opt'ed on network travel times, cut into one contiguous piece per truck of equal expected work |
| `ThresholdDispatch(; threshold = 0.75, lookahead = 2h, interval = 600, min_revisit = 4h)` | `forecast_fill(b, t + lookahead) ≥ threshold` | see below |
| `PredictiveDispatch(; overflow_level = 0.95, margin = 4h, opportunistic = 0.5, max_detour_s = 120, interval = 600, min_revisit = 4h)` | forecast reaches `overflow_level` before the sector's next shift start + `margin`; plus bins ≥ `opportunistic` within `max_detour_s` of a planned route | see below |

How the dispatch strategies route:

- **When they plan.** Every `interval` seconds, at each shift start, and
  whenever a truck runs out of work.
- **Shift start.** Trucks waiting together at the depot share the
  selected bins by **Clarke–Wright savings** (`savings_routes`). Each
  trip runs depot → bins → unload, respecting truck capacity (forecast kg)
  and the time left in the shift.
- **Later.** Bins that cross the threshold go to their **cheapest feasible
  insertion** in any truck's route. The candidate that adds the least time
  is taken first. A truck with no route builds a new trip the same way,
  starting where it stands.
- **Every change** is followed by 2-opt.
- **Travel times.** Costs come from `router(sim)` and `travel_times(sim)`,
  so congestion shapes the plans. A sector's matrix is computed at first
  use in each `plan_bucket` slot of the day and cached.
- **Waiting.** A partly loaded truck with nothing to do waits where it is
  for up to `max_wait` seconds (`WasteSystem` option, default 1800), then
  parks at the depot still loaded. It unloads when full or at the end of
  its shift, leaving in time to be back `slack` seconds before it ends.

`Sector(name, bins, trucks)` groups bins and trucks; a truck only serves
its sector. The default is one sector per fraction. The Lisbon demo uses
one per parish.

The CVRP pieces are exported for reuse and testing:

- `nearest_neighbour_tour(D, start, nodes)`
- `two_opt!(seq, D)`: fixed ends, asymmetric costs, O(1) move evaluation
  via prefix sums
- `savings_routes(D, demand, capacity; start, finish, max_cost, service)`
- `path_cost(D, seq)`
- `travel_matrix(router, links, t; travel_times)`

## Events and KPIs

The system reports `ControllerEvent`s (`vehicle = 0` for bin events):

| kind | data |
|---|---|
| `:bin_emptied` | `bin, kg, fill` (fraction before), `partial` |
| `:bin_overflow_start` / `:bin_overflow_end` | `bin` / `bin, seconds` |
| `:truck_full` | `kg` |
| `:truck_unload` | `kg, extra_m` |
| `:truck_out` / `:truck_in` | – / `seconds` away from the depot |
| `:shift_start` / `:shift_end` | `shift_end` / `late` |
| `:round_cut` | `bins_left` |
| `:waste_sample` (every `sample_interval`, 900 s) | `initial, generated, in_bins, overflowed, in_trucks, delivered, overflowing, trucks_out` |

The mass balance holds exactly:
`initial + generated = in_bins + overflowed + in_trucks + delivered`
(`initial` is in every sample too).

`WasteStats(sys; co2_kg_per_km = 1.3)` (subscribe it to `sim.bus` after
`add_waste_system!`) adds up truck-km from the trucks' `LinkEnter` events
plus unload transfers, truck-hours (`:truck_out` to `:truck_in`), bins
serviced, mean fill at service, overflow bin-hours and kg, CO₂, unloads,
late shifts and cut rounds.

- `waste_summary(stats, t_end)`: the KPIs as a `NamedTuple`.
- `parish_summary(stats, t_end)`: one row per parish.
- `stats.series`: the 15-minute samples.
- `write_waste_csv(dir, stats, t_end; prefix)`: writes all three.

## Lisbon

`scenarios/lisbon/waste_demo.jl` runs the 10 % synthetic population for
several days, together with 13,645 estimated mixed-waste containers and a
fleet from Polo dos Olivais that unloads at Valorsul. It compares fixed
rounds with the dispatch strategies. Results and assumptions are in
`scenarios/lisbon/waste/RESULTS.md`.

## Simplifications

- Bins are emptied at the end of their link; containers on the same link
  are separate stops with zero driving between them.
- Generation is credited to bins when the system ticks
  (`update_interval`), so overflow times have that resolution.
- Matrices for planning are frozen per `plan_bucket`; the truck's own
  decision before each bin uses a fresh time-dependent shortest path.
- `PresenceGeneration` charges waste where people are; it doesn't model
  people carrying waste to a bin on their way.
- Overflowed waste is lost to the street; crews don't pick it up.
