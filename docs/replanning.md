# Scoring and replanning

DyadAgents reproduces MATSim's co-evolutionary loop: every person keeps a
small memory of daily plans, executes one per iteration in a fresh
[`QSim`](../src/qsim.jl), scores it from the event stream, and then either
picks another remembered plan or invents a new one. Over the iterations
the population drifts towards a stochastic user equilibrium.

```julia
using DyadAgents, StableRNGs
sc = Scenario(net, pop; config = ReplanningConfig(), sim = SimConfig(), scoring = ScoringParams())
stats = iterate!(sc; iterations = 100, rng = StableRNG(1),
                 on_iteration = (s, sc) -> println(s.iteration, " ", s.avg_executed))
```

`stats` holds one named tuple per iteration (MATSim's *scorestats* plus a
few extras): `avg_executed`, `avg_best`, `avg_worst`, `avg_average`,
`mode_shares` (mode → share of completed legs), `mean_travel_time` (s per
completed leg), `stuck` and `legs`.

## Scoring (`src/scoring.jl`)

Charypar–Nagel utility, as in MATSim's `CharyparNagelScoringFunction`.
Rates are in utils per hour, like MATSim's config.

| Term | Formula | Default |
|---|---|---|
| performing | `β_perf · t_typ · ln(dur / t₀)` for `dur ≥ t₀`, linear with the slope at `t₀` below | `β_perf = +6` |
| zero-utility duration `t₀` | `:uniform`: `t_typ · exp(−10 h / (p · t_typ))`; `:relative`: `t_typ · exp(−1/p)` | `:uniform`, `p = 1` |
| late arrival | `β_late · (start − latest_start_time)` | `−18` |
| early departure, too short | `β_early · (earliest_end − end)`, `β_early · (min_dur − dur)` | `0` |
| waiting before opening | `β_waiting · (opening − arrival)` | `0` |
| leg | `constant + β_trav · h + β_distance · m + utility_of_money · monetary_distance_rate · m` | `β_trav = −6` for every mode |
| stuck | `24 h · min(β_late, β_early, β_waiting, β_trav…)` | `−432` |

Only time inside an activity's opening hours counts as performed. The day
runs from `day_start = 0` to `day_end = 24 h`: when the first and last
activities share a type they form one overnight activity from the last
arrival to `first end + 24 h` (opening times ignored); otherwise the first
is performed from midnight and the last until midnight.

Default activity types: `home` (12 h), `work` (8 h, open 07–18, latest
start 09:00), `education` (6 h, 08–18, latest start 09:00), `shop` (1 h,
08–20), `leisure` (2 h), `other` (1 h). Unknown types and modes fall back
to `:other`.

`ScoringFunction(net, pop; params, sim_config)` is an event handler. It
uses `ActivityStart/End`, `PersonDeparture/Arrival`, `PersonStuck`, and
`PersonEntersVehicle` + `LinkEnter` for car distance (link lengths of the
links entered); teleported legs get `travel time × teleport speed`.
`score!(pop, scorer; learning_rate)` writes the result into each selected
plan.

`beta_trav_modifier = (mode, t) -> Δβ` adds `Δβ` utils/h to the travel
disutility of a leg departing at `t`. The coupling with the city model can
use it to make walking and cycling costlier on hot afternoons.

## Plan memory and strategies (`src/replanning.jl`)

Each person keeps at most `max_plans = 5` plans. A new plan is selected
and the worst other plan is dropped on overflow (unscored first; never the
selected plan): MATSim's `WorstPlanForRemovalSelector`.

| Strategy | Kind | What it does |
|---|---|---|
| `BestScore()` | selector | highest score |
| `ChangeExpBeta(; beta = 1)` | selector | draws a plan uniformly, switches with `min(1, 0.01·exp(β/2 · Δscore))`; stationary shares are logit `∝ exp(β·score)` |
| `SelectRandom()` | selector | uniform |
| `ReRoute()` | innovation | re-routes network legs on the learned `TravelTimes` |
| `TimeAllocationMutator(; range = 1800)` | innovation | shifts activity end times by `U(−range, range)` |
| `SubtourModeChoice(; modes = [:car, :pt])` | innovation | one home-based tour switches all legs to another mode; `:car` only if `has_car(person)` (`"car_avail"` attribute not `false`/`"never"`/`"no"`) |
| `ChangeTripMode(; modes)` | innovation | every leg of the plan switches to another mode |

`ReplanningConfig` holds the weights (default `ChangeExpBeta` 0.8,
`ReRoute` 0.1, `TimeAllocationMutator` 0.05, `SubtourModeChoice` 0.05),
`innovation_off` (default: 80 % of the iterations, after which only
selectors run), `travel_time_alpha` (link travel-time smoothing),
`learning_rate` (score averaging) and the travel-time bins.

## One iteration

1. replan (from the second iteration), one strategy per person;
2. route network legs without a route on the learned travel times;
3. run a fresh `QSim` seeded from the caller's `rng`, with a
   `ScoringFunction` and a `TravelTimeCollector`; persons still travelling
   at `sim.end_time` are scored as stuck;
4. score the selected plans and blend observed link times into
   `scenario.travel_times`.

## Validation

`test/test_replanning.jl` checks hand-derived scores to 1e-9, the
`ChangeExpBeta` switching rule and its logit stationary distribution, plan
memory, and two equilibria:

- **Pigou / Wardrop.** 1200 cars leave every 6 s; the top route has a
  360 veh/h bottleneck (free flow 105 s), the bottom route takes 605 s. The
  test first measures the queue model (top travel time grows by `h − dt`
  per vehicle, `h = 10 s`), then derives the dynamic Wardrop split: top
  users pass the bottleneck back to back and the last one still meets a
  delay of at most `Δ = 500 s`, so `n* = ⌊((N − 1)·dt + Δ)/h⌋ + 1 = 770`
  (64.2 %). With `ChangeExpBeta` 0.95 and `ReRoute` 0.05, 100 iterations
  end within 2 points of it (64.6 %).
- **Mode choice.** Where the car detours 15 km for a 200 m trip, the walk
  share of short trips goes from 0 to ≥ 95 %, long trips stay by car, and
  persons without a car never get one.
