# Lisbon synthetic population

`lisbon_10pct.json.gz` is a 10 % sample (86,821 persons) of a synthetic
weekday population of Lisbon in the DyadAgents population format
(`docs/formats.md`). It goes with the Lisbon road network: activity links
and gateway links are referenced by OSM-derived link id. Pair it with
`SimConfig(flow_capacity_factor = 0.1, storage_capacity_factor = 0.1)`.
Routes are empty; run routing before simulating car legs.

`summary.md` has the full-population numbers and the comparison with
dyad-city.

## Rebuild

```sh
DYADAGENTS_LISBON_NETWORK=scenarios/lisbon/network \
DYADCITY_DIR=../dyad-city \
julia --project=. scenarios/lisbon/population/build_population.jl
```

- `DYADAGENTS_LISBON_NETWORK`: folder with `nodes.csv[.gz]` (needs a
  `parish` column), `links.csv[.gz]` (needs `highway` and
  `crosses_boundary`) and `gateways.csv`. Defaults to `../network`.
- `DYADCITY_DIR`: a dyad-city checkout. The script reads
  `data/lisbon.json` and `results/parish_summary.csv`.
- `SAMPLE`: the sample fraction written to disk (default `0.1`).

The script writes the `.gz` itself (`write_population_json`), and
`read_population_json` reads it directly. Seed 20171; the output is
deterministic for a given network and dyad-city data.

## Method

The generic generator is `generate_population` in `src/synthpop.jl`. This
section covers only the Lisbon inputs.

- **Zones** are the 24 parishes of `data/lisbon.json`, with these inputs:
  - `population`, `households` and `jobs`;
  - workers = `f_out × population`. dyad-city scales `f_out` so that the
    city sums to jobs − in-commuters = 237,393. INE `resident_employed`
    gives 240,103.
- **Links** belong to a parish by their upstream node's `parish`. These
  links are left out: motorway, trunk, virtual, boundary-crossing and
  gateway links, and every link that does not allow both car and walk
  (subway tracks, footways), so every activity can be reached by car and
  on foot (`SynthPopConfig(activity_modes = [:car, :walk])`). In-commuters
  still start and end on their gateway links. The candidate pools are weighted by link length:
  - home: residential, living_street and unclassified roads;
  - work: primary, secondary, tertiary (including their `_link` roads),
    unclassified and service roads. Parish jobs set the attraction of
    the gravity model;
  - shop: primary, secondary and tertiary roads;
  - leisure: every link that is not excluded.
- **Gateways** come from `gateways.csv`, with the persons per day from
  `mobility.gateways[].inflow_daily` (322,407 in total). In-commuters go to
  work in a parish in proportion to the jobs left after the expected
  resident flows.
- **Mean commute distance target** is 4.35 km beeline. It is built from
  three IMOB 2017 figures:
  - Lisbon intramunicipal trips average 4.2 km;
  - AML work trips are 14.8 / 11.0 times longer than the average trip;
  - dividing by 1.3 turns the route distance into a beeline distance.

  `calibrate_gravity!` fits β on the zone model. The script then corrects
  the target once using the distance realised from the links. Result:
  β = 3.5e-5 /m and a realised mean of 4.36 km.
- **Mode shares** use the IMOB 2017 figures for residents of Lisboa
  municipality, all trips:

  | mode | share | how it was derived |
  |---|---:|---|
  | car (driver) | 35.2 % | car 45.1 % (Figura 109), split driver : passenger as in the AML, 46.0 : 13.0 |
  | ride (car passenger) | 9.9 % | as above |
  | walk | 30.0 % | walk + bike "above 30 %" for Lisboa; this is the lower bound |
  | bike | 0.5 % | the AML bike share |
  | pt | 24.4 % | the remainder, including motorcycle and taxi (about 2 % in the AML) |

  Starting from distance-band priors (≤1, ≤2.5, ≤5, ≤8 km, longer),
  `fit_mode_priors` rescales them so that the resident leg shares hit
  these targets. The fitted bands are in `summary.md`.
  - **In-commuters** use the AML split of motorised trips (p. 103):
    car driver 60.8 %, passenger 17.1 %, public transport 20.0 %
    (normalised).
  - **Car availability** is 0.6 per person. This is an assumption: IMOB
    publishes no per-person figure for Lisboa. The choice of car is
    conditioned on it, so it changes who drives but not the shares.
- **Times** use the generator defaults:
  - work start N(8:30, 45 min) and work duration N(8.5 h, 1 h);
  - 30 % of workers and 50 % of non-workers make one secondary activity
    (shop, leisure, school or errand), lasting N(1 h, 30 min).

## Sources

- INE (2018), *Mobilidade e funcionalidade do território nas Áreas
  Metropolitanas do Porto e de Lisboa: 2017* (Inquérito à Mobilidade,
  IMob 2017). Copy used:
  <https://www.tmlmobilidade.pt/wp-content/uploads/2022/06/IMOB_2017A.pdf>.
  Figures used:
  - pp. 9–10 (AML trip distances);
  - p. 102 (AML modal split, Figura 108);
  - p. 103 (motorised split; Lisboa car share 45.1 %, soft modes above 30 %);
  - p. 121 (Lisboa intramunicipal distance, 4.2 km).
- dyad-city `data/lisbon.json`: INE Censos 2021 population and households,
  estimated jobs, `f_out`, and the gateway inflows.
- Road network: © OpenStreetMap contributors, ODbL 1.0.

## Known simplifications

- All resident workers work inside the city, as in dyad-city. There are
  no out-commuters to the suburbs.
- Each tour uses one mode, chosen from the beeline distance to its first
  destination.
- No households, ages or schools are modelled. A `school` activity is a
  secondary activity placed on work links.
