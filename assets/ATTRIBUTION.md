# Figures and animation

Made by `scripts/make_showcase.jl` from the output of
`scenarios/lisbon/showcase.jl` (and `scenarios/lisbon/waste/RESULTS.md` for
`waste_strategies.png`). Every number is a simulation output; see the
captions for set-up and caveats.

- Map images (`lisbon_agents_day.*`, `hero_agents.png`,
  `congestion_peak.png`): road network, Metro rail links and the city
  boundary are derived from OpenStreetMap, © OpenStreetMap contributors,
  ODbL 1.0 (https://www.openstreetmap.org/copyright).
- Transit vehicles in the animation (`lisbon_agents_day.*`,
  `hero_agents.png`) and the Metro load figure (`metro_load.png`) are
  simulated from Metro de Lisboa and Carris GTFS timetables; the feeds
  themselves are not redistributed (download with
  `scenarios/lisbon/fetch_gtfs.jl`). No tabular data derived from them is
  committed; see `scenarios/lisbon/ATTRIBUTION.md`.
- Font: Inter (SIL Open Font License), when available locally.
