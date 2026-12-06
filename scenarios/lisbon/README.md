# Lisbon scenario

Input data for simulating the municipality of Lisboa (24 parishes) with
DyadAgents. Coordinates are ETRS89 / PT-TM06 (EPSG:3763) metres, with WGS84
`lon`/`lat` alongside.

| Path | What | Source, licence |
|---|---|---|
| `network/nodes.csv.gz`, `network/links.csv.gz` | Road network plus Metro rail subnetwork, engine CSV format (`docs/formats.md`) | OSM, ODbL |
| `network/gateways.csv` | Entry/exit link pair for each of the 6 city gateways | OSM, ODbL |
| `waste/facilities.csv` | Treatment plants, depots, ecocentres (13) | OSM (ODbL) and CML (CC0) |
| `waste/bins.csv` | CML recycling points (3,951) | CML Amb_Reciclagem, CC0 |
| `services/hospitals.csv`, `services/fire_stations.csv` | Hospitals (31, with curated ED column) and fire stations (20) | OSM, ODbL |
| `lisbon.jl` | `load_lisbon_network()`, `load_lisbon_transit(; net, service_date)`, `load_lisbon_facilities(net)` | |
| `fetch_gtfs.jl` | Downloads the Metro and Carris GTFS feeds into `gtfs/` | |
| `build/` | Scripts that rebuild every committed file from raw downloads | |

See `ATTRIBUTION.md` for credits.

## Network

- **Road**: OSM drive network for the municipality plus a 1 km buffer,
  largest strongly connected component, simplified (18,711 nodes, 38,055
  directed links). Links allow `car;truck;bus;taxi;freight;emergency`, and
  `walk` except on motorways, trunks (grade-separated in Lisbon) and the
  51 `highway=virtual` turnaround links that close cut motorway ends
  outside the city. Speeds come from OSM `maxspeed`, lanes from `lanes`
  (halved on two-way roads), otherwise class defaults; capacity is lanes ×
  a per-class value per lane.
- **Metro**: 50 station nodes (`metro_<name>`) and 104 `rail`-only links
  (`rail_<line>_<from>_<to>`), one per direction between consecutive
  stations of the Azul, Amarela, Verde and Vermelha lines. Lengths are
  measured along the OSM track geometry. Interchanges share one node. Each
  station has a `walk` link to and from its nearest walkable road node.
- Extra link columns: `highway`, `osm_way_id`, `oneway`, `name`, `ref`,
  `crosses_boundary` (`entry`/`exit` for links crossing the municipal
  boundary). Extra node column: `parish` (id from the parish polygons,
  empty outside the city). The engine ignores them.
- Gateways (`gateway_id` matches dyad-city's `mobility.gateways[].id`):
  Ponte 25 de Abril, Ponte Vasco da Gama (IC2 proxy), A1, A5, IC19, A8
  (Eixo Norte-Sul proxy).

Waste and service points carry `link` (nearest road link a vehicle can stop
on: not motorway, trunk or virtual), `snap_m` (distance to it) and `parish`.
Two Valorsul plants lie outside the network (São João da Talha, São Brás);
they snap to the nearest edge link with `snap_m` of about 2.7 km.

## Public transport (GTFS, not committed)

The Metro de Lisboa and Carris feeds are published openly but carry no
licence, so neither the feeds nor tabular data derived from them is in
the repository; only rendered figures of the simulated vehicles are (see
`ATTRIBUTION.md`). Fetch them locally:

```sh
julia scenarios/lisbon/fetch_gtfs.jl          # both, or name one: metro | carris
```

They land in `scenarios/lisbon/gtfs/{metro,carris}/gtfs.zip` (gitignored).
Then:

```julia
using DyadAgents, Dates
include("scenarios/lisbon/lisbon.jl")
net = load_lisbon_network()
pt = load_lisbon_transit(; net, service_date = Date(2026, 12, 9))  # (metro = ..., carris = ...)
```

Metro stops snap to the rail station nodes; Carris bus and tram stops snap
to road nodes with `bus` links. Carris codes its tram lines (12E, 15E, 18E,
24E, 25E, 28E, …) as buses (`route_type` 3), so they import as `:bus`. The
Carris feed covers about two weeks; re-download for later dates.

## Rebuilding

The build needs Python 3.9+ with `build/requirements.txt`:

```sh
python3 -m venv .venv && .venv/bin/pip install -r scenarios/lisbon/build/requirements.txt
PYTHON=.venv/bin/python scenarios/lisbon/build/build.sh --fetch
```

`--fetch` downloads the raw OSM extracts (Overpass) and CML layers into
`build/raw/` (gitignored, about 35 MB); without it the build reuses them.
Set `LISBON_RAW` to read raw data from elsewhere. Steps:

1. `fetch_osm.py`, `fetch_cml_recycling.py`: raw downloads.
2. `build_network.py`: road graph (osmnx), turnaround links, SCC,
   simplification, Metro links from OSM `route=subway` relations; writes
   `network/*.csv.gz` and `build/work/road_links.pkl`.
3. `gateways.py`: picks the gateway links.
4. `waste_services.py`: facilities, bins, hospitals, fire stations, snapped
   to links.

Given the same raw files the output is byte-identical. A fresh `--fetch`
gets current OSM data, so link ids (row numbers) change; the gateway and
facility link ids are recomputed in the same run.

`build/geo/` holds the municipality and parish polygons (OSM, ODbL) used
for clipping and parish lookup, copied from dyad-city's `assets/`.
