# Attribution and licences: Lisbon scenario data

| Files | Source | Licence / credit |
|---|---|---|
| `network/nodes.csv.gz`, `network/links.csv.gz`, `network/gateways.csv` | OpenStreetMap via the Overpass API, fetched 2026-12-06: `highway=*` drive ways and `route=subway` relations 370761, 371021, 371080, 371084, 7734159–7734162 with their stop nodes | © OpenStreetMap contributors, **ODbL 1.0** (https://www.openstreetmap.org/copyright). These files are derived databases and stay under ODbL. |
| `services/hospitals.csv`, `services/fire_stations.csv` | OpenStreetMap `amenity=hospital`, `healthcare=hospital`, `amenity=fire_station`, fetched 2026-12-06. The `emergency_department` column is curated from general knowledge and not checked against an official SNS list | © OpenStreetMap contributors, ODbL 1.0 |
| `waste/facilities.csv` | Rows with `source` "OSM …": OpenStreetMap. Rows with `source` "CML Amb_Reciclagem …": Câmara Municipal de Lisboa | OSM rows: ODbL 1.0. CML rows: CC0 |
| `waste/bins.csv` | Câmara Municipal de Lisboa, ArcGIS FeatureServer `Amb_Reciclagem` (https://services.arcgis.com/1dSrzEWVQn5kHHyK/arcgis/rest/services/Amb_Reciclagem/FeatureServer), fetched 2026-12-06. The `link` and `parish` columns are joined from OSM data | Points: **CC0** per the item metadata ("cartografia não homologada"); credit "Câmara Municipal de Lisboa" requested. Joined OSM columns: ODbL 1.0 |
| `build/geo/lisbon_municipality.geojson`, `build/geo/lisbon_parishes.geojson` | OpenStreetMap `boundary=administrative` relations (Lisboa 5400890; the 24 freguesias), from dyad-city `assets/` | © OpenStreetMap contributors, ODbL 1.0 |

## Not included

Metro de Lisboa GTFS (https://www.metrolisboa.pt/google_transit/googleTransit.zip)
and Carris GTFS (https://gateway.carris.pt/gateway/gtfs/api/v2.8/GTFS) are
published by the operators with no stated licence ("public, which does not
mean free"). `fetch_gtfs.jl` downloads them for local use. Neither the
feeds nor tabular data derived from them (stops, timetables, loads,
boardings) are committed. The Metro rail links are built from OSM, not
from the GTFS.

Transit vehicles in the animation and the Metro load figure in `assets/`
are simulated from Metro de Lisboa and Carris GTFS timetables; the feeds
themselves are not redistributed (download with
`scenarios/lisbon/fetch_gtfs.jl`). Those rendered images are the only
committed material derived from the feeds.
