# DyadAgents file formats

These formats are the contract between scenario builders (OSM import,
synthetic population, GTFS) and the engine. Change them only with a version
bump and a note here.

Common rules:

- Units are SI: metres, seconds, metres per second. Capacity is in vehicles
  (PCE) per hour.
- Times are seconds since midnight of the simulated day. They may go past
  86400 for after-midnight activity.
- Coordinates `x`, `y` are metres in one projected CRS per scenario (for
  Lisbon, EPSG:3763). `lon`, `lat` are optional WGS84 degrees.
- Ids in files are strings (external ids). In memory, every object also
  has an internal `Int32` id: its 1-based row position. Events and routes
  in memory use internal ids.

## Network: `nodes.csv` + `links.csv`

Read with `read_network_csv(dir)` and written with `write_network_csv(dir, net)`.

### `nodes.csv`

| column | type | required | meaning |
|---|---|---|---|
| `id` | string | yes | unique node id |
| `x` | float | yes | easting, m |
| `y` | float | yes | northing, m |
| `lon` | float | no | WGS84 longitude, deg (empty = unknown) |
| `lat` | float | no | WGS84 latitude, deg (empty = unknown) |

### `links.csv`

| column | type | required | meaning |
|---|---|---|---|
| `id` | string | yes | unique link id |
| `from` | string | yes | node id at the upstream end |
| `to` | string | yes | node id at the downstream end |
| `length_m` | float > 0 | yes | length, m |
| `freespeed_mps` | float > 0 | yes | free-flow speed, m/s |
| `capacity_vph` | float > 0 | yes | outflow capacity, PCE/h, for the full (100 %) population |
| `lanes` | float > 0 | no (default 1) | lanes; may be fractional |
| `modes` | string | no (default `car`) | allowed modes separated by `;`, from `car truck bus tram rail pt walk bike taxi freight emergency` |

Storage capacity is derived, not stored: `length_m * lanes / 7.5` PCE.
Links are directed; a two-way street is two rows. Parallel links between
the same nodes are allowed.

Example:

```csv
id,from,to,length_m,freespeed_mps,lanes,capacity_vph,modes
a>b,a,b,250.0,13.89,2.0,3600.0,car;bus
b>a,b,a,250.0,13.89,1.0,1800.0,car
```

### MATSim `network.xml`

`read_matsim_network(path)` imports uncompressed MATSim v1/v2 networks:
`length`→`length_m`, `freespeed`→`freespeed_mps`, `permlanes`→`lanes`,
and `capacity` per `capperiod` becomes `capacity_vph`. `train`, `subway`
and `metro` map to `rail`; other unknown modes are dropped with a
warning. Unzip `.xml.gz` first.

## Population: JSON

Read with `read_population_json(path, net)` and written with
`write_population_json(path, pop, net)`. Links are referenced by their
external id, so a population file goes with one network.

```json
{
  "format": "dyadagents-population",
  "version": 1,
  "vehicle_types": [
    {"id": "car", "capacity": 4, "pce": 1.0, "max_speed_mps": null, "length_m": 7.5},
    {"id": "van", "capacity": 2, "pce": 1.5, "max_speed_mps": 25.0, "length_m": 9.0}
  ],
  "vehicles": [{"id": "van1", "type": "van"}],
  "persons": [
    {
      "id": "alice",
      "attributes": {"age": 34, "parish": "Arroios"},
      "vehicles": {"car": "van1"},
      "selected": 1,
      "plans": [
        {
          "score": null,
          "elements": [
            {"kind": "activity", "type": "home", "link": "a>b", "x": 10.0, "y": 0.0,
             "start_time": null, "end_time": 27000.0, "max_duration": null},
            {"kind": "leg", "mode": "car", "route": ["a>b", "b>c"],
             "departure_time": null, "travel_time": null},
            {"kind": "activity", "type": "work", "link": "b>c", "max_duration": 28800.0},
            {"kind": "leg", "mode": "walk", "route": [], "travel_time": 600.0},
            {"kind": "activity", "type": "home", "link": "a>b"}
          ]
        }
      ]
    }
  ]
}
```

Rules:

- `null` or a missing key means undefined (`NaN` in memory). A
  `max_speed_mps` of `null` means no cap. A vehicle type's optional
  `priority` (default `false`) marks emergency vehicles that bypass link
  queues (see `docs/controllers.md`).
- `selected` is the 1-based index of the plan to execute.
- `vehicles` maps a network mode to a vehicle id. A person with no
  vehicle for a network mode gets a private default car in the simulator.
- Plan elements alternate activity, leg, activity, …, and start and end
  with an activity.
- An activity ends at `end_time`, or `start + max_duration`, or the
  earlier of the two. The last activity has neither.
- **Routes** list every link driven, including the previous activity's
  link first and the next activity's link last (MATSim's `links` route). A
  one-link route means both activities are on the same link. The vehicle
  leaves from the end of the first link and arrives at the end of the last
  link, so it crosses the last link in full but not the first.
- Legs of modes the simulator does not drive (anything not in
  `SimConfig.network_modes`) are teleported. They take `travel_time` if it
  is set, otherwise the beeline distance between the activities ×
  `beeline_factor` ÷ the mode's teleport speed.

### MATSim `plans.xml`

`read_matsim_plans(path, net; selected_only = false)` imports uncompressed
MATSim v4–v6 populations: person `<attributes>` (typed by `class`), plans
with `score`/`selected`, `<activity>`/`<act>` (`type`, `link`, `x`, `y`,
`start_time`, `end_time`, `max_dur`) and `<leg>` (`mode`, `dep_time`,
`trav_time`) with `links` routes. Other route types (e.g. `default_pt`)
become empty routes.

## Events: CSV

`write_events_csv(path, log_or_events; network, population)` writes one
row per event:

```csv
time,type,person,vehicle,link,mode,acttype,extra
25200,actend,1,,1,,home,
25200,departure,1,,1,car,,
25200,left link,,1,1,,,
50.5,BinEmptied,,,2,,,bin=7;kg=12.25
```

- `type` is the MATSim event type for core events (`actend`, `actstart`,
  `departure`, `arrival`, `stuckAndAbort`, `entered link`, `left link`,
  `vehicle enters traffic`, `vehicle leaves traffic`,
  `PersonEntersVehicle`, `PersonLeavesVehicle`) and the struct name for
  other events.
- An empty cell means the event has no such field.
- Any other fields go in `extra` as `key=value` pairs joined by `;`.
- Ids are internal unless `network` / `population` are passed, in which case
  link, person and vehicle names are written. Vehicles the simulator
  created by default keep their numeric id.
