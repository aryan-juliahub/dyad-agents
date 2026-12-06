"""Build the Lisbon network: OSM drive network plus a rail-only Metro subnetwork.

Writes network/nodes.csv.gz and network/links.csv.gz in the engine's CSV
format (docs/formats.md) and work/road_links.pkl (link geometries, for snapping).
"""
import json, math, re, unicodedata
import networkx as nx, numpy as np, osmnx as ox, geopandas as gpd, pandas as pd
from shapely.geometry import LineString
from common import MUNICIPALITY, PARISHES, CRS, GZIP, raw, out, work

SPEED = dict(motorway=33.3, trunk=22.2, primary=13.9, secondary=13.9, tertiary=11.1,
             unclassified=8.3, residential=8.3, living_street=2.8, service=5.6, virtual=13.9)
LANES = dict(motorway=3, trunk=2, primary=2, secondary=1, tertiary=1, unclassified=1,
             residential=1, living_street=1, service=1)
CAP_LANE = dict(motorway=2000, trunk=1800, primary=1200, secondary=1000, tertiary=800,
                unclassified=600, residential=600, living_street=300, service=300, virtual=4000)
RANK = ["motorway", "trunk", "primary", "secondary", "tertiary", "unclassified",
        "residential", "living_street", "service", "virtual"]
DRIVE_MODES = "car;truck;bus;taxi;freight;emergency"
# Lisbon's trunks are grade-separated urban motorways, so no walking on them.
NO_WALK = ("motorway", "trunk", "virtual")

RAIL_SPEED = 16.7     # m/s line speed between stations
RAIL_CAPACITY = 30.0  # trains per hour (2 min minimum headway)
WALK_SPEED = 1.33
WALK_CAPACITY = 10000.0
STOP_ROLES = ("stop", "stop_entry_only", "stop_exit_only")


def base_class(h):
    return h.replace("_link", "")


def pick_class(h):
    hs = h if isinstance(h, list) else [h]
    return min(hs, key=lambda x: (RANK.index(base_class(x)) if base_class(x) in RANK else 99, x))


def parse_num(v, kmh=False):
    vals = v if isinstance(v, list) else [v]
    found = []
    for x in vals:
        if x is None or (isinstance(x, float) and math.isnan(x)):
            continue
        for part in re.split(r"[;|]", str(x)):
            m = re.search(r"(\d+(\.\d+)?)", part)
            if m:
                n = float(m.group(1))
                if kmh and "mph" in part:
                    n *= 1.609
                found.append(n)
    return min(found) if found else None


def first(v):
    """osmnx merges attributes of simplified chains into unordered lists; pick the smallest."""
    return min(v, key=str) if isinstance(v, list) else v


def slug(name):
    s = unicodedata.normalize("NFKD", name).encode("ascii", "ignore").decode()
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


def road_graph():
    G = ox.graph._create_graph([json.load(open(raw("osm", "roads_drive.json")))], bidirectional=False)
    if not all("length" in d for _, _, d in G.edges(data=True)):
        G = ox.distance.add_edge_lengths(G)
    print("raw graph", G.number_of_nodes(), G.number_of_edges())
    # Virtual turnarounds: a one-way sink outside the city joins the nearest
    # one-way source outside the city within 250 m, so cut motorways survive the SCC.
    muni = gpd.read_file(MUNICIPALITY).to_crs(CRS).union_all()
    xy = gpd.GeoSeries(gpd.points_from_xy([G.nodes[n]["x"] for n in G], [G.nodes[n]["y"] for n in G]),
                       crs=4326).to_crs(CRS)
    P = {n: (p.x, p.y) for n, p in zip(G.nodes, xy)}
    outside = {n for n, p in zip(G.nodes, xy) if not muni.contains(p)}
    sinks = [n for n in outside if G.out_degree(n) == 0 and G.in_degree(n) > 0]
    sources = [n for n in outside if G.in_degree(n) == 0 and G.out_degree(n) > 0]
    src_xy = np.array([P[n] for n in sources]) if sources else np.zeros((0, 2))
    nvirt = 0
    for s_ in sinks:
        if not len(src_xy):
            break
        d = np.hypot(*(src_xy - np.array(P[s_])).T)
        k = int(d.argmin())
        if d[k] <= 250:
            G.add_edge(s_, sources[k], highway="virtual", length=float(max(d[k], 1.0)), oneway=True, osmid=-1)
            G.nodes[s_]["gw"] = 1
            G.nodes[sources[k]]["gw"] = 1
            nvirt += 1
    print("virtual turnaround links", nvirt, "of", len(sinks), "outside sinks")
    G = ox.truncate.largest_component(G, strongly=True)
    G = ox.simplify_graph(G, node_attrs_include=["gw"])
    G = ox.truncate.largest_component(G, strongly=True)
    print("simplified SCC", G.number_of_nodes(), G.number_of_edges())
    return G


def with_parish(df):
    g = gpd.GeoDataFrame(df, geometry=gpd.points_from_xy(df.lon, df.lat), crs=4326)
    par = gpd.read_file(PARISHES)[["id", "geometry"]].rename(columns={"id": "parish"})
    j = gpd.sjoin(g, par, how="left", predicate="within")
    return j.groupby(level=0)["parish"].first().fillna("").values


def road_tables(G):
    nodes = pd.DataFrame([(str(n), d["x"], d["y"]) for n, d in G.nodes(data=True)], columns=["id", "lon", "lat"])
    proj = gpd.GeoSeries(gpd.points_from_xy(nodes.lon, nodes.lat), crs=4326).to_crs(CRS)
    nodes["x"] = proj.x.round(2).values
    nodes["y"] = proj.y.round(2).values
    nodes["parish"] = with_parish(nodes)
    muni = gpd.read_file(MUNICIPALITY).to_crs(4326).union_all()
    inside = dict(zip(nodes.id, gpd.GeoSeries(gpd.points_from_xy(nodes.lon, nodes.lat), crs=4326).within(muni)))

    rows, geoms = [], []
    for i, (u, v, d) in enumerate(G.edges(data=True)):
        u, v = str(u), str(v)
        cls = pick_class(d.get("highway", "residential"))
        bc = base_class(cls)
        sp = parse_num(d.get("maxspeed"), kmh=True)
        fs = round(sp / 3.6, 1) if sp else SPEED.get(bc, 8.3)
        ln = parse_num(d.get("lanes"))
        oneway = d.get("oneway") in (True, "yes", "True")
        if ln:
            lanes = ln if oneway else max(1, math.floor(ln / 2))
        else:
            lanes = 1 if cls.endswith("_link") else LANES.get(bc, 1)
        lanes = int(max(1, lanes))
        name, ref = first(d.get("name", "")), first(d.get("ref", ""))
        rows.append(dict(id=str(i), **{"from": u, "to": v}, length_m=round(d["length"], 1), freespeed_mps=fs,
                         lanes=lanes, capacity_vph=CAP_LANE.get(bc, 600) * lanes,
                         modes=DRIVE_MODES if bc in NO_WALK else DRIVE_MODES + ";walk",
                         highway=cls, osm_way_id=first(d.get("osmid")), oneway=oneway,
                         name=name if isinstance(name, str) else "", ref=ref if isinstance(ref, str) else "",
                         crosses_boundary=("entry" if (not inside[u] and inside[v]) else
                                           "exit" if (inside[u] and not inside[v]) else "")))
        geoms.append(d.get("geometry") or LineString([(G.nodes[int(u)]["x"], G.nodes[int(u)]["y"]),
                                                      (G.nodes[int(v)]["x"], G.nodes[int(v)]["y"])]))
    links = pd.DataFrame(rows)
    lg = gpd.GeoDataFrame(links[["id", "highway", "modes"]].copy(), geometry=geoms, crs=4326).to_crs(CRS)
    print("road nodes", len(nodes), "inside municipality", sum(inside.values()),
          "with parish", (nodes.parish != "").sum())
    print("road links", len(links), "boundary-crossing", (links.crosses_boundary != "").sum())
    return nodes, links, lg


def metro_tables(road_nodes, road_links):
    """Rail-only links between consecutive Metro stations of each line, both
    directions, with lengths measured along the OSM track geometry."""
    els = json.load(open(raw("osm", "metro.json")))["elements"]
    N = {e["id"]: e for e in els if e["type"] == "node"}
    W = {e["id"]: e for e in els if e["type"] == "way"}
    rels = sorted((e for e in els if e["type"] == "relation"), key=lambda e: e["id"])
    to_xy = lambda lon, lat: gpd.GeoSeries(gpd.points_from_xy(lon, lat), crs=4326).to_crs(CRS)

    pos = {}
    for r in rels:
        for m in r["members"]:
            if m["type"] == "node" and m["role"] in STOP_ROLES:
                n = N[m["ref"]]
                pos.setdefault(n["tags"]["name"], []).append((n["lon"], n["lat"]))
    st = pd.DataFrame([(nm, np.mean([p[0] for p in ps]), np.mean([p[1] for p in ps])) for nm, ps in sorted(pos.items())],
                      columns=["name", "lon", "lat"])
    st["id"] = "metro_" + st.name.map(slug)
    sxy = to_xy(st.lon, st.lat)
    st["x"], st["y"] = sxy.x.round(2).values, sxy.y.round(2).values
    st["parish"] = with_parish(st)
    sid = dict(zip(st.name, st.id))

    links, seen = [], set()
    for r in rels:
        ref = r["tags"]["ref"]
        if ref in seen:  # one relation per line; the reverse direction is mirrored
            continue
        seen.add(ref)
        T = nx.Graph()
        for m in r["members"]:
            if m["type"] == "way" and m["ref"] in W:
                nds = W[m["ref"]]["nodes"]
                pts = to_xy([N[k]["lon"] for k in nds], [N[k]["lat"] for k in nds])
                for a, b, pa, pb in zip(nds, nds[1:], pts, pts[1:]):
                    T.add_edge(a, b, w=pa.distance(pb))
        tn = list(T.nodes)
        txy = to_xy([N[k]["lon"] for k in tn], [N[k]["lat"] for k in tn])
        stops = [N[m["ref"]] for m in r["members"] if m["type"] == "node" and m["role"] in STOP_ROLES]

        def on_track(n):
            if n["id"] in T:
                return n["id"]
            p = to_xy([n["lon"]], [n["lat"]]).iloc[0]
            return tn[int(np.argmin(txy.distance(p).values))]

        for a, b in zip(stops, stops[1:]):
            na, nb = a["tags"]["name"], b["tags"]["name"]
            pa, pb = to_xy([a["lon"], b["lon"]], [a["lat"], b["lat"]])
            beeline = pa.distance(pb)
            try:
                L = nx.shortest_path_length(T, on_track(a), on_track(b), weight="w")
            except nx.NetworkXNoPath:
                L = 1.15 * beeline
            if not (0.95 * beeline <= L <= 2.0 * beeline):
                print(f"  {ref} {na}-{nb}: track {L:.0f} m vs beeline {beeline:.0f} m, using 1.15x beeline")
                L = 1.15 * beeline
            for u, v in ((na, nb), (nb, na)):
                links.append(dict(id=f"rail_{slug(ref)}_{slug(u)}_{slug(v)}", **{"from": sid[u], "to": sid[v]},
                                  length_m=round(L, 1), freespeed_mps=RAIL_SPEED, lanes=1, capacity_vph=RAIL_CAPACITY,
                                  modes="rail", highway="subway", osm_way_id="", oneway=True,
                                  name=f"Linha {ref}", ref=ref, crosses_boundary=""))

    walk_nodes = set(road_links.loc[road_links.modes.str.contains("walk"), "from"]) & \
                 set(road_links.loc[road_links.modes.str.contains("walk"), "to"])
    rn = road_nodes[road_nodes.id.isin(walk_nodes)]
    rxy = rn[["x", "y"]].values
    for s in st.itertuples():
        d = np.hypot(rxy[:, 0] - s.x, rxy[:, 1] - s.y)
        k = int(d.argmin())
        road = rn.id.iloc[k]
        common = dict(length_m=round(max(d[k], 1.0), 1), freespeed_mps=WALK_SPEED, lanes=1, capacity_vph=WALK_CAPACITY,
                      modes="walk", highway="footway", osm_way_id="", oneway=True, name=s.name, ref="",
                      crosses_boundary="")
        links.append(dict(id=f"walk_{s.id}_out", **{"from": s.id, "to": road}, **common))
        links.append(dict(id=f"walk_{s.id}_in", **{"from": road, "to": s.id}, **common))
    rl = pd.DataFrame(links)
    print("metro stations", len(st), "rail links", (rl.modes == "rail").sum(), "walk links", (rl.modes == "walk").sum(),
          "rail km (directed)", round(rl.loc[rl.modes == "rail", "length_m"].sum() / 1000, 1))
    return st[["id", "lon", "lat", "x", "y", "parish"]], rl


if __name__ == "__main__":
    G = road_graph()
    nodes, links, lg = road_tables(G)
    lg.to_pickle(work("road_links.pkl"))
    snodes, slinks = metro_tables(nodes, links)
    cols = ["id", "x", "y", "lon", "lat", "parish"]
    pd.concat([nodes[cols], snodes[cols]]).to_csv(out("network", "nodes.csv.gz"), index=False, compression=GZIP)
    allk = pd.concat([links, slinks])
    allk.to_csv(out("network", "links.csv.gz"), index=False, compression=GZIP)
    print(links.highway.value_counts().to_string())
