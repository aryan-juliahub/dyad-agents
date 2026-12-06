"""Pick the entry/exit link pair at each of the six city gateways.

Gateway ids match `mobility.gateways[].id` in dyad-city's data/lisbon.json.
"""
import pandas as pd, geopandas as gpd
from shapely.geometry import LineString, Point
from common import MUNICIPALITY, CRS, out

SEEDS = {  # id: (lon, lat, preferred ref/name pattern)
    "gw_ponte_25_abril": (-9.1755, 38.692, r"Ponte 25 de Abril|A 2"),
    "gw_ponte_vasco_da_gama": (-9.100, 38.791, r"IC2|Vasco"),
    "gw_a1_norte": (-9.122, 38.783, r"A 1\b|Cidade do Porto"),
    "gw_a5_cascais": (-9.230, 38.716, r"A 5\b"),
    "gw_ic19_sintra": (-9.205, 38.7404, r"IC 19"),
    "gw_a8_oeste": (-9.148, 38.7905, r"IP 7|A 8|Carriche"),
}

if __name__ == "__main__":
    L = pd.read_csv(out("network", "links.csv.gz"), dtype={"id": str, "from": str, "to": str})
    N = pd.read_csv(out("network", "nodes.csv.gz"), dtype={"id": str}).set_index("id")
    muni = gpd.read_file(MUNICIPALITY).to_crs(CRS).union_all()
    c = L[L.crosses_boundary.isin(["entry", "exit"]) & L.highway.str.match(r"motorway|trunk|primary")].copy()
    fx = gpd.GeoSeries(gpd.points_from_xy(N.loc[c["from"], "x"], N.loc[c["from"], "y"]), crs=CRS)
    tx = gpd.GeoSeries(gpd.points_from_xy(N.loc[c["to"], "x"], N.loc[c["to"], "y"]), crs=CRS)
    c["seg"] = [LineString([a, b]) for a, b in zip(fx, tx)]
    xing = [s.intersection(muni.boundary) for s in c.seg]
    c["xing"] = [x if x.geom_type == "Point" else
                 (x.geoms[0] if hasattr(x, "geoms") and len(x.geoms) else s.interpolate(0.5, normalized=True))
                 for x, s in zip(xing, c.seg)]
    label = lambda r: " ".join(str(v) for v in (r.highway, r["name"], r.ref) if isinstance(v, str) and v)
    rows = []
    for gid, (lon, lat, pat) in SEEDS.items():
        sp = gpd.GeoSeries([Point(lon, lat)], crs=4326).to_crs(CRS).iloc[0]
        c["dist"] = [x.distance(sp) for x in c.xing]
        c["match"] = (c.ref.fillna("") + " " + c.name.fillna("")).str.contains(pat)
        near = c[c.dist < 1500]
        pick = {}
        for kind in ("entry", "exit"):
            k = near[near.crosses_boundary == kind].sort_values(["match", "capacity_vph", "dist"],
                                                                 ascending=[False, False, True])
            if not len(k):
                raise SystemExit(f"no {kind} link near {gid}")
            pick[kind] = k.iloc[0]
        e, x = pick["entry"], pick["exit"]
        mx, my = (e.xing.x + x.xing.x) / 2, (e.xing.y + x.xing.y) / 2
        mid = gpd.GeoSeries([Point(mx, my)], crs=CRS).to_crs(4326).iloc[0]
        rows.append(dict(gateway_id=gid, entry_link=e.id, exit_link=x.id, x=round(mx, 2), y=round(my, 2),
                         lon=round(mid.x, 6), lat=round(mid.y, 6), entry_desc=label(e), exit_desc=label(x),
                         entry_capacity_vph=int(e.capacity_vph), exit_capacity_vph=int(x.capacity_vph)))
    g = pd.DataFrame(rows)
    g.to_csv(out("network", "gateways.csv"), index=False)
    print(g[["gateway_id", "entry_link", "exit_link", "entry_desc"]].to_string())
