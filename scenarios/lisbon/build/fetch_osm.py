"""Download the raw OSM extracts (roads, metro, services, waste) via Overpass."""
import os, geopandas as gpd
from common import MUNICIPALITY, QUERIES, CRS, raw, work
from overpass import run

CLASSES = ("motorway|trunk|primary|secondary|tertiary|unclassified|residential|living_street|service|"
           "motorway_link|trunk_link|primary_link|secondary_link|tertiary_link")


def road_query():
    """Municipality polygon buffered by 1 km and simplified to 50 m."""
    b = gpd.read_file(MUNICIPALITY).to_crs(CRS)
    poly = gpd.GeoSeries([b.buffer(1000).union_all().simplify(50)], crs=CRS).to_crs(4326).iloc[0]
    if poly.geom_type == "MultiPolygon":
        poly = max(poly.geoms, key=lambda g: g.area)
    coords = " ".join(f"{y:.5f} {x:.5f}" for x, y in poly.exterior.coords)
    return f'''[out:json][timeout:600];
way["highway"~"^({CLASSES})$"]["area"!="yes"]["access"!~"^(private|no)$"]["service"!~"^(parking_aisle|driveway|drive-through|emergency_access)$"](poly:"{coords}");
(._;>;);
out body;'''


if __name__ == "__main__":
    os.makedirs(raw("osm"), exist_ok=True)
    q = work("roads_query.overpassql")
    open(q, "w").write(road_query())
    run(q, raw("osm", "roads_drive.json"))
    for name in ("metro", "services", "waste"):
        run(os.path.join(QUERIES, f"{name}_query.overpassql"), raw("osm", f"{name}.json"))
