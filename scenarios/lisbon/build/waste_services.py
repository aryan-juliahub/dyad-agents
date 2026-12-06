"""Waste facilities, recycling bins (CML, CC0), hospitals and fire stations (OSM).

Each point is snapped to the nearest road link a vehicle can stop on (not
motorway, trunk or virtual); `link` is the network link id and `snap_m` the
distance to it. Requires build_network.py to have run (work/road_links.pkl).
"""
import glob, json, os, re
import pandas as pd, geopandas as gpd
from shapely.geometry import Point
from common import MUNICIPALITY, PARISHES, CRS, raw, out, work

NO_STOP = r"^(motorway|motorway_link|trunk|trunk_link|virtual)$"


def with_parish(df):
    g = gpd.GeoDataFrame(df, geometry=gpd.points_from_xy(df.lon, df.lat), crs=4326)
    par = gpd.read_file(PARISHES)[["id", "geometry"]]
    j = gpd.sjoin(g, par, how="left", predicate="within")
    df = df.copy()
    df["parish"] = j.groupby(level=0)["id"].first().fillna("").values
    return df


def snap(df, links):
    g = gpd.GeoDataFrame(df.reset_index(drop=True), geometry=gpd.points_from_xy(df.lon, df.lat), crs=4326).to_crs(CRS)
    j = gpd.sjoin_nearest(g, links[["link_num", "geometry"]], how="left", distance_col="snap_m")
    j = j.sort_values("link_num", kind="stable").groupby(level=0).first()  # ties: lowest link id
    df = df.reset_index(drop=True).copy()
    df["x"], df["y"] = g.geometry.x.round(2).values, g.geometry.y.round(2).values
    df["link"] = j["link_num"].astype(int).astype(str).values
    df["snap_m"] = j["snap_m"].round(1).values
    return df


def osm(fname):
    found = {}
    for e in json.load(open(raw("osm", fname)))["elements"]:
        c = e.get("center", e)
        found[f"{e['type']}/{e['id']}"] = dict(lon=round(c["lon"], 6), lat=round(c["lat"], 6), tags=e.get("tags", {}))
    return found


def facilities():
    W = osm("waste.json")

    def fac(fid, ftype, operator, src, conf, notes, name=None, lon=None, lat=None):
        if src.startswith(("way/", "node/", "relation/")):
            o = W[src]
            lon, lat = o["lon"], o["lat"]
            name = name or o["tags"].get("name")
            src = f"OSM {src}"
        return dict(facility_id=fid, name=name, type=ftype, operator=operator, lon=lon, lat=lat,
                    source=src, confidence=conf, notes=notes)

    eco = json.load(open(glob.glob(raw("cml_reciclagem", "14_*.geojson"))[0]))["features"]
    reee = json.load(open(glob.glob(raw("cml_reciclagem", "05_*.geojson"))[0]))["features"]
    pv = [f for f in reee if "Viaturas" in (f["properties"].get("PRSL_LOCAL") or "")]
    rows = [
        fac("valorsul_ctrsu_sjt", "waste_to_energy", "Valorsul", "way/1190283552", "high",
            "Central de Tratamento de Resíduos Sólidos Urbanos, São João da Talha (Loures); destination of Lisbon residual waste"),
        fac("valorsul_triagem_lumiar", "sorting_ecocentre", "Valorsul", "way/390476482", "high",
            "Centro de Triagem e Ecocentro do Lumiar; destination of selective (packaging/paper) collection"),
        fac("valorsul_etvo_sao_bras", "organic_treatment", "Valorsul", "way/662049578", "high",
            "Estação de Tratamento e Valorização Orgânica (Amadora); biowaste destination"),
        fac("cml_dmhu_olivais", "collection_depot", "CML Direção Municipal de Higiene Urbana", "way/1015858068", "medium",
            "OSM 'Recolha Residuos Solidos - Lisboa'; matches DMHU address Av. Infante D. Henrique lote 1, 1800-220 (Polo dos Olivais, garages/workshops)",
            name="DMHU Polo dos Olivais (Recolha Resíduos Sólidos)"),
        fac("uhu_ajuda", "local_cleaning_unit", "CML/Junta de Freguesia", "node/11876736465", "medium",
            "Unidade de Higiene Urbana (local post, street cleaning)"),
        fac("uhu_belem", "local_cleaning_unit", "CML/Junta de Freguesia", "way/1145691791", "medium",
            "Unidade de Higiene Urbana de Belém (opened 2024)"),
        fac("uhu_lumiar", "local_cleaning_unit", "Junta de Freguesia do Lumiar", "way/504921339", "medium",
            "Unidade/Posto de Higiene Urbana do Lumiar"),
    ]
    for f in pv:
        lon, lat = f["geometry"]["coordinates"]
        rows.append(fac("cml_parque_viaturas_carnide", "municipal_vehicle_park", "CML", "CML Amb_Reciclagem layer 5 (REEE)",
                        "low", "CML 'Parque de Viaturas', Estrada Militar (Carnide); role in waste fleet unconfirmed",
                        name="Parque de Viaturas CML (Estrada Militar)", lon=round(lon, 6), lat=round(lat, 6)))
    for i, f in enumerate(eco):
        lon, lat = f["geometry"]["coordinates"]
        p = f["properties"]
        rows.append(fac(f"cml_ecocentro_fixo_{i+1}", "ecocentre", "CML", "CML Amb_Reciclagem layer 14", "high",
                        f"{p.get('TOP_MOD_1')}, {p.get('PRSL_LOCAL')}", name=f"Ecocentro Fixo {p.get('FRE_AB')}",
                        lon=round(lon, 6), lat=round(lat, 6)))
    return with_parish(pd.DataFrame(rows))


BIN_TYPES = {"00": "biowaste", "12": "biowaste_shelter", "01": "paper_reception", "02": "ecoponto_surface",
             "13": "ecoilha_underground", "06": "glass", "09": "batteries", "04": "used_cooking_oil",
             "10": "container_fixing_support"}


def bins():
    rows = []
    for path in sorted(glob.glob(raw("cml_reciclagem", "*.geojson"))):
        k = os.path.basename(path)[:2]
        if k not in BIN_TYPES:
            continue
        for f in json.load(open(path))["features"]:
            if not f.get("geometry"):
                continue
            lon, lat = f["geometry"]["coordinates"][:2]
            p = f["properties"]
            rows.append(dict(bin_id=f"cml{k}_{p.get('OBJECTID')}", type=BIN_TYPES[k], lon=round(lon, 6), lat=round(lat, 6),
                             street=p.get("TOP_MOD_1") or p.get("MORADA"), detail=p.get("PRSL_LOCAL") or p.get("TPA_DESC"),
                             cml_parish=p.get("FRE_AB") or p.get("FRG_DESC")))
    return with_parish(pd.DataFrame(rows))


# Emergency departments from public sources (SNS / operator sites); the OSM `emergency` tag is sparse.
ED = {"Hospital Santa Maria": "general (ULS Santa Maria, central ED)", "Urgências Centrais": "general (Santa Maria ED entrance)",
      "Hospital de São José": "general polyvalent (ULS São José)", "Hospital Dona Estefânia": "paediatric",
      "Maternidade Doutor Alfredo da Costa": "obstetric", "Hospital São Francisco Xavier": "general (ULS Lisboa Ocidental)",
      "Hospital das Forças Armadas – Polo de Lisboa": "military/general", "Hospital Cruz Vermelha": "private",
      "Hospital CUF Descobertas": "private", "Hospital CUF Tejo": "private", "Hospital da Luz Lisboa": "private",
      "Hospital dos Lusíadas": "private (Lusíadas Lisboa)", "Hospital do SAMS": "private (SAMS)"}
DROP = re.compile(r"Análises|Cellulem|Kids & Nits|Imagiologia|Ambulatório|Consultas Externas|Reabilitação", re.I)


def services():
    S = osm("services.json")
    muni = gpd.read_file(MUNICIPALITY).to_crs(4326).union_all()
    hs, fs = [], []
    for k, o in sorted(S.items()):
        t = o["tags"]
        nm = t.get("name") or ""
        if not muni.contains(Point(o["lon"], o["lat"])):
            continue
        if t.get("amenity") == "fire_station":
            kind = ("sapadores (professional)" if "Sapadores" in nm or "Companhia" in nm else
                    "voluntarios" if "Volunt" in nm or "Humanit" in nm else
                    "airport" if "Aeroporto" in nm else "other/unknown")
            fs.append(dict(osm_id=k, name=nm, kind=kind, operator=t.get("operator", ""), lon=o["lon"], lat=o["lat"]))
        elif t.get("amenity") == "hospital" or t.get("healthcare") == "hospital":
            if not nm or DROP.search(nm):
                continue
            hs.append(dict(osm_id=k, name=nm, osm_emergency=t.get("emergency", ""), emergency_department=ED.get(nm, ""),
                           ed_confidence=("high" if nm in ED and not ED[nm].startswith("private") else
                                          "medium" if nm in ED else ""),
                           operator=t.get("operator", ""), lon=o["lon"], lat=o["lat"]))
    return with_parish(pd.DataFrame(hs)), with_parish(pd.DataFrame(fs))


if __name__ == "__main__":
    links = pd.read_pickle(work("road_links.pkl"))
    links = links[~links.highway.str.match(NO_STOP)].copy()
    links["link_num"] = links.id.astype(int)
    f = snap(facilities(), links)
    f.to_csv(out("waste", "facilities.csv"), index=False)
    b = snap(bins(), links)
    b.to_csv(out("waste", "bins.csv"), index=False)
    h, fs = services()
    snap(h, links).to_csv(out("services", "hospitals.csv"), index=False)
    snap(fs, links).to_csv(out("services", "fire_stations.csv"), index=False)
    print("facilities", len(f), "| bins", len(b), b.type.value_counts().to_dict())
    print("bins snap_m: median", b.snap_m.median(), "p95", b.snap_m.quantile(0.95), "max", b.snap_m.max())
    print(f[["facility_id", "parish", "link", "snap_m"]].to_string())
    print("hospitals", len(h), "with ED", (h.emergency_department != "").sum(), "| fire stations", len(fs))
