"""Download the CML Amb_Reciclagem FeatureServer layers as GeoJSON (paged). CC0."""
import json, os, urllib.request, urllib.parse
from common import raw

SVC = "https://services.arcgis.com/1dSrzEWVQn5kHHyK/arcgis/rest/services/Amb_Reciclagem/FeatureServer"
OUT = raw("cml_reciclagem")


def get(u):
    req = urllib.request.Request(u, headers={"User-Agent": "dyadagents-scenario-build/1.0"})
    return json.load(urllib.request.urlopen(req, timeout=120))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    meta = get(SVC + "?f=json")
    json.dump(meta, open(f"{OUT}/service_meta.json", "w"), indent=1)
    for lyr in meta["layers"]:
        feats, off = [], 0
        while True:
            q = urllib.parse.urlencode(dict(where="1=1", outFields="*", outSR=4326, f="geojson",
                                            resultOffset=off, resultRecordCount=2000))
            d = get(f"{SVC}/{lyr['id']}/query?{q}")
            fs = d.get("features", [])
            feats += fs
            off += len(fs)
            if not fs or not (d.get("exceededTransferLimit") or d.get("properties", {}).get("exceededTransferLimit")):
                break
        name = f"{lyr['id']:02d}_" + "".join(ch if ch.isalnum() else "_" for ch in lyr["name"]).strip("_")
        json.dump({"type": "FeatureCollection", "features": feats}, open(f"{OUT}/{name}.geojson", "w"))
        print(lyr["id"], lyr["name"], len(feats))
