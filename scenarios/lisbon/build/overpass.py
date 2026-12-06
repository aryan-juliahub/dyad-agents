"""Run an Overpass QL query from a file and save the raw JSON response."""
import sys, time, urllib.request, urllib.parse

ENDPOINTS = ["https://overpass-api.de/api/interpreter",
             "https://overpass.private.coffee/api/interpreter",
             "https://maps.mail.ru/osm/tools/overpass/api/interpreter"]


def run(query_path, out_path):
    q = open(query_path).read()
    for url in ENDPOINTS:
        try:
            req = urllib.request.Request(url, data=urllib.parse.urlencode({"data": q}).encode(),
                                         headers={"User-Agent": "dyadagents-scenario-build/1.0"})
            with urllib.request.urlopen(req, timeout=600) as r:
                data = r.read()
            if not data.lstrip().startswith(b"{") or b"runtime error" in data[:3000]:
                raise Exception(data[:300])
            open(out_path, "wb").write(data)
            print(url, len(data))
            return
        except Exception as e:
            print("fail", url, e)
            time.sleep(5)
    raise SystemExit(f"all Overpass endpoints failed for {query_path}")


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2])
