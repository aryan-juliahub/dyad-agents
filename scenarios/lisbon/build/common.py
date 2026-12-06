"""Paths shared by the Lisbon build scripts.

Raw downloads go to build/raw (or $LISBON_RAW), intermediate files to
build/work; both are gitignored. Outputs go to the scenario folders.
"""
import os

BUILD = os.path.dirname(os.path.abspath(__file__))
SCENARIO = os.path.dirname(BUILD)
GEO = os.path.join(BUILD, "geo")
QUERIES = os.path.join(BUILD, "queries")
RAW = os.environ.get("LISBON_RAW", os.path.join(BUILD, "raw"))
WORK = os.path.join(BUILD, "work")
MUNICIPALITY = os.path.join(GEO, "lisbon_municipality.geojson")
PARISHES = os.path.join(GEO, "lisbon_parishes.geojson")
CRS = 3763  # ETRS89 / PT-TM06
GZIP = {"method": "gzip", "mtime": 0}  # byte-reproducible .gz output


def raw(*parts):
    return os.path.join(RAW, *parts)


def out(*parts):
    path = os.path.join(SCENARIO, *parts)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    return path


def work(*parts):
    os.makedirs(WORK, exist_ok=True)
    return os.path.join(WORK, *parts)
