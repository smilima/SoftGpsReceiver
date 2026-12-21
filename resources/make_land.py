#!/usr/bin/env python3
"""Generates land.bin, the continents drawn on the Globe page, from Natural Earth.

    python resources/make_land.py ne_50m_land.geojson resources/land.bin

The input is the 1:50 million land layer of Natural Earth (public domain), from
https://github.com/nvkelso/natural-earth-vector/blob/master/geojson/ne_50m_land.geojson
or https://www.naturalearthdata.com/downloads/50m-physical-vectors/50m-land/.
Only the standard library is needed.

Every ring of every polygon (outer boundaries and lakes alike) becomes one
ring of the output; filled with the even-odd rule they give the land, since the
polygons do not overlap. The coordinates are quantised to 16 bits, about 600 m
in longitude and 300 m in latitude at the equator, which is finer than the
1:50 million data itself. Points that the quantising makes equal to the one
before are dropped, and so is the closing point that repeats the first.

Output, all integers little-endian:

    8 bytes   "NELAND1" and a zero byte
    uint32    number of rings
    per ring:
      uint32  number of points n (at least 3)
      n times int16 longitude * 32767 / 180, int16 latitude * 32767 / 90

GlobeWidget (src/gui/GlobeWidget.cpp) reads it from the Qt resource :/land.bin.
"""
import json
import struct
import sys
from pathlib import Path

MAGIC = b"NELAND1\0"


def quantise(lon, lat):
    """Longitude and latitude in degrees as the two int16 values of the file."""
    q = lambda v, full: max(-32767, min(32767, round(v / full * 32767)))
    return q(lon, 180.0), q(lat, 90.0)


def rings_of(geometry):
    """Every ring (a list of [lon, lat]) of a Polygon or MultiPolygon."""
    if geometry["type"] == "Polygon":
        return list(geometry["coordinates"])
    if geometry["type"] == "MultiPolygon":
        return [ring for polygon in geometry["coordinates"] for ring in polygon]
    return []


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    features = json.loads(source.read_text(encoding="utf-8"))["features"]
    rings = []
    for feature in features:
        for ring in rings_of(feature["geometry"]):
            points = []
            for lon, lat, *_ in ring:
                p = quantise(lon, lat)
                if not points or p != points[-1]:
                    points.append(p)
            while len(points) > 1 and points[-1] == points[0]:
                points.pop()
            if len(points) >= 3:
                rings.append(points)
    out = bytearray(MAGIC)
    out += struct.pack("<I", len(rings))
    for points in rings:
        out += struct.pack("<I", len(points))
        out += b"".join(struct.pack("<hh", *p) for p in points)
    target.write_bytes(out)
    print(f"{len(rings)} rings, {sum(len(r) for r in rings)} points, {len(out)} bytes -> {target}")


if __name__ == "__main__":
    main()
