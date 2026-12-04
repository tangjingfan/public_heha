#!/usr/bin/env python3
"""Convert the preview point clouds (binary PLY, float x y z) to PCD for the quadruped stack."""

import pathlib
import sys

EXPECTED = ["format binary_little_endian 1.0", "property float x", "property float y",
            "property float z"]

for name in sys.argv[1:]:
    ply = pathlib.Path(name)
    header, points = ply.read_bytes().split(b"end_header\n", 1)
    lines = header.decode().split("\n")
    count = next(int(line.split()[2]) for line in lines if line.startswith("element vertex"))
    if [line for line in lines if line.startswith(("format", "property"))] != EXPECTED \
            or len(points) != 12 * count:
        sys.exit(f"{ply}: unexpected PLY layout")
    pcd_header = (
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n")
    ply.with_suffix(".pcd").write_bytes(pcd_header.encode() + points)
    print(f"{ply.with_suffix('.pcd')}: {count} points")
