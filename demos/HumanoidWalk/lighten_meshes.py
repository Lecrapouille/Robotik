#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
"""Make STL meshes lighter, for the web page.

Points closer than the cell of a grid become one point, their mean. A
triangle whose corners meet disappears. Details smaller than the cell are
lost, the shape stays: enough for a robot seen from two metres.

    python3 lighten_meshes.py <folder of .stl> <output folder> <cell in metres>

Only the Python standard library is needed.
"""

import struct
import sys
from pathlib import Path


def read(path: Path) -> list[tuple[float, ...]]:
    """Return the nine coordinates of each triangle of a binary STL file."""
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        sys.exit(f"{path}: not a binary STL file")
    return [struct.unpack_from("<9f", data, 96 + 50 * i) for i in range(count)]


def lighten(triangles: list[tuple[float, ...]], cell: float) -> list[tuple]:
    """Return the triangles left, as three points each."""
    sums: dict[tuple, list[float]] = {}
    corners = []
    for triangle in triangles:
        keys = []
        for i in (0, 3, 6):
            point = triangle[i:i + 3]
            key = tuple(round(value / cell) for value in point)
            total = sums.setdefault(key, [0.0, 0.0, 0.0, 0.0])
            for axis in range(3):
                total[axis] += point[axis]
            total[3] += 1.0
            keys.append(key)
        corners.append(keys)
    mean = {key: tuple(total[i] / total[3] for i in range(3))
            for key, total in sums.items()}
    seen = set()
    result = []
    for a, b, c in corners:
        if a == b or b == c or a == c:
            continue
        same = min((a, b, c), (b, c, a), (c, a, b))
        if same not in seen:
            seen.add(same)
            result.append((mean[a], mean[b], mean[c]))
    return result


def normal(a, b, c) -> tuple[float, float, float]:
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    length = sum(x * x for x in n) ** 0.5
    return tuple(x / length for x in n) if length > 0.0 else (0.0, 0.0, 1.0)


def main() -> None:
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    source, output, cell = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3])
    output.mkdir(parents=True, exist_ok=True)
    before = after = 0
    for path in sorted(source.glob("*.stl")):
        triangles = read(path)
        light = lighten(triangles, cell)
        # A part as small as the cell would disappear: keep it as it is.
        if len(light) < 20:
            light = [(t[0:3], t[3:6], t[6:9]) for t in triangles]
        before += len(triangles)
        after += len(light)
        with (output / path.name).open("wb") as file:
            file.write(bytes(80) + struct.pack("<I", len(light)))
            for a, b, c in light:
                file.write(struct.pack("<12fH", *normal(a, b, c), *a, *b, *c, 0))
    print(f"{before} triangles -> {after}")


if __name__ == "__main__":
    main()
