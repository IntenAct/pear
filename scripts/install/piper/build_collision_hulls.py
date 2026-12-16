"""Regenerate conservative collision hulls from the pinned PiPER STL directory (millimetres)."""

import itertools
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, HalfspaceIntersection


def mesh(root, name):
    return (
        np.fromfile(
            root / (name + ".stl"),
            dtype=np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]),
            offset=84,
        )["vertices"].astype(float)
        * 1000
    )


def slices(triangles, axis, cuts):
    """Clip every triangle to parallel slabs, including edge crossings on both adjacent pieces."""
    a = triangles.reshape(-1, 3)
    b = np.roll(triangles, -1, axis=1).reshape(-1, 3)
    previous = np.empty((0, 3))
    low = -np.inf
    for high in [*cuts, np.inf]:
        interior = a[(a[:, axis] >= low) & (a[:, axis] <= high)]
        hit = (np.minimum(a[:, axis], b[:, axis]) < high) & (np.maximum(a[:, axis], b[:, axis]) > high)
        v = a[hit]
        delta = b[hit] - v
        ends = v + delta * ((high - v[:, axis]) / delta[:, axis])[:, None]
        yield np.vstack([previous, interior, ends])
        previous = ends
        low = high


def hull(p, *, preserve_facets):
    original = ConvexHull(p)
    v = p[original.vertices]
    center = v.mean(0)
    if preserve_facets:
        # Sampling plane normals overestimates the curved shoulder and wrist.
        # Uniform scaling moves even the closest facet out by 0.01 mm before rounding.
        planes = original.equations
        radius = -np.max(planes[:, :3] @ center + planes[:, 3])
        x = center + (v - center) * (1 + 0.01 / radius)
    else:
        n = 3
        u = np.array([a for a in itertools.product(range(-n, n + 1), repeat=3) if max(map(abs, a)) == n])
        u = u / np.linalg.norm(u, axis=1)[:, None]
        h = (v @ u.T).max(0) + 0.01
        x = HalfspaceIntersection(np.column_stack([u, -h]), center).intersections
    x = np.unique(x.round(3), axis=0)
    poly = ConvexHull(x)
    if (v @ poly.equations[:, :3].T + poly.equations[:, 3]).max() >= 0:
        raise ValueError("Rounded hull did not enclose every input point")
    return x[poly.vertices].tolist()


def build(root):
    specs = {
        "shoulder": ("link1", 2, [-20]),
        "upper": ("link2", 0, [27, 65, 212, 250]),
        "wrist": ("link4", 2, []),
        "pitch": ("link5", 1, [-70, -32, -20]),
        "flange": ("flange", 0, []),
        "gripper": ("gripper_base", 0, []),
    }
    shapes = {}
    for name, (file, axis, cuts) in specs.items():
        p = mesh(root, file)
        if name == "gripper":
            p[:, :, 2] += 4.5
        if name == "flange":
            p = np.vstack([p, mesh(root, "link6")])
        pieces = list(slices(p, axis, cuts))
        if name == "upper":
            fork = pieces.pop(0)
            # The proximal fork has two separate ears. Reject a mesh bridging the gap.
            crosses = (p[:, :, 2].min(1) < 0) & (p[:, :, 2].max(1) > 0) & (p[:, :, 0].min(1) < 27)
            if crosses.any() or (abs(fork[:, 2]) <= 28).any():
                raise ValueError("Unexpected fork geometry")
            for sign in (-1, 1):
                pieces.append(fork[fork[:, 2] * sign > 0])
        shapes[name] = [hull(points, preserve_facets=name in {"shoulder", "pitch"}) for points in pieces]
    return shapes


if __name__ == "__main__":
    root = Path(sys.argv[1])
    shapes = build(root)
    Path(sys.argv[2]).write_text(json.dumps(shapes, separators=(",", ":")).replace("],[", "],\n[") + "\n")
