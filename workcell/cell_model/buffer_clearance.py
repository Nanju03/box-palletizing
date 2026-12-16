"""Compare buffer pitches on the existing boards using the actual Panda meshes and moving fingers."""

import argparse
import json
import math
from functools import lru_cache
from itertools import product
from pathlib import Path
from urllib.parse import unquote, urlparse

import cv2
import numpy as np

from build_cell import BUFFER_SIZE, BUFFER_XY, BUFFER_EXTENSION_SIZE, BUFFER_EXTENSION_XY, INDEPENDENT_PAD_LAYOUTS, ROOT, load_cell
from pallet_order import BUFFERS, CATALOG, buffer_sites, size, vertices
from side_camera_preview import origin

LAYOUTS = {
    "current_8": (3, 2, 130, 145),
    "aligned_10": (4, 2, 92, 145),
    "aligned_11": (3, 3, 130, 84),
    "aligned_14": (4, 3, 92, 84),
}
REQUIRED_GAP = 2.0


def locations(layout):
    if layout in INDEPENDENT_PAD_LAYOUTS:
        return np.array([(p.x, p.y) for p in buffer_sites(layout).values()])
    if layout in ("aligned_10", "current_8"):
        sites = buffer_sites("compact10" if layout == "aligned_10" else "standard8")
        return np.array([[p.x, p.y] for p in sites.values()])
    cols, rows, px, py = LAYOUTS[layout]
    main = [
        np.array(BUFFER_XY) * 1000 + [px * (x - (cols - 1) / 2), py * (y - (rows - 1) / 2)]
        for y in range(rows)
        for x in range(cols)
    ]
    return np.array(main + [[BUFFERS[s].x, BUFFERS[s].y] for s in (7, 8)])


def hull(xy):
    return cv2.convexHull(np.ascontiguousarray(xy, np.float32)).reshape(-1, 2)


@lru_cache(None)
def parcel(kind):
    return hull(vertices(ROOT.parent / "stl/objects" / (kind + ".stl")).reshape(-1, 3)[:, :2])


def grip_options(kind):
    w, d, _ = size(kind, 0)
    if kind.startswith("C"):
        return [(angle, w) for angle in range(0, 360, 15)]
    if kind.startswith("H"):
        return [(angle, w) for angle in range(30, 360, 60)]
    return [(0, d), (180, d), (90, w), (270, w)]


def mesh_triangles(geo):
    if geo.tag == "mesh":
        p = Path(unquote(urlparse(geo.get("filename")).path))
        return vertices(p).astype(float) * 1000 * np.fromstring(geo.get("scale", "1 1 1"), sep=" ")
    if geo.tag != "box":
        raise ValueError(geo.tag)
    dims = np.fromstring(geo.get("size"), sep=" ") * 500
    points = np.array(list(product((-1.0, 1.0), repeat=3))) * dims
    faces = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
    return points[[tri for a, b, c, d in faces for tri in ((a, b, c), (a, c, d))]]


def transform_mesh(m, v):
    return v @ m[:3, :3].T + 1000 * m[:3, 3]


@lru_cache(None)
def load_gripper(length):
    model = load_cell(length)
    tcp = float(model.find("joint[@name='panda_grasp_tcp_joint']/origin").get("xyz").split()[2]) * 1000
    components = []
    for name, slide in (("panda_hand", 0), ("panda_leftfinger", 1), ("panda_rightfinger", -1)):
        link = model.find(f"link[@name='{name}']")
        mount = (
            np.eye(4)
            if not slide
            else origin(model.find(f"joint[@name='panda_finger_joint{1 if slide == 1 else 2}']"))
        )
        for c in link.findall("collision"):
            tris = transform_mesh(mount @ origin(c), mesh_triangles(c.find("geometry")[0]))
            components.append((tris, slide))
    return tcp, components


@lru_cache(None)
def cropped(length, target_height, neighbour_height):
    # With a vertical approach a solid can meet the neighbour if its lowest swept Z reaches its top.
    tcp, components = load_gripper(length)
    cut = tcp + target_height / 2 - neighbour_height
    shapes = []
    for tris, slide in components:
        pts = tris.reshape(-1, 3)
        below = pts[pts[:, 2] >= cut]
        if not len(below):
            continue
        if len(below) != len(pts):
            edges = np.concatenate((tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]))
            a, b = edges[:, 0], edges[:, 1]
            crossing = (a[:, 2] > cut) != (b[:, 2] > cut)
            a, b = a[crossing], b[crossing]
            if len(a):
                boundary = a + (b - a) * ((cut - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None]
                below = np.vstack((below, boundary))
        shapes.append((hull(below[:, :2]), slide))
    return shapes


@lru_cache(None)
def exclusion(length, kind, angle, width, other):
    a = math.radians(angle)
    r = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    obstacles = [parcel(kind)]
    for poly, slide in cropped(length, float(size(kind, 0)[2]), float(size(other, 0)[2])):
        if slide:
            poly = hull(np.vstack((poly + [0, slide * width / 2], poly + [0, slide * 40])))
        obstacles.append((poly * [1, -1]) @ r.T)
    return tuple(hull((h[:, None, :] - parcel(other)[None, :, :]).reshape(-1, 2)) for h in obstacles)


@lru_cache(None)
def nearby_clearances(length, kind, dx, dy):
    candidates = grip_options(kind)
    result = []
    for angle, width in candidates:
        # The most restrictive neighbouring parcel may differ on each side of the target.
        closest = (math.inf, None)
        for other in CATALOG:
            separ = min(
                -cv2.pointPolygonTest(poly, (dx, dy), True)
                for poly in exclusion(length, kind, angle, width, other)
            )
            if separ < closest[0]:
                closest = (separ, other)
        result.append(closest)
    return result


def evaluate(layout, length):
    sites = locations(layout)
    details = []
    for i, p in enumerate(sites):
        for kind in CATALOG:
            options = grip_options(kind)
            gaps = [(math.inf, None, None)] * len(options)
            for j, q in enumerate(sites):
                if i == j:
                    continue
                dx, dy = np.round(q - p, 5)
                if math.hypot(dx, dy) > 230:
                    continue
                for t, (clear, other) in enumerate(nearby_clearances(length, kind, float(dx), float(dy))):
                    if clear < gaps[t][0]:
                        gaps[t] = (clear, j + 1, other)
            k = max(range(len(gaps)), key=lambda t: gaps[t][0])
            val, j, other = gaps[k]
            details.append(
                {
                    "slot": i + 1,
                    "kind": kind,
                    "tool_yaw_deg": options[k][0],
                    "neighbor_slot": j,
                    "neighbor_kind": other,
                    "gap_mm": round(val, 3),
                }
            )
    edge = math.inf
    if layout in INDEPENDENT_PAD_LAYOUTS:
        edge = 48.0 - max(float(np.linalg.norm(parcel(k), axis=1).max()) for k in CATALOG)
    for i, p in enumerate(sites if layout not in INDEPENDENT_PAD_LAYOUTS else ()):
        secondary = (i in (6, 7)) if layout in ("aligned_10", "current_8") else i >= len(sites) - 2
        center, board = (
            (BUFFER_EXTENSION_XY, BUFFER_EXTENSION_SIZE) if secondary else (BUFFER_XY, BUFFER_SIZE)
        )
        for k in CATALOG:
            margin = (
                np.asarray(board) * 500
                - np.abs(p - np.asarray(center) * 1000)
                - np.asarray(size(k, 0)[:2]) / 2
            )
            edge = min(edge, margin.min())
    return {
        "layout": layout,
        "tip_mm": length,
        "slots": len(sites),
        "object_yaw_deg": 0,
        "min_object_to_board_edge_mm": round(float(edge), 3),
        "accepted": sum(d["gap_mm"] >= REQUIRED_GAP for d in details),
        "total": len(details),
        "worst": min(details, key=lambda d: d["gap_mm"]),
        "slot_xy_mm": sites.tolist(),
        "poses": details,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=(*LAYOUTS, *INDEPENDENT_PAD_LAYOUTS))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    layouts = (args.layout,) if args.layout else LAYOUTS
    cases = [evaluate(layout, length) for layout in layouts for length in (0, 60)]
    result = {
        "description": "Top-down jaw sweep at half object height, other slots occupied, tabletop mm; separate from whole-arm routes.",
        "margin_mm": REQUIRED_GAP,
        "board_area_mm2": (
            round(len(locations(args.layout)) * math.pi * 48**2)
            if args.layout in INDEPENDENT_PAD_LAYOUTS
            else round((math.prod(BUFFER_SIZE) + math.prod(BUFFER_EXTENSION_SIZE)) * 1e6)
        ),
        "cases": cases,
    }
    output = args.output or ROOT / ("buffer_comparison.json" if not args.layout else f"{args.layout}_clearance.json")
    output.write_text(json.dumps(result, indent=2) + "\n")
    for c in cases:
        print(c["layout"], c["tip_mm"], c["accepted"], c["total"], c["worst"], flush=True)


if __name__ == "__main__":
    main()
