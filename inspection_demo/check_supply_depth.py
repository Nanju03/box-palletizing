"""Offline D435 checks for log/supply_plate_samples.npz. Does not publish TF or commands.

Run with system Python (OpenCV contrib) from the project. Distances are mm.
Z is relative to the configured supply plane. The print size is nominal.
The camera, optical depths, reference maps and poses in the capture are frozen.
"""
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT / "ps_ws/src/nero_g2_calibration"))
from nero_g2_calibration.charuco import charuco_corners

# The same printed pattern as the hand-eye session. Coordinates returned by
# charuco_corners start at the first *inner* corner, one square from the edge.
PITCH = 25.
CENTER = np.array([3*PITCH, 2*PITCH, 0.])
RADIUS = 12.  # spatial sampling radius on the configured mat, not an acceptance band


def board(gray, k, origin):
    # Each square covers about 18 RGB pixels. Convert the centres of enlarged
    # pixels back to coordinates in the original rectified colour image.
    big = cv2.resize(gray, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
    xyz, pixels = charuco_corners(big, 7, 5, PITCH)
    uv = (pixels.reshape(-1, 2).astype(float)+.5)/3-.5+origin
    ok, rv, tv = cv2.solvePnP(xyz, uv, k, None)
    if not ok or tv[2, 0] <= 0:
        raise ValueError("invalid board pose")
    error = cv2.projectPoints(xyz, rv, tv, k, None)[0].reshape(-1, 2)-uv
    rotation = cv2.Rodrigues(rv)[0]
    return tv.ravel()+rotation @ CENTER, rotation, xyz, uv, np.sqrt(np.mean(np.sum(error**2, 1)))


def spans(xyz, uv, depth, a):
    """Inner-corner distances from optical depth, independent of the PnP fit.

    A translation of the whole rig cancels here. Absolute base XY still
    requires an independently measured point in the robot frame.
    """
    pixels = np.rint(uv-a["origin_uv"]).astype(int)
    v, u = np.mgrid[-2:3, -2:3]
    x = pixels[:, 0, None]+u.ravel()
    y = pixels[:, 1, None]+v.ravel()
    if x.min() < 0 or x.max() >= depth.shape[1] or y.min() < 0 or y.max() >= depth.shape[0]:
        raise ValueError("board corner clipped by crop")
    z = np.array([np.median(d[d > 0]) if (d > 0).any() else np.nan for d in depth[y, x]])
    rays = np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(a["k"]).T
    xy = (rays*z[:, None] @ a["rotation"].T)[:, :2]
    first, second = np.triu_indices(len(z), 1)
    delta = np.abs(xyz[first, :2]-xyz[second, :2])
    distance = np.linalg.norm(xy[first]-xy[second], axis=1)
    return [distance[np.all(np.isclose(delta, edge), axis=1) & np.isfinite(distance)]
            for edge in ([6*PITCH, 0], [0, 4*PITCH])]


def geometry(a):
    v, u = np.indices(a["color_z_m"].shape[-2:])
    left, top = a["origin_uv"]
    rays = np.stack((u+left, v+top, np.ones_like(u)), axis=-1) @ np.linalg.inv(a["k"]).T
    world = rays @ a["rotation"].T
    cam = a["cam_mm"]
    mat = cam+world*((a["floor_z_mm"]-cam[2])/world[:, :, 2:])
    regions = [np.linalg.norm(mat[:, :, :2]-p, axis=-1) < RADIUS for p in a["zone_xy_mm"]]
    if any(not mask.any() for mask in regions):
        raise ValueError("zone missing from crop")
    return rays, -world[:, :, 2], regions


def pair_stats(values):
    left, right = np.median(values, 0)
    gap = np.subtract(values[:, 1], values[:, 0])
    return np.round([left, right, *np.percentile(gap, [10, 50, 90])], 2)


def inspect_capture(a, index, rays, vertical, regions):
    name = str(a["capture"][index])
    depth = a["color_z_m"][index]*1000.
    times = a["t_ns"][index]
    if len(times) != len(depth) or not np.all(np.diff(times) > 0):
        raise ValueError("missing or repeated frame time")
    dz = a["cam_mm"][2]-float(a["floor_z_mm"])
    groups = []
    for region in regions:
        measured = depth[:, region]
        if not np.all(np.any(measured > 0, axis=1)):
            raise ValueError("no depth near the cross")
        groups.append(np.nanmedian(np.where(measured > 0, dz-measured*vertical[region], np.nan), 1))
    values = np.stack(groups, axis=1)
    print(name, len(times), "frames | zone medians 1..4", np.median(values, 0).round(2))
    if name == "empty":
        return values
    start = {"upper": 0, "lower": 2}[name.split("_")[0]]
    pair = regions[start:start+2]
    info, estimates, frames, lengths = [], [], [], [[], []]
    for frame, image in enumerate(a["gray"][index]):
        try:
            mid, rot, xyz, uv, pixel_rms = board(image, a["k"], a["origin_uv"])
        except ValueError:
            continue
        # Intersect the same two disks of rays with the plane inferred from
        # the RGB pattern. Check both disks are fully inside the printed area.
        predicted = []
        for region in pair:
            normal = rot[:, 2]
            z = (mid @ normal)/(rays[region] @ normal)
            uvw = (rays[region]*z[:, None]-mid) @ rot
            if np.any(np.abs(uvw[:, :2]) > [4*PITCH, 3*PITCH]):
                raise ValueError(f"{name} frame {frame} does not cover both disks")
            predicted.append(np.median(dz-z*vertical[region]))
        for group, measured in zip(lengths, spans(xyz, uv, depth[frame], a)):
            group.extend(measured)
        info.append([len(xyz), pixel_rms, *(a["cam_mm"]+a["rotation"] @ mid)])
        estimates.append(predicted)
        frames.append(frame)
    if not frames:
        raise ValueError(f"pattern not detected in {name}")
    observed = values[frames, start:start+2]
    predicted = np.asarray(estimates)
    print("  RGB frames", len(frames), "| median corners, px RMS, centre XYZ", np.median(info, 0).round(3))
    print("  XY spans (design 150, 100) | median and count",
          [(round(float(np.median(s)), 2), len(s)) if s else (None, 0) for s in lengths])
    print("  medians L/R | paired R-L p10, p50, p90")
    print("  depth      ", pair_stats(observed))
    print("  RGB plane  ", pair_stats(predicted))
    print("  depth - RGB", pair_stats(observed-predicted))
    return values


def inspect(path):
    with np.load(path) as data:
        a = {key: data[key] for key in data}
    rays, factor, regions = geometry(a)
    levels = {}
    for i, key in enumerate(a["capture"]):
        if key in levels:
            raise ValueError("duplicate capture name")
        levels[key] = inspect_capture(a, i, rays, factor, regions)
    for row, start in (("upper", 0), ("lower", 2)):
        where = slice(start, start+2)
        if row in levels:
            zero = np.median(levels[row], 0)[where]
            for i, (key, data) in enumerate(levels.items()):
                if key.startswith(row+"_"):
                    rise = np.median(data, 0)[where]-zero
                    print(key, "minus", row, "(same pixels)", rise.round(2),
                          "error vs lift", (rise-a["lift_mm"][i]).round(2))
                elif key == "empty":
                    print(row, "minus empty (same pixels)", (zero-np.median(data, 0)[where]).round(2))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    inspect(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "log/supply_plate_samples.npz")
