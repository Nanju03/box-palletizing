"""Additional RGB-D measurements for the stationary four-part preview only.

The reference is a median of the empty green mat, aligned Z16 in mm.
No arm controller consumes these estimates. The optional white profile
is a separate catalogue hypothesis, never a measured height or grasp.
"""
from pathlib import Path
import cv2
import numpy as np
from scipy.optimize import least_squares

from grid_policy import box_faces, preview_identity
from grid_models import match_surface
from lying_prism import fit_lying_prism
from object_identity import MODELS, TOLERANCE_MM
from shape_center import HeightTracker, new_height_track
from supply_slots import project


def rectangle(contour, layout, k, height):
    """Remove perspective enlargement by intersecting top and floor silhouettes."""
    rectangle_px = cv2.boxPoints(cv2.minAreaRect(contour))
    axes = np.diff([layout.plane(p, k) for p in rectangle_px], axis=0)[:2]
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    uv = contour.reshape(-1, 2)
    rays = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(k).T @ layout.rot.T
    limits = []
    for z in [layout.z, layout.z+height]:
        points = layout.cam + rays*((z-layout.cam[2])/rays[:, 2:])
        limits.append(np.percentile(points[:, :2] @ axes.T, [5, 95], axis=0))
    lo, hi = np.max(np.array(limits)[:, 0], 0), np.min(np.array(limits)[:, 1], 0)
    # Each outer contour pixel represents a full cell, not a zero-width point.
    size = hi-lo + (layout.cam[2]-layout.z-height)/np.mean(k.diagonal()[:2])
    short = np.argmin(size)
    centre = np.linalg.solve(axes, (lo+hi)*.5)
    return centre, axes[short], size[short], size[1-short]


def upright_hex(contour, layout, k, height):
    """Fit both hexagonal end rings of a standing prism against the measured hull."""
    angle = np.arange(72)*np.pi/36
    directions = np.stack([np.cos(angle), np.sin(angle)])
    support = (contour.reshape(-1, 2) @ directions).max(0)+.5
    centre, dims, _ = cv2.minAreaRect(contour)
    seed = layout.plane(centre, k)
    span = min(dims)*(layout.cam[2]-layout.z)/k[0, 0]
    ring = np.arange(6)*np.pi/3
    z = layout.z + np.repeat([0., height], 6)

    def residual(params):
        x, y, yaw, flats = params
        cap = np.column_stack((np.cos(ring+yaw), np.sin(ring+yaw))) * flats/np.sqrt(3.)
        xyz = np.column_stack((np.tile(cap, (2, 1))+[x, y], z))
        pixels = project((xyz-layout.cam) @ layout.rot, k)
        return (pixels @ directions).max(0)-support

    fits = [least_squares(residual, [*seed, t, span], loss="soft_l1", max_nfev=20)
            for t in (0., np.pi/6.)]
    best = min(fits, key=lambda result: result.cost)
    if np.percentile(np.abs(best.fun), 90) > 2.:
        return None
    x, y, yaw, flats = best.x
    axis = np.array([np.cos(yaw+np.pi/6), np.sin(yaw+np.pi/6)])
    return np.array([x, y]), axis, flats


def upright_round(contour, layout, k, height):
    """Fit a cylinder to the combined silhouette of its top and base circles."""
    uv = contour.reshape(-1, 2)
    rays = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(k).T @ layout.rot.T
    angles = np.arange(72)*np.pi/36
    directions = np.stack([np.cos(angles), np.sin(angles)])
    support = []
    for level in (layout.z, layout.z+height):
        xy = layout.cam + rays*((level-layout.cam[2])/rays[:, 2:])
        support.append((xy[:, :2] @ directions).max(axis=0))
    limits = np.minimum(*support)
    design = np.column_stack((directions.T, np.ones(len(limits))))
    fit = np.linalg.lstsq(design, limits, rcond=None)[0]
    if np.percentile(np.abs(design @ fit-limits), 90) > 2.:
        return None
    pixel = (layout.cam[2]-layout.z-height)/np.mean(k.diagonal()[:2])
    return fit[:2], np.array([1., 0.]), 2*fit[2]+pixel


def white_profile(family, mask, image, height_map, occupied, layout, k, samples):
    """Check competing models against colour and partial depth.

    White surfaces can return floor depths at the centre. The contour is
    projected at each catalogue height. Pixels near that height support a
    hypothesis but do not constitute an independent height measurement.
    """
    if not samples or family not in MODELS:
        return None
    x, y, w, h = cv2.boundingRect(mask)
    if min(w, h) < 12:
        return None
    sx, sy = max(0, x-30), max(0, y-30)
    region = np.s_[sy:y+h+30, sx:x+w+30]
    local, rgb, z = mask[region], image[region], height_map[region]
    white = ((rgb.min(axis=2) > 140) & (np.ptp(rgb, axis=2) < 60)).astype(np.uint8)
    if np.count_nonzero(white & local) < .8*local.sum():
        return None
    _, labels = cv2.connectedComponents(white)
    label = np.bincount(labels[(local & white) != 0]).argmax()
    silhouette = (labels == label).astype(np.uint8)
    if (silhouette & local).sum() < .8*(silhouette | local).sum():
        return None
    contour = max(cv2.findContours(silhouette, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
                  key=cv2.contourArea)
    hull = cv2.convexHull(contour)
    if cv2.contourArea(contour) < .85*cv2.contourArea(hull):
        return None
    vertices = len(cv2.approxPolyDP(hull, .02*cv2.arcLength(hull, True), True))
    ring = cv2.dilate(silhouette, np.ones((53, 53), np.uint8)) != 0
    ring &= cv2.dilate(occupied[region], np.ones((33, 33), np.uint8)) == 0
    ring &= np.isfinite(z)
    if ring.sum() < 100 or np.median(np.abs(z[ring])) > 7.:
        return None
    observed = z[(silhouette > 0) & np.isfinite(z)] - np.median(z[ring])
    if len(observed) < .8*silhouette.sum():
        return None
    contour = contour + np.array([sx, sy], dtype=np.int32)
    if family in ("H", "B") and vertices == 4:
        stripe = ridge_mask(rgb, silhouette, silhouette)
        if stripe is not None and (observed > 10).sum() >= 30:
            band = cv2.findNonZero(stripe[:, :, 0])
            if band is not None:
                estimate = lying_profile(band+[sx, sy], contour, layout, k, samples)
                if estimate is not None:
                    return estimate
    if not {"B": vertices == 4, "C": vertices >= 8, "H": vertices == 6}[family]:
        return None
    candidates = []
    for key, nominal in MODELS[family].items():
        dims = samples[key][1] if key in samples else nominal
        for face in box_faces(dims) if family == "B" else (dims,):
            height = face[-1]
            count = np.count_nonzero(np.abs(observed-height) <= TOLERANCE_MM)
            if count < 30:
                continue
            if family == "B":
                xy, axis, width, length = rectangle(contour, layout, k, height)
                planar = [width, length]
            else:
                fit = (upright_hex if family == "H" else upright_round)(contour, layout, k, height)
                if fit is None:
                    continue
                xy, axis, width = fit
                planar = [width]
            if np.all(np.abs(np.subtract(planar, face[:-1])) <= TOLERANCE_MM):
                candidates.append((key, xy, axis, planar, height, count))
    if not candidates:
        return None
    # Interior stereo readings on white plastic often extend down to the mat.
    # Resolve competing models only when the upper surface supports just one.
    codes = {item[0] for item in candidates}
    if len(codes) > 1:
        upper = np.percentile(observed, 85)
        supported = {key for key, _, _, _, h, _ in candidates if abs(h-upper) <= TOLERANCE_MM}
        if len(supported) != 1:
            return dict(candidates=sorted(codes))
        candidates = [c for c in candidates if c[0] in supported]
    key, xy, axis, planar, height, count = candidates[0]
    if key not in samples:
        return None
    choices = sorted({c[4] for c in candidates})
    if len(choices) > 1:
        # If two short edges fit, keep both heights, never pick one arbitrarily.
        if family != "B" or max(samples[key][1]) in choices:
            return dict(candidates=[key])
        xy = np.mean([c[1] for c in candidates], axis=0)
        planar = np.mean([c[3] for c in candidates], axis=0)
    pose = {"B": "lying_cuboid" if height < max(samples[key][1]) else "upright_cuboid",
            "H": "upright_hexagonal_prism", "C": "upright_cylinder"}
    return dict(model=key, pose=pose[family], method="white_profile",
                xy_mm=xy.round(1).tolist(), axis_base=axis.round(7).tolist(),
                dims_mm=np.round(planar, 1).tolist(), height_choices_mm=choices,
                nominal_height_mm=height if len(choices) == 1 else None,
                depth_support_px=int(count), outline=cv2.convexHull(contour).reshape(-1, 2).tolist())


def lying_profile(band, contour, layout, k, samples):
    """Fit the two ridges and cap span of a bright prism for classification only."""
    box = cv2.boxPoints(cv2.minAreaRect(band.astype(np.float32)))
    outline = contour.reshape(-1, 2)
    rays = np.column_stack((np.vstack((box, outline)), np.ones(4+len(outline)))) @ np.linalg.inv(k).T
    rays = rays @ layout.rot.T
    choices = []
    for key, nominal in MODELS["H"].items():
        flats, length = samples[key][1] if key in samples else nominal
        levels = np.r_[np.full(4, flats), np.full(len(outline), flats/2)]
        xy = (layout.cam + rays*((layout.z+levels-layout.cam[2])/rays[:, 2])[:, None])[:, :2]
        edges = np.diff(xy[:3], axis=0)
        sizes = np.linalg.norm(edges, axis=1)
        short = np.argmin(sizes)
        if sizes[short] <= 0:
            continue
        closing = edges[short]/sizes[short]
        axis = edges[1-short]/sizes[1-short]
        # The top facet is one side of the hexagon. The full projected width
        # spans two sides. Both long edges must agree with the axial length.
        top = sizes[short]*np.sqrt(3.)
        full = np.ptp(xy[4:] @ closing)*np.sqrt(3.)/2
        along = np.ptp(xy[4:] @ axis)
        errors = [top-flats, full-flats, sizes[1-short]-length, along-length]
        if max(map(abs, errors)) <= TOLERANCE_MM:
            choices.append((key, flats, full, sizes[1-short], xy[:4].mean(axis=0), closing))
    if len(choices) != 1 or choices[0][0] not in samples:
        return None
    key, flats, height, length, xy, closing = choices[0]
    return dict(model=key, pose="lying_hexagonal_prism", method="white_profile",
                xy_mm=xy.round(1).tolist(), axis_base=closing.round(7).tolist(),
                dims_mm=np.round([height, length], 1).tolist(), nominal_height_mm=flats,
                outline=cv2.convexHull(contour).reshape(-1, 2).tolist())


def ridge_mask(image, silhouette, local):
    """Locate the two long ridges by a robust transverse intensity profile."""
    contour = max(cv2.findContours(local, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0],
                  key=cv2.contourArea)
    centre, size, angle = cv2.minAreaRect(contour)
    theta = np.deg2rad(angle + (90 if size[1] > size[0] else 0))
    axis = np.array([np.cos(theta), np.sin(theta)])
    y, x = np.indices(local.shape)
    u = (x-centre[0])*axis[0] + (y-centre[1])*axis[1]
    v = -(x-centre[0])*axis[1] + (y-centre[1])*axis[0]
    # Ignore coloured stickers around the edge while locating intensity breaks.
    b, g, r = cv2.split(image.astype(np.float32))
    usable = (silhouette > 0) & (np.abs(u) < .34*max(size)) & (r <= 1.30*b)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    rows = np.rint(v).astype(int)
    lo, hi = np.percentile(v[silhouette > 0], [1, 99]).round().astype(int)
    line = []
    for index in range(lo, hi+1):
        values = gray[usable & (rows == index)]
        line.append(np.median(values) if values.size >= 4 else np.nan)
    line = np.array(line)
    seen = np.flatnonzero(np.isfinite(line))
    n = len(line)
    if n < 18 or len(seen) < .75*n:
        return None
    gradient = np.abs(np.gradient(np.interp(np.arange(n), seen, line[seen])))
    left = np.arange(round(.12*n), round(.40*n))
    right = np.arange(round(.60*n), round(.88*n))
    i, j = [idx[np.argmax(gradient[idx])] for idx in (left, right)]
    if not .35*n < j-i < .65*n or min(gradient[i], gradient[j]) < 3.:
        return None
    stripe = ((v >= lo+i) & (v <= lo+j) & (silhouette != 0))
    return cv2.cvtColor(stripe.astype(np.uint8)*255, cv2.COLOR_GRAY2BGR)


def check_facets(image, depth, mask, layout, k, floor_bias):
    """Recover a dark flank cut off by YOLO, while excluding a bright sticker.

    A possible lying prism still needs a rectangular facet, a consistent
    projected silhouette and a measured depth drop on each side. This uses
    the existing prism fitter, including all of its depth checks.
    """
    x, y, w, h = cv2.boundingRect(mask)
    r = min(w, h)//2
    x0, y0 = max(0, x-r-10), max(0, y-r-10)
    area = np.s_[y0:y+h+r+10, x0:x+w+r+10]
    local = mask[area]
    gray = cv2.cvtColor(image[area], cv2.COLOR_BGR2GRAY)
    expanded = cv2.dilate(local, np.ones((2*r+1, 2*r+1), np.uint8))
    if not (expanded == 0).any():
        return None
    background = np.median(gray[expanded == 0])
    dark = ((gray < background*.5) & (expanded > 0)).astype(np.uint8)
    whole = cv2.morphologyEx(dark | local, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, labels = cv2.connectedComponents(whole)
    label = np.bincount(labels[local != 0]).argmax()
    whole = (labels == label).astype(np.uint8)
    intrinsics = k.copy()
    intrinsics[:2, 2] -= [x0, y0]
    floor = np.eye(4)
    floor[:3, :3] = layout.rot
    floor[:3, 3] = (layout.cam - [0., 0., layout.z+floor_bias])/1000.
    # Use the measured long ridges even when the sticker splits the upper face.
    stripe = ridge_mask(image[area], whole, local)
    pending = None
    for color in (stripe, image[area]):
        if color is None:
            continue
        result = fit_lying_prism(color, depth[area], intrinsics, whole,
                                 floor, np.zeros(2), np.zeros(3))
        if result["valid"]:
            return result
        if result.get("lying_candidate"):
            pending = result
    # The dark flank can extend into its shadow along the prism axis.
    # Keep its width, but use the axial endpoints supported by the YOLO mask.
    if pending is None and np.median(gray[local > 0]) < background:
        body = local | (dark & (image[area][:, :, 0] < background*.5))
        _, labels = cv2.connectedComponents(body)
        body = (labels == np.bincount(labels[local > 0]).argmax()).astype(np.uint8)
        ridge = ridge_mask(image[area], body, body)
        if ridge is not None and np.any(ridge[:, :, 0]):
            origin, size, angle = cv2.minAreaRect(cv2.findNonZero(ridge[:, :, 0]))
            theta = np.deg2rad(angle + (90 if size[1] > size[0] else 0))
            yy, xx = np.indices(local.shape)
            along = (xx-origin[0])*np.cos(theta)+(yy-origin[1])*np.sin(theta)
            overlap = (ridge[:, :, 0] > 0) & (local > 0)
            if overlap.any():
                lo, hi = np.percentile(along[overlap], [1, 99])
                keep = (along >= lo) & (along <= hi)
                ridge[~keep] = 0
                retry = fit_lying_prism(ridge, depth[area], intrinsics, body*keep,
                                         floor, np.zeros(2), np.zeros(3))
                if retry["valid"]:
                    return retry
    return pending


class GridDepth(HeightTracker):
    """Keep a separate history for each stationary mask and one empty-board reference."""

    def __init__(self, cfg, layout, reader, samples=None):
        super().__init__()
        self.layout, self.reader = layout, reader
        self.samples = samples
        self.parts = []
        with np.load(Path(__file__).with_name("supply_reference.npz")) as ref:
            if str(ref["serial"]) != cfg["camera_serial"]:
                raise ValueError("Empty mat belongs to another camera")
            self.raw, self.k = ref["depth_mm"], ref["k"]
        self.profile = None

    def reference(self, k):
        geometry = self.reader.geometry
        if self.profile is not geometry:
            if (not np.allclose(k, self.k) or geometry.maps is not None or
                    geometry.scale.shape != self.raw.shape):
                return False
            self.ref = np.where(self.raw > 0, (self.raw + 1000.*geometry.offset)*geometry.scale, 0.)
            y, x = np.indices(self.raw.shape)
            self.factor = -(self.layout.rot[2] @ np.linalg.inv(k) @
                            np.stack([x.ravel(), y.ravel(), np.ones(x.size)])).reshape(x.shape)
            self.profile = geometry
        return True

    def fit(self, obj, mask, depth, image, k, occupied):
        layout = self.layout
        contour = max(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
                      key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(mask)
        if min(w, h) < 12 or cv2.contourArea(contour) < .85*cv2.contourArea(cv2.convexHull(contour)):
            return None
        region = np.s_[max(0, y-30):y+h+30, max(0, x-30):x+w+30]
        local = mask[region]
        valid = (depth[region] > 0) & (self.ref[region] > 0)
        ring = cv2.dilate(local, np.ones((53, 53), np.uint8)) != 0
        ring &= cv2.dilate(occupied[region], np.ones((33, 33), np.uint8)) == 0
        ring &= valid
        if ring.sum() < 100:
            return None
        actual = depth[region]*1000.
        difference = (self.ref[region]-actual)*self.factor[region]
        # The previous mat cannot replace current measurements. Stop using
        # it when the exposed support no longer agrees with the reference.
        if np.median(np.abs(difference[ring])) > 7.:
            return None
        bias = np.median((layout.cam[2]-layout.z-actual*self.factor[region])[ring])
        centre, dims, _ = cv2.minAreaRect(contour)
        yy, xx = np.indices(local.shape)
        radius = .20 if obj["class"] == "B" else .31
        core = ((xx+max(0, x-30)-centre[0])**2 + (yy+max(0, y-30)-centre[1])**2
                < (radius*min(dims))**2) & (local != 0)
        if np.count_nonzero(core & valid) < max(30, .8*core.sum()):
            return None
        heights = difference[core & valid]
        # Remove the live offset also seen on the exposed strip of this
        # mat. Keep this correction local to the box in the current frame.
        height = np.median(heights) - np.median(difference[ring])
        if height < 10. or np.percentile(heights, 90)-np.percentile(heights, 10) > 22.:
            return None
        family = obj["class"]
        if family == "H" or height < min(dims)*(layout.cam[2]-layout.z)/k[0, 0]*1.15:
            prism = check_facets(image, depth, mask, layout, k, bias)
            if prism is not None:
                if not prism["valid"]:
                    return {"class": "H", "pose_kind": "lying_hexagonal_prism",
                            "height_reason": "check prism facet depths", "metric_valid": False,
                            "height_valid": False}
                axis = (layout.rot @ prism["closing_axis_camera"])[:2]
                xy = (layout.cam + layout.rot @ (prism["center_camera_m"]*1000))[:2]
                height = prism["height_m"]*1000
                width = prism["across_vertices_m"]*1000
                fields = dict(pose_kind="lying_hexagonal_prism", prism_length_mm=round(prism["length_m"]*1000, 1))
                return self.geometry("H", xy, axis, width, height, k, fields)
        if family == "B":
            xy, axis, width, length = rectangle(contour, layout, k, height)
            if min(width, length) <= 0:
                return None
            pose = "lying_cuboid" if length > height else "upright_cuboid"
            fields = dict(width_mm=round(width, 1), length_mm=round(length, 1), pose_kind=pose)
            return self.geometry("B", xy, axis, width, height, k, fields)
        # The raised plateau excludes lower edge pixels on the hexagonal cap.
        height = np.percentile(heights, 75)
        fit = upright_hex(contour, layout, k, height)
        if fit is not None:
            xy, axis, width = fit
            fields = dict(span_mm=round(width*2/np.sqrt(3), 1), span_kind="long diagonal",
                          pose_kind="upright_hexagonal_prism")
            return self.geometry("H", xy, axis, width, height, k, fields)
        return None

    def geometry(self, family, xy, axis, width, height, k, fields):
        layout = self.layout
        foot = (np.r_[xy, layout.z]-layout.cam) @ layout.rot
        middle = np.r_[xy, layout.z+height/2]
        delta = np.r_[axis, 0.]*width/2
        line = project((np.array([middle-delta, middle+delta])-layout.cam) @ layout.rot, k)
        du, dv = line[1]-line[0]
        return {**fields, "class": family, "metric_valid": True, "height_valid": True,
                "height_mm": round(float(height), 1), "ground_center_camera_mm": foot.tolist(),
                "grasp_line_px": line.round(1).tolist(),
                "grasp_image_angle_deg": round(float(np.rad2deg(np.arctan2(dv, du)) % 180), 1),
                "measurement": "mat_reference"}

    def update(self, observations, depth, k, rect, occupied, exclusion, depth_stamp, status, image=None,
               *, object_only=False):
        # Preserve the original round-cap fitter, including its depth rejection.
        rounds = [entry for entry in observations if entry[0]["class"] == "C"]
        super().update(rounds, depth, k, rect, occupied, exclusion, depth_stamp, status, image,
                       object_only=object_only)
        previous, self.parts = self.parts, []
        for obj, _, mask in observations:
            if obj["class"] == "C":
                if self.samples and depth is not None and self.reference(k):
                    track = next((t for t in self.tracks if t.matches(obj)), None)
                    if track is not None:
                        filtered, _ = track.filtered_depth(depth, depth_stamp)
                        self.preview_profile(obj, mask, filtered, image, k, occupied)
                continue
            obj["height_valid"] = False
            if ("mask_centroid_px" not in obj or depth is None or not self.reference(k)):
                obj["reason"] = "check empty mat and camera"
                continue
            index = next((i for i, t in enumerate(previous) if t.matches(obj)), None)
            track = new_height_track(obj, rect) if index is None else previous.pop(index)
            self.parts.append(track)
            filtered, _ = track.filtered_depth(depth, depth_stamp)
            if filtered is None:
                obj["reason"] = "hold still"
                continue
            result = self.fit(obj, mask, filtered, image, k, occupied)
            if not result:
                track.identity_history.clear()
                obj["reason"] = "check contour and reference"
                self.preview_profile(obj, mask, filtered, image, k, occupied)
                continue
            obj["yolo_class"] = obj["class"]
            obj.update(result)
            obj.pop("reason", None)
            if depth_stamp > track.identity_stamp:
                obj["identity"] = preview_identity(obj, track.identity_history)
                track.identity_stamp = depth_stamp
            self.preview_profile(obj, mask, filtered, image, k, occupied)

    def preview_profile(self, obj, mask, depth, image, k, occupied):
        if (not self.samples or depth is None or image is None or obj.get("also_detected_as")
                or "mask_centroid_px" not in obj):
            return
        z = np.where((depth > 0) & (self.ref > 0),
                     (self.ref-depth*1000.)*self.factor, np.nan)
        x, y, w, h = cv2.boundingRect(mask)
        region = np.s_[max(0, y-30):y+h+30, max(0, x-30):x+w+30]
        ring = cv2.dilate(mask[region], np.ones((53, 53), np.uint8)) != 0
        ring &= cv2.dilate(occupied[region], np.ones((33, 33), np.uint8)) == 0
        ring &= np.isfinite(z[region])
        if ring.sum() < 100 or np.median(np.abs(z[region][ring])) > 7.:
            return
        estimate = match_surface(mask, z-np.median(z[region][ring]), self.layout, k)
        if estimate is None:
            # Only for the outline estimate. Use actual readings in this
            # exposure if the temporal median dropped intermittent pixels.
            current = getattr(self.reader, "depth", None)
            if current is not None:
                extra = (mask != 0) & (depth == 0) & (current > 0) & (self.ref > 0)
                z[extra] = (self.ref[extra]-current[extra]*1000.)*self.factor[extra]
            estimate = white_profile(obj["class"], mask, image, z, occupied,
                                     self.layout, k, self.samples)
        if estimate and "candidates" in estimate:
            obj["profile_candidates"] = estimate["candidates"]
            return
        if estimate is not None:
            obj["profile_estimate"] = estimate
