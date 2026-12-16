"""Measure object geometry above a locally fitted support surface."""
import cv2
import numpy as np

from box_depth import fit_box_depth
from lying_prism import fit_lying_prism
from round_depth import fit_round_depth
from shape_top_face import fit_top_face


def _fit_plane(points, origin, tolerance, max_rms):
    """Fit height as a function of XY, clipping depth outliers before the final fit."""
    xy = points[:, :2] - origin
    design = np.column_stack((xy, np.ones(len(points))))
    z = points[:, 2]
    selected = np.ones(len(points), dtype=bool)
    for _ in range(4):
        coefficients, _, rank, _ = np.linalg.lstsq(design[selected], z[selected], rcond=None)
        if rank != 3:
            return None
        residuals = z - design @ coefficients
        median = np.median(residuals[selected])
        mad = np.median(np.abs(residuals[selected] - median))
        cutoff = max(tolerance, min(3 * tolerance, 3 * 1.4826 * mad))
        selected = np.abs(residuals - median) <= cutoff
        if np.count_nonzero(selected) < .65 * len(points):
            return None
    selected = np.abs(residuals - median) <= tolerance
    if np.count_nonzero(selected) < .65 * len(points):
        return None
    coefficients, _, rank, _ = np.linalg.lstsq(design[selected], z[selected], rcond=None)
    residuals = z - design @ coefficients
    selected = np.abs(residuals) <= tolerance
    if rank != 3 or np.count_nonzero(selected) < .65 * len(points):
        return None
    rms = float(np.sqrt(np.mean(residuals[selected] ** 2)))
    if rms > max_rms:
        return None
    return coefficients, selected, rms


def _points(depth, k, transform, selected, x0, y0):
    y, x = np.nonzero(selected)
    # Bound the cost for large objects while retaining samples over the whole crop.
    stride = (len(x) + 3999) // 4000 or 1
    x, y = x[::stride], y[::stride]
    z = depth[y, x]
    camera = np.column_stack(((x + x0 - k[0, 2]) * z / k[0, 0],
                              (y + y0 - k[1, 2]) * z / k[1, 1], z))
    return camera @ transform[:3, :3].T + transform[:3, 3]



def _relative_tilt_deg(first, second):
    top = np.r_[-first[:2], 1.]
    floor = np.r_[-second[:2], 1.]
    cosine = (top @ floor) / (np.linalg.norm(top) * np.linalg.norm(floor))
    return float(np.rad2deg(np.arccos(np.clip(cosine, -1., 1.))))


def _upper_surface(points, origin, floor):
    """Keep a broad upper plateau when stereo depth bleeds in from the sides."""
    xy = points[:, :2] - origin
    above_floor = points[:, 2] - xy @ floor[:2] - floor[2]
    level = np.quantile(above_floor, .85)
    band = np.abs(above_floor-level) <= .003
    count = np.count_nonzero(band)
    if count < max(30, .35*len(points)):
        return None
    top = _fit_plane(points[band], origin, tolerance=.004, max_rms=.0025)
    if top is None or _relative_tilt_deg(top[0], floor) > 12.:
        return None
    coefficients, inliers, rms = top
    hull = cv2.convexHull(xy[band][inliers].astype(np.float32))
    full_hull = cv2.convexHull(xy.astype(np.float32))
    # Require a surface surrounding the center, rather than extrapolating a high edge.
    if cv2.contourArea(hull) < .30*cv2.contourArea(full_hull) or cv2.pointPolygonTest(hull, (0., 0.), False) < 0:
        return None
    return coefficients, count*np.mean(inliers)/len(points), rms


def estimate_height(depth, k, mask, floor_from_camera, *, measurement_rect, all_objects_mask=None, family=None, image=None):
    """Return height and quality metrics in mm from synchronized aligned optical Z in metres.

    The measurement rectangle, in exclusive XYXY pixel coordinates, must lie
    on the same mat as the verified reference plane. The masked object must
    rest on the mat. Nearby floor samples refine
    the reference only when they surround the object and agree with the
    reference. Other detections are excluded from these floor samples. If
    family is supplied, also fit the top outline. For hexagonal prisms,
    aligned color allows a side-resting pose to be tested against the depth.
    """
    def rejected(reason, **diagnostics):
        return {"height_valid": False, "height_reason": reason, **diagnostics}

    if depth is None or k is None:
        return rejected("waiting for synced RGB-D")
    if floor_from_camera is None:
        return rejected("waiting for support plane")
    left, top, right, bottom = measurement_rect
    mask = np.asarray(mask, dtype=np.uint8)
    x, y, width, height = cv2.boundingRect(mask)
    if min(width, height) < 12:
        return rejected("height mask too small")
    if x <= left or y <= top or x + width >= right or y + height >= bottom:
        return rejected("cut by ROI edge")

    # Sample a band on the mat close to the object so a distant floor stripe
    # does not amplify a local depth bias when the plane is extrapolated.
    reach = max(32, min(80, max(width, height)))
    x0, y0 = max(left, x - reach), max(top, y - reach)
    x1, y1 = min(right, x + width + reach), min(bottom, y + height + reach)
    crop = np.s_[y0:y1, x0:x1]
    foreground = mask[crop] != 0
    border = max(3, round(.16 * min(width, height)))
    interior = cv2.distanceTransform(foreground.astype(np.uint8), cv2.DIST_L2, 5) > border
    # Exclude every detected object and adjacent mixed-depth pixels from the floor.
    if all_objects_mask is not None:
        occupied = (all_objects_mask[crop] != 0) | foreground
    else:
        occupied = foreground
    avoid_edges = cv2.dilate(occupied.astype(np.uint8), np.ones((17, 17), np.uint8)) != 0

    local_depth = np.asarray(depth[crop], dtype=np.float32)
    valid = np.isfinite(local_depth) & (local_depth > 0)
    inside = interior & valid
    fraction = np.count_nonzero(inside) / max(1, np.count_nonzero(interior))
    diagnostics = {"height_valid_fraction": round(fraction, 3)}
    if fraction < .6 or np.count_nonzero(inside) < 30:
        return rejected("insufficient top depth", **diagnostics)

    # Apply the spatial median only where every neighbor has real depth.
    neighbors_valid = cv2.erode(valid.astype(np.uint8), np.ones((5, 5), np.uint8)) != 0
    smoothed = np.where(neighbors_valid, cv2.medianBlur(local_depth, 5), local_depth)
    top_points = _points(smoothed, k, floor_from_camera, inside, x0, y0)
    origin = np.median(top_points[:, :2], axis=0)

    floor_points = _points(smoothed, k, floor_from_camera, valid & ~avoid_edges, x0, y0)
    # Stay close to the approved support plane rather than fitting a taller
    # surface. The ceiling allows a local mat offset to be verified below.
    floor_points = floor_points[np.abs(floor_points[:, 2]) < .035]
    if len(floor_points) < 100:
        return rejected("insufficient local floor depth", **diagnostics)
    floor = _fit_plane(floor_points, origin, tolerance=.007, max_rms=.004)
    if floor is None:
        return rejected("uneven local floor depth", **diagnostics)
    floor_coeffs, floor_inliers, floor_rms = floor
    floor_xy = (floor_points[floor_inliers, :2] - origin).astype(np.float32)
    hull = cv2.convexHull(floor_xy)
    floor_lean = np.linalg.norm(floor_coeffs[:2])
    if cv2.pointPolygonTest(hull, (0., 0.), True) < .006 or floor_lean > np.tan(np.deg2rad(10)):
        return rejected("local floor does not support object position", **diagnostics)
    diagnostics["height_floor_rms_mm"] = round(floor_rms * 1000, 1)

    if family in ("B", "C"):
        if family == "B":
            face = fit_box_depth(depth, k, mask, floor_from_camera, origin, floor_coeffs,
                                 image=image, all_objects_mask=all_objects_mask)
        else:
            face = fit_round_depth(depth, k, mask, floor_from_camera, origin, floor_coeffs)
        if face["valid"]:
            return {"height_valid": True, "height_method": "upright_cuboid" if family == "B" else "upright_cylinder",
                    "height_mm": round(float(face["height_m"])*1000, 1), "top_face": face, **diagnostics}
        # Keep any reliable height separately if the width or outline is uncertain.
        diagnostics["top_face"] = face

    if family == "H" and image is not None:
        prism = fit_lying_prism(image, depth, k, mask, floor_from_camera, origin, floor_coeffs)
        if prism["valid"]:
            return {"height_valid": True, "height_method": "lying_regular_prism",
                    "height_mm": round(float(prism["height_m"])*1000, 1),
                    "lying_prism": prism, **diagnostics}
        if prism.get("lying_candidate"):
            if "top_mask" in prism:
                diagnostics["top_face"] = prism
            if "outline_height_candidate_m" in prism:
                diagnostics["outline_height_candidate_mm"] = round(prism["outline_height_candidate_m"]*1000, 1)
            if "top_depth_height_m" in prism:
                diagnostics["observed_top_depth_height_mm"] = round(prism["top_depth_height_m"]*1000, 1)
            return rejected(prism["reason"], **diagnostics)

    # The highest continuous surface gives the height of an upright object.
    # Use the full interior fit when the upper band does not support the center.
    surface = _upper_surface(top_points, origin, floor_coeffs)
    if surface is None:
        top = _fit_plane(top_points, origin, tolerance=.006, max_rms=.0035)
        if top is None:
            return rejected("uneven top depth", **diagnostics)
        top_coeffs, top_inliers, top_rms = top
        inlier_fraction = float(np.mean(top_inliers))
        method = "interior_plane"
    else:
        top_coeffs, inlier_fraction, top_rms = surface
        method = "upper_surface"
    tilt = _relative_tilt_deg(top_coeffs, floor_coeffs)
    normal_scale = np.linalg.norm(np.r_[-floor_coeffs[:2], 1.])
    diagnostics.update(height_top_rms_mm=round(top_rms * 1000, 1),
                       height_top_tilt_deg=round(tilt, 1),
                       height_top_inlier_fraction=round(float(inlier_fraction), 3))
    if tilt > 12.:
        return rejected("top too tilted for height", **diagnostics)
    diagnostics["height_method"] = method
    height_m = (top_coeffs[2] - floor_coeffs[2]) / normal_scale
    if height_m <= max(.003, 2 * np.hypot(floor_rms, top_rms)):
        return rejected("top too close to local floor", **diagnostics)
    if family is not None and family not in ("B", "C"):
        face = fit_top_face(depth, k, mask, floor_from_camera, origin, top_coeffs, family,
                            support_coeffs=floor_coeffs)
        if face["valid"]:
            rotation, translation = floor_from_camera[:3, :3], floor_from_camera[:3, 3]
            floor_normal = np.r_[-floor_coeffs[:2], 1.] / normal_scale
            floor_point = np.r_[origin, floor_coeffs[2]]
            top_center = np.asarray(face["center_camera_m"])
            center_height = float((rotation @ top_center + translation - floor_point) @ floor_normal)
            if center_height > max(.003, 2*np.hypot(floor_rms, top_rms)):
                height_m = center_height
                face["body_camera_m"] = top_center - rotation.T @ floor_normal * (height_m/2)
            else:
                face.update(valid=False, reason="top center too close to floor")
        diagnostics["top_face"] = face
    return {"height_valid": True, "height_mm": round(float(height_m) * 1000, 1), **diagnostics}
