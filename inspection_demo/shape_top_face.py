"""Separate upper-face pixels from the visible sides and fit the metric top outline."""

import cv2
import numpy as np

from robot1.center import _fit_outline


# Measure signed distance to the top plane along its normal, in metres.
TOP_BAND_M = .003
SIDE_GAP_M = .005
FLOOR_GAP_M = .006


def _top_support(depth, mask, intrinsics, floor_from_camera, plane_origin, plane_normal, support_coeffs):
    """Classify measured depths without filling across a known side pixel."""
    u = (np.arange(depth.shape[1]) - intrinsics[0, 2]) / intrinsics[0, 0]
    v = (np.arange(depth.shape[0]) - intrinsics[1, 2]) / intrinsics[1, 1]
    valid = mask & np.isfinite(depth) & (depth > 0)
    safe_depth = np.where(valid, depth, 0.)

    def distance(origin, normal):
        camera_normal = floor_from_camera[:3, :3].T @ normal
        offset = (floor_from_camera[:3, 3] - origin) @ normal
        return safe_depth * (u * camera_normal[0] + v[:, None] * camera_normal[1] + camera_normal[2]) + offset

    to_top = distance(plane_origin, plane_normal)
    support_origin = np.r_[plane_origin[:2], support_coeffs[2]]
    support_normal = np.r_[-support_coeffs[:2], 1.]
    support_normal /= np.linalg.norm(support_normal)
    above_floor = distance(support_origin, support_normal) > FLOOR_GAP_M
    top = valid & (np.abs(to_top) <= TOP_BAND_M)
    side = valid & (to_top <= -SIDE_GAP_M) & above_floor
    obscured = mask & (~valid | (to_top >= SIDE_GAP_M))
    return top.astype(np.uint8), side.astype(np.uint8), valid, obscured


def _outline_has_depth_gap(contour, obscured):
    """Detect a sustained border cut by unknown depth rather than an observed edge."""
    # Isolated depth holes stay eligible for the measured-area quality test.
    stencil = np.ones((3, 3), np.uint8)
    gaps = cv2.erode(obscured.astype(np.uint8), stencil, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    near_gap = cv2.dilate(gaps, np.ones((5, 5), np.uint8))
    x, y = contour[:, 0].T
    touching = near_gap[y, x].astype(bool)
    if not touching.any():
        return False
    # A single border segment may cross the contour array's endpoint.
    runs = np.diff(np.r_[False, touching, touching, False].astype(np.int8))
    lengths = np.flatnonzero(runs == -1) - np.flatnonzero(runs == 1)
    return lengths.max() >= max(5, np.ceil(.04 * len(contour)))


def _intersect(pixels, intrinsics, floor_from_camera, plane_origin, axes, normal):
    """Intersect undistorted image rays with the top plane; return metric plane XY."""
    camera_rays = np.column_stack(((pixels[:, 0] - intrinsics[0, 2]) / intrinsics[0, 0],
                                   (pixels[:, 1] - intrinsics[1, 2]) / intrinsics[1, 1],
                                   np.ones(len(pixels))))
    floor_rays = camera_rays @ floor_from_camera[:3, :3].T
    camera_origin = floor_from_camera[:3, 3] - plane_origin
    along_normal = floor_rays @ normal
    if np.any(along_normal >= -.1) or camera_origin @ normal <= 0:
        raise ValueError("grazing_top_face")
    optical_depth = -(camera_origin @ normal) / along_normal
    return (camera_origin + optical_depth[:, None] * floor_rays) @ axes


def _ideal_boundary(fit, family):
    center = fit["xy"]
    width, depth = fit["dimensions_xy"]
    if family == "C":
        angles = np.arange(64) * np.pi / 32
        offsets = width / 2 * np.column_stack((np.cos(angles), np.sin(angles)))
        span = np.array([[-width / 2, 0.], [width / 2, 0.]])
    elif family == "H":
        angles = fit["yaw"] + np.pi / 6 + np.arange(6) * np.pi / 3
        offsets = depth / 2 * np.column_stack((np.cos(angles), np.sin(angles)))
        span = offsets[[0, 3]]
    else:
        c, s = np.cos(fit["yaw"]), np.sin(fit["yaw"])
        rotation_t = np.array([[c, s], [-s, c]])
        offsets = np.array([[width, depth], [-width, depth], [-width, -depth], [width, -depth]])
        offsets = offsets @ rotation_t / 2
        span = offsets[[0, 2]]
    return center + offsets, center + span


def _project(points, plane_origin, axes, floor_from_camera, intrinsics):
    floor_xyz = plane_origin + points @ axes.T
    camera_xyz = (floor_xyz - floor_from_camera[:3, 3]) @ floor_from_camera[:3, :3]
    screen = camera_xyz @ intrinsics.T
    return camera_xyz, screen[:, :2] / screen[:, 2, None]


def fit_top_face(depth, k, mask, floor_from_camera, origin_xy, top_coeffs, family, *, support_coeffs=None):
    """Measure a complete B/C/H top in a metric plane using aligned optical Z.

    top_coeffs describes z = (xy - origin_xy) @ top_coeffs[:2] + top_coeffs[2]
    in the floor frame, which uses metres. support_coeffs optionally defines
    the local floor by the same equation. top_mask and side_mask preserve
    observed pixels even if the fitted dimensions or center must be withheld.
    """
    depth = np.asarray(depth)
    mask = np.asarray(mask, dtype=bool)
    if depth.ndim != 2 or depth.shape != mask.shape:
        return {"valid": False, "reason": "top_grid_mismatch"}
    if family not in ("B", "C", "H"):
        return {"valid": False, "reason": "unknown_top_family"}

    k = np.asarray(k, dtype=float)
    transform = np.asarray(floor_from_camera, dtype=float)
    origin_xy = np.asarray(origin_xy, dtype=float)
    coeffs = np.asarray(top_coeffs, dtype=float)
    support = np.zeros(3) if support_coeffs is None else np.asarray(support_coeffs, dtype=float)
    if (k.shape != (3, 3) or transform.shape != (4, 4) or origin_xy.shape != (2,) or
            coeffs.shape != (3,) or support.shape != (3,) or
            not all(np.isfinite(a).all() for a in (k, transform, origin_xy, coeffs, support))):
        return {"valid": False, "reason": "invalid_top_calibration"}
    if not np.allclose(k, [[k[0, 0], 0, k[0, 2]], [0, k[1, 1], k[1, 2]], [0, 0, 1]]) or min(k[0, 0], k[1, 1]) <= 0:
        return {"valid": False, "reason": "invalid_top_intrinsics"}
    rotation = transform[:3, :3]
    if (not np.allclose(transform[3], [0., 0., 0., 1.]) or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
        return {"valid": False, "reason": "invalid_top_transform"}

    mask8 = mask.astype(np.uint8)
    x, y, w, h = cv2.boundingRect(mask8)
    if not w or not h:
        return {"valid": False, "reason": "empty_top_mask"}
    region = np.s_[y:y + h, x:x + w]
    crop_k = k.copy()
    crop_k[:2, 2] -= [x, y]
    plane_origin = np.r_[origin_xy, coeffs[2]]
    normal = np.r_[-coeffs[:2], 1.]
    normal /= np.linalg.norm(normal)
    x_axis = np.array([1., 0., coeffs[0]])
    x_axis /= np.linalg.norm(x_axis)
    axes = np.column_stack((x_axis, np.cross(normal, x_axis)))

    top, side, valid, obscured = _top_support(depth[region], mask[region], crop_k, transform,
                                             plane_origin, normal, support)
    top_mask, side_mask = np.zeros_like(mask8), np.zeros_like(mask8)
    top_mask[region], side_mask[region] = top, side
    evidence = {
        "top_mask": top_mask,
        "side_mask": side_mask,
        "top_pixel_count": int(np.count_nonzero(top)),
        "side_pixel_count": int(np.count_nonzero(side)),
    }

    if x == 0 or y == 0 or x + w == mask.shape[1] or y + h == mask.shape[0]:
        return dict(evidence, valid=False, reason="truncated_top_mask")
    if evidence["top_pixel_count"] < 30:
        return dict(evidence, valid=False, reason="insufficient_top_pixels")

    # Bridge only small missing-depth gaps; never admit measured side pixels.
    closed = cv2.morphologyEx(top, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    connected = top | (closed & mask8[region] & ~valid)
    contours, _ = cv2.findContours(connected, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return dict(evidence, valid=False, reason="missing_top_outline")
    largest = max(contours, key=cv2.contourArea)
    area_px = cv2.contourArea(largest)
    if area_px < 24 or len(largest) < 12:
        return dict(evidence, valid=False, reason="insufficient_top_outline")
    if area_px < .9 * sum(cv2.contourArea(item) for item in contours):
        return dict(evidence, valid=False, reason="fragmented_top_outline")
    if _outline_has_depth_gap(largest, obscured):
        return dict(evidence, valid=False, reason="unobserved_top_edge")
    pixels = largest[:, 0] + [x, y]
    try:
        contour = _intersect(pixels, k, transform, plane_origin, axes, normal)
        resolution = max(np.linalg.norm(_intersect(pixels + shift, k, transform, plane_origin, axes, normal) -
                                        contour, axis=1).max() for shift in ((1, 0), (0, 1)))
    except ValueError as error:
        return dict(evidence, valid=False, reason=str(error))

    fit = _fit_outline(contour, family, float(resolution))
    if not fit["valid"]:
        return dict(evidence, **fit)
    contour = contour.astype(np.float32)
    area = cv2.contourArea(contour)
    hull_area = cv2.contourArea(cv2.convexHull(contour))
    coverage = area / fit["fitted_area"]
    if not .90 <= coverage <= 1.10 or area < .95 * hull_area:
        return dict(evidence, valid=False, reason="incomplete_or_inconsistent_top_outline")
    filled = cv2.drawContours(np.zeros_like(top), [largest], -1, 1, -1)
    if np.count_nonzero(filled & top) < .85 * np.count_nonzero(filled):
        return dict(evidence, valid=False, reason="holes_in_top_depth")

    outline, span = _ideal_boundary(fit, family)
    camera_center, center_px = _project(fit["xy"][None], plane_origin, axes, transform, k)
    _, span_px = _project(span, plane_origin, axes, transform, k)
    _, outline_px = _project(outline, plane_origin, axes, transform, k)
    return dict(evidence, valid=True,
                center_camera_m=camera_center[0].tolist(), center_px=center_px[0].tolist(),
                span_m=float(np.linalg.norm(span[1] - span[0])), span_px=span_px.tolist(),
                outline_px=outline_px.tolist(), dimension_m=np.asarray(fit["dimensions_xy"]).tolist(),
                yaw_rad=fit["yaw"],
                fit_quality={"fit_residual_p95_m": fit["fit_residual_p95_m"],
                             "observed_to_fit_area": coverage, "resolution_m": float(resolution)})
