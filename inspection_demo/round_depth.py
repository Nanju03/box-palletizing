"""Measure an upright circular cylinder on a measured support plane from RGB-D segmentation."""
import cv2
import numpy as np
from scipy.optimize import least_squares


_ANGLES = np.linspace(0., 2*np.pi, 80, endpoint=False)
_CIRCLE = np.column_stack((np.cos(_ANGLES), np.sin(_ANGLES)))


def _reject(reason):
    return {"valid": False, "reason": reason}


def _project(points, k):
    return points[:, :2] / points[:, 2:] * k.diagonal()[:2] + k[:2, 2]


def _fit_rings(height, contour, k, normal, floor_point, basis):
    # Fit the union of the two projected disks to the external YOLO outline. A side
    # visible at oblique incidence adds to the silhouette without enlarging the cap.
    circle = _CIRCLE @ basis
    directions = _CIRCLE[::2].T
    observed = (contour @ directions).max(axis=0)
    center_ray = np.r_[(contour.mean(axis=0)-k[:2, 2])/k.diagonal()[:2], 1.]
    midpoint = center_ray * ((normal @ floor_point + height/2.) / (normal @ center_ray))
    seed = midpoint - normal * (height/2.)
    radius = max(np.ptp(contour, axis=0)) * midpoint[2] / (2.*min(k.diagonal()[:2]))

    def rings(params):
        x, y, r = params
        base = seed + np.array([x, y]) @ basis
        bottom = base + r*circle
        return base, _project(bottom, k), _project(bottom + height*normal, k)

    def error(params):
        _, bottom, top = rings(params)
        return (np.concatenate((bottom, top)) @ directions).max(axis=0) - observed

    fit = least_squares(error, [0., 0., radius], bounds=([-radius, -radius, .25*radius],
                        [radius, radius, 2*radius]), loss="soft_l1", max_nfev=30)
    base, bottom, top = rings(fit.x)
    return base, fit.x[2], bottom, top, float(np.percentile(np.abs(fit.fun), 95))


def _hexagon_fits_better(contour, k, base, basis, normal, radius, height, bottom, top,
                         observed_cap, offset):
    """Compare circular and six-sided footprints at the depth-measured cap height."""
    directions = _CIRCLE.T
    measured = (contour @ directions).max(axis=0)
    circle_residual = (np.vstack((bottom, top)) @ directions).max(0) - measured
    circle_rms = float(np.sqrt(np.mean(circle_residual**2)))
    # A subpixel circular fit leaves little evidence for a different silhouette.
    if circle_rms < .35:
        return False
    angles = np.arange(6)*np.pi/3.

    def rings(params):
        x, y, scale, yaw = params
        hexagon = np.column_stack((np.cos(angles+yaw), np.sin(angles+yaw)))
        lower = base + np.array([x, y]) @ basis + (radius*scale*hexagon) @ basis
        return _project(lower, k), _project(lower + height*normal, k)

    def residuals(params):
        return (np.vstack(rings(params)) @ directions).max(axis=0) - measured

    # A regular hexagon repeats every 60 degrees. Seed from the best coarse
    # orientation before fitting its pose and radius to the same contour.
    seeds = ([0., 0., 1.05, yaw] for yaw in np.linspace(0., np.pi/3., 12, endpoint=False))
    initial = min(seeds, key=lambda seed: np.mean(residuals(seed)**2))
    shift = .20*radius
    fit = least_squares(residuals, initial, loss="soft_l1", max_nfev=25,
                        bounds=([-shift, -shift, .9, initial[3]-.20],
                                [shift, shift, 1.18, initial[3]+.20]))
    hex_rms = float(np.sqrt(np.mean(fit.fun**2)))
    gain = circle_rms - hex_rms
    if hex_rms > .70*circle_rms or gain < .20:
        return False

    # Verify that actual top-height pixels also lie on the fitted hexagonal cap.
    cap = np.zeros(observed_cap.shape, dtype=np.uint8)
    top_hex = rings(fit.x)[1]
    if gain < .30:
        # Small silhouettes can differ by a fraction of a pixel. In such a tie
        # also require the independently measured top boundary to favor six edges.
        cap_uv = np.column_stack(np.nonzero(observed_cap))[:, ::-1] + offset
        cap_extent = (cv2.convexHull(cap_uv.astype(np.float32))[:, 0] @ directions).max(0)
        circle_cap_error = (top @ directions).max(0)-cap_extent
        hex_cap_error = (top_hex @ directions).max(0)-cap_extent
        if np.mean(hex_cap_error**2) >= np.mean(circle_cap_error**2):
            return False
    cv2.fillConvexPoly(cap, np.rint(top_hex-offset).astype(np.int32), 1)
    cap = cv2.dilate(cap, np.ones((3, 3), np.uint8))
    return np.mean(cap[observed_cap]) >= .85


def fit_round_depth(depth, k, mask, floor_from_camera, origin_xy, floor_coeffs):
    """Fit unknown cylinder dimensions. Inputs are aligned optical Z and geometry in metres.

    Pixel masks label observed surfaces only. A missing or inconsistent height
    inside the projected top cannot support a wall observation. The projected
    far wall is hidden by the cap and the front wall.
    """
    mask = np.asarray(mask, dtype=np.uint8)
    x, y, w, h = cv2.boundingRect(mask)
    if depth is None or depth.shape != mask.shape or min(w, h) < 14:
        return _reject("cylinder needs a resolved RGB-D silhouette")
    if x == 0 or y == 0 or x+w >= mask.shape[1] or y+h >= mask.shape[0]:
        return _reject("truncated cylinder silhouette")

    region = np.s_[y:y+h, x:x+w]
    local = (mask[region] > 0).astype(np.uint8)
    contours, _ = cv2.findContours(local, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if len(contours) != 1:
        return _reject("incomplete cylinder silhouette")
    contour = contours[0].reshape(-1, 2) + [x, y]
    rotation = floor_from_camera[:3, :3]
    up = np.r_[-floor_coeffs[:2], 1.]
    normal = rotation.T @ (up / np.linalg.norm(up))
    floor_point = rotation.T @ (np.r_[origin_xy, floor_coeffs[2]] - floor_from_camera[:3, 3])
    distance = floor_point @ normal
    tangent = rotation[0] - (rotation[0] @ normal)*normal
    tangent /= np.linalg.norm(tangent)
    basis = np.stack((tangent, np.cross(normal, tangent)))
    v, u = np.indices(local.shape)
    rays = np.stack(((u+x-k[0, 2])/k[0, 0], (v+y-k[1, 2])/k[1, 1], np.ones_like(u)), axis=-1)
    cosine = rays @ normal
    if distance >= 0 or np.max(cosine) >= -.22:
        return _reject("cylinder top viewed at grazing incidence")
    z = np.asarray(depth[region], dtype=float)
    valid = (local != 0) & np.isfinite(z) & (z > 0.)
    heights = z*cosine - distance
    if valid.sum() < max(30, .5*np.count_nonzero(local)):
        return _reject("insufficient cylinder depth")
    height = float(np.percentile(heights[valid], 85))
    if not .006 < height < -.75*distance:
        return _reject("cylinder top not supported by depth")

    # The upper plateau can survive stereo edge mixing and biased depths on a
    # printed cap. Require support distributed around the cap before accepting it.
    base, _, _, top_ring, _ = _fit_rings(height, contour, k, normal, floor_point, basis)
    cap_xy = (rays*((distance+height)/cosine)[:, :, None] - base) @ basis.T
    cap_px = np.zeros_like(local)
    cv2.fillConvexPoly(cap_px, np.rint(top_ring-[x, y]).astype(np.int32), 1)
    interior = cv2.distanceTransform(np.pad(cap_px, 1), cv2.DIST_L2, 5)[1:-1, 1:-1] > max(2., .12*min(w, h))
    samples = interior & valid
    if samples.sum() < max(30, .65*interior.sum()):
        return _reject("insufficient cap depth")
    level = np.percentile(heights[samples], 80)
    plateau = samples & (np.abs(heights-level) <= .0035)
    if plateau.sum() < max(25, .28*samples.sum()):
        return _reject("no broad cylinder cap plateau")
    height = float(np.median(heights[plateau]))
    supported_xy = cap_xy[plateau]
    hull = cv2.convexHull(supported_xy.astype(np.float32))
    full = cv2.convexHull(cap_xy[interior].astype(np.float32))
    if (cv2.contourArea(hull) < .30*cv2.contourArea(full)
            or cv2.pointPolygonTest(hull, (0., 0.), False) < 0 or height <= .006):
        return _reject("cap depth does not span the cylinder center")
    base, radius, bottom_ring, top_ring, error = _fit_rings(height, contour, k, normal, floor_point, basis)
    silhouette = np.zeros_like(local)
    outline = np.rint(np.concatenate((bottom_ring, top_ring)) - [x, y]).astype(np.int32)
    cv2.fillConvexPoly(silhouette, cv2.convexHull(outline), 1)
    iou = np.count_nonzero(local & silhouette)/np.count_nonzero(local | silhouette)
    # The segmentation head predicts the boundary on a four-pixel prototype grid.
    if error > max(2.25, .045*min(w, h)) or iou < .92:
        return _reject("silhouette disagrees with upright cylinder")
    cap_depth = valid & (np.abs(heights-height) <= .0045)
    if _hexagon_fits_better(contour, k, base, basis, normal, radius, height, bottom_ring,
                            top_ring, cap_depth, np.array([x, y])):
        return _reject("six-sided silhouette and cap depth favor an upright hexagonal prism")
    rms = float(np.sqrt(np.mean((heights[plateau]-height)**2)))

    # A cap pixel is a ray that hits the top disk and whose measured height agrees.
    along_cap = (distance+height)/cosine
    cap_radial = np.linalg.norm((rays*along_cap[:, :, None]-base) @ basis.T, axis=-1)
    metres_per_pixel = float(np.median(along_cap)/min(k.diagonal()[:2]))
    top = cap_depth & (cap_radial < radius-.5*metres_per_pixel)

    # Test a wall return against the cylinder shell AND the visible (near) ray
    # intersection. Low-depth samples on the label and far-wall returns stay unknown.
    ray_xy = rays @ basis.T
    base_xy = base @ basis.T
    a = np.sum(ray_xy**2, axis=-1)
    b = ray_xy @ base_xy
    c = base_xy @ base_xy - radius**2
    discriminant = b**2-a*c
    wall_z = (b-np.sqrt(np.maximum(discriminant, 0.)))/np.maximum(a, 1.e-12)
    wall_height = wall_z*cosine - distance
    radial = np.linalg.norm(np.where(valid, z, 0.)[:, :, None]*ray_xy - base_xy, axis=-1)
    # A one-pixel wall at near-normal incidence has no separable depth sample.
    # Restrict returns to the front-facing half of the shell and away from both rims.
    side = (valid & (cap_radial > radius+.5*metres_per_pixel) & (discriminant >= 0.)
            & (wall_z > 0.) & (wall_height > 0.) & (wall_height < height)
            & (heights > .0045) & (heights < height-.005)
            & (np.abs(radial-radius) <= 1.5*metres_per_pixel)
            & (np.abs(z-wall_z) <= max(.006, 4.*metres_per_pixel)))
    unknown = (local != 0) & ~(top | side)
    evidence = {}
    for name, selection in (("top", top), ("side", side), ("unknown", unknown)):
        output = np.zeros_like(mask, dtype=np.uint8)
        output[region] = selection
        evidence[name+"_mask"] = output
    return {"valid": True, "height_m": height, "diameter_m": float(2.*radius),
            "center_camera_m": base + .5*height*normal, "top_center_camera_m": base + height*normal,
            "normal_camera": normal, "top_outline_px": top_ring,
            "diameter_line_px": top_ring[[0, len(top_ring)//2]],
            "top_depth_height_m": height, "outline_iou": float(iou),
            "outline_error_px": error, "top_depth_rms_m": rms, **evidence}
