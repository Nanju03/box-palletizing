"""Measure a support-aligned cuboid from registered optical depth and its YOLO mask."""
from itertools import product

import cv2
import numpy as np
from scipy.optimize import least_squares

from shape_top_face import FLOOR_GAP_M, TOP_BAND_M


def _plateau(heights):
    """Locate the upper plateau, excluding isolated high stereo returns."""
    values = np.sort(heights[heights > FLOOR_GAP_M])
    if len(values) < 40:
        return None
    # Mixed stereo pixels near a silhouette often bend towards the mat. An
    # upper percentile selects the raised patch without using the single peak.
    ends = np.searchsorted(values, values + 2*TOP_BAND_M, side="right")
    counts = ends - np.arange(len(values))
    index = int(np.argmax(counts))
    level = (np.median(values[index:ends[index]]) if counts[index] >= .44*len(heights)
             else np.percentile(values, 96))
    band = values[np.abs(values-level) <= TOP_BAND_M]
    if len(band) < max(24, .10*len(heights)):
        return None
    return float(np.median(band))


def _projected_box(mask8, k, floor_point, normal, rotation, slope, height):
    """Fit the 3-D box's outer rim, including perspective shift from top to base."""
    contours, _ = cv2.findContours(mask8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if len(contours) != 1:
        return None
    contour = contours[0][:, 0].astype(float)
    xy = np.column_stack(((contour-k[:2, 2])/k.diagonal()[:2], np.ones(len(contour))))
    denom = xy @ normal
    if np.any(denom >= -.15):
        return None
    foot = xy * ((floor_point @ normal)/denom)[:, None]
    ex = rotation.T @ (np.array([1., 0., slope]) / np.hypot(1., slope))
    ey = np.cross(normal, ex)
    basis = np.stack((ex, ey))
    coords = (foot-floor_point) @ basis.T
    (dx, dy), (w, h), deg = cv2.minAreaRect(coords.astype(np.float32))
    if min(w, h) <= 0:
        return None
    init = np.array([dx, dy, np.deg2rad(deg), w, h])
    angles = np.linspace(0, 2*np.pi, 80, endpoint=False)
    axes = np.array([np.cos(angles), np.sin(angles)])
    measured = (contour @ axes).max(axis=0)
    corners = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])

    def geometry(params):
        x, y, yaw, length, width = params
        along = np.cos(yaw)*ex + np.sin(yaw)*ey
        across = np.cross(normal, along)
        base = floor_point + np.array([x, y]) @ basis
        bottom = base + corners @ np.stack((length*along, width*across))/2
        projected = np.concatenate((bottom + height*normal, bottom)) @ k.T
        return projected[:, :2]/projected[:, 2:], base, along, across

    def loss(params):
        return (geometry(params)[0] @ axes).max(axis=0) - measured

    delta = max(w, h)
    lower = [dx-delta, dy-delta, init[2]-.8, w*.30, h*.30]
    upper = [dx+delta, dy+delta, init[2]+.8, w*1.4, h*1.4]
    fit = least_squares(loss, init, bounds=(lower, upper), loss="soft_l1", max_nfev=45)
    projected, base, along, across = geometry(fit.x)
    resolution = base[2] / min(k[0, 0], k[1, 1])
    error = float(np.percentile(abs(fit.fun), 90))
    rim_limit = min(2.5, max(1.25, .032*min(cv2.boundingRect(mask8)[2:])))
    if error > 2.5*rim_limit:
        return None
    length, width = fit.x[3:]
    yaw = fit.x[2]
    if width > length:
        length, width = width, length
        yaw += np.pi/2
    center = base+height*normal
    pix = k @ center
    return dict(valid=True, center_camera_m=center.tolist(), center_px=(pix[:2]/pix[2]).tolist(),
                span_px=projected[[0, 2]].tolist(), outline_px=projected[:4].tolist(),
                span_m=float(np.hypot(length, width)), dimension_m=[float(length), float(width)],
                yaw_rad=float(yaw), fit_quality={"resolution_m": float(resolution),
                "silhouette_residual_p90_px": error}, needs_image_edges=error > rim_limit,
                box_outline_method="depth_plateau_and_silhouette")


def _image_rectangle(image, mask, k, floor_dist, normal, basis, seed, height):
    """Resolve a weak depth rim with four observed parallel/perpendicular intensity edges."""
    x, y, w, h = cv2.boundingRect(mask)
    x0, y0 = max(0, x-8), max(0, y-8)
    crop = image[y0:y+h+8, x0:x+w+8]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    # An exposure transform resolves dark-on-dark edges independently of color.
    brightened = np.rint(255*(gray/255.)**.4).astype(np.uint8)
    contrast = cv2.createCLAHE(clipLimit=3., tileGridSize=(2, 2)).apply(gray)
    detector = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD)
    lines = [detector.detect(img)[0] for img in (gray, brightened, contrast)]
    parts = [line.reshape(-1, 4) for line in lines if line is not None]
    if not parts:
        return None
    uv = np.concatenate(parts).reshape(-1, 2) + [x0, y0]
    rays = np.column_stack(((uv-k[:2, 2])/k.diagonal()[:2], np.ones(len(uv))))
    dots = rays @ normal
    if np.any(dots >= -.10):
        return None
    points = rays * (floor_dist/dots)[:, None]
    center = np.asarray(seed["center_camera_m"])
    yaw = seed["yaw_rad"]
    along = np.array([np.cos(yaw), np.sin(yaw)]) @ basis
    across = np.cross(normal, along)
    axes = np.stack((along, across))
    metric = ((points-center) @ axes.T).reshape(-1, 2, 2)
    candidates = []
    dims = np.array(seed["dimension_m"])
    pixel_size = seed["fit_quality"]["resolution_m"]
    mid = metric.mean(axis=1)
    delta = np.abs(np.diff(metric, axis=1)[:, 0])
    for i in (0, 1):
        j = 1-i
        parallel = delta[:, i] <= np.tan(np.deg2rad(10))*delta[:, j]
        extends = (delta[:, j] > .34*dims[j]) & (np.abs(mid[:, j]) < .63*dims[j])
        for sign in (-1, 1):
            distance = sign*mid[:, i]
            plausible = ((distance > .23*dims[i]) & (distance < .5*dims[i]+7*pixel_size) &
                         (np.abs(distance-.5*dims[i]) <= .33*dims[i]+2*pixel_size))
            ids = np.where(parallel & extends & plausible)[0]
            if not len(ids):
                return None
            # Retain the most coherent lines per edge to bound work on printed labels.
            order = ids[np.argsort(delta[ids, j])[::-1]]
            distinct = []
            for index in order:
                if all(abs(mid[index, i]-mid[other, i]) > .8*pixel_size for other in distinct):
                    distinct.append(index)
                if len(distinct) == 4:
                    break
            candidates.append(distinct)
    # Score full edge sets against the detector's top boundary for each edge,
    # giving preference to long coherent segments over label marks.
    best = None
    observed = mask[y0:y+h+8, x0:x+w+8].astype(bool)
    signs = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    for ids in product(*candidates):
        chosen = metric[np.asarray(ids)]
        intervals = np.array([[chosen[0, :, 0].mean(), chosen[1, :, 0].mean()],
                              [chosen[2, :, 1].mean(), chosen[3, :, 1].mean()]])
        sizes = np.diff(intervals, axis=1)[:, 0]
        if min(sizes) <= 0:
            continue
        offset = intervals.mean(axis=1)
        support = np.minimum(1., np.array([np.ptp(chosen[t, :, 1-(t//2)]) /
                             sizes[1-(t//2)] for t in range(4)]))
        # A label entirely inside the top cannot explain either complete edge pair.
        if min(support) < .27 or np.count_nonzero(support >= .65) < 2:
            continue
        excess = np.array([max(0., np.abs(chosen[t, :, 1-t//2]-offset[1-t//2]).max()
                                    - sizes[1-t//2]/2-pixel_size) for t in range(4)])
        proposed = center + offset @ axes + (signs*sizes/2) @ axes
        model_px = np.concatenate((proposed, proposed-height*normal)) @ k.T
        model_px = np.rint(model_px[:, :2]/model_px[:, 2:] - [x0, y0]).astype(np.int32)
        cap = cv2.fillConvexPoly(np.zeros_like(gray), model_px[:4], 1).astype(bool)
        hull = cv2.fillConvexPoly(np.zeros_like(gray), cv2.convexHull(model_px), 1).astype(bool)
        iou = (hull & observed).sum()/max(1, (hull | observed).sum())
        if iou < .65 or (cap & observed).sum() < .83*cap.sum():
            continue
        score = support.sum() + 4*iou - 5.*np.sum(excess)/dims.mean() - .13*np.sum(np.abs(sizes-dims)/dims)
        if best is None or score > best[0]:
            best = score, offset, sizes, support
    if best is None:
        return None
    _, offset, size, support = best
    new_center = center + offset @ axes
    if size[1] > size[0]:
        yaw += np.pi/2
        size = size[::-1]
    return new_center, yaw, size, support


def fit_box_depth(depth, k, mask, floor_from_camera, origin_xy, floor_coeffs, image=None, all_objects_mask=None):
    """Measure a cuboid on a verified local floor, in metres and camera coordinates.

    Evidence masks have image resolution. Floor and unknown pixels are inside the
    YOLO instance. Side pixels outside it require depth agreement with the model
    and connectivity to an observed side. Other instances are excluded.
    """
    mask8 = (np.asarray(mask) != 0).astype(np.uint8)
    if depth.ndim != 2 or mask8.shape != depth.shape:
        return {"valid": False, "reason": "box depth/mask size mismatch"}
    x, y, w, h = cv2.boundingRect(mask8)
    if min(w, h) < 12:
        return {"valid": False, "reason": "box below depth resolution"}
    # Include a narrow strip outside the detector mask to test for nearer occluders.
    if x == 0 or y == 0 or x+w >= depth.shape[1] or y+h >= depth.shape[0]:
        return {"valid": False, "reason": "truncated box mask"}
    pad = max(6, round(.35*max(w, h)))
    x0, y0 = max(0, x-pad), max(0, y-pad)
    region = np.s_[y0:y+h+pad, x0:x+w+pad]
    data = depth[region]
    inside = mask8[region].astype(bool)
    valid = np.isfinite(data) & (data > 0)
    yy, xx = np.indices(data.shape)
    rays = np.stack(((xx + x0-k[0, 2])/k[0, 0], (yy + y0-k[1, 2])/k[1, 1],
                     np.ones_like(xx)), axis=2)
    points = rays * np.where(valid, data, 0.)[:, :, None]
    rotation, translation = floor_from_camera[:3, :3], floor_from_camera[:3, 3]
    normal_floor = np.r_[-floor_coeffs[:2], 1.]
    normal_scale = np.linalg.norm(normal_floor)
    normal = rotation.T @ (normal_floor/normal_scale)
    floor_point = rotation.T @ (np.r_[origin_xy, floor_coeffs[2]] - translation)
    height_map = (points - floor_point) @ normal
    floor = inside & valid & (np.abs(height_map) <= FLOOR_GAP_M)

    def evidence(top, sides):
        masks = {}
        for name, chosen in (("top", top), ("side", sides), ("floor", floor),
                             ("unknown", inside & ~(top | sides | floor))):
            result = np.zeros_like(mask8)
            result[region] = chosen
            masks[name+"_mask"] = result
            masks[name+"_pixel_count"] = int(chosen.sum())
        return masks

    top = np.zeros_like(inside)
    side = np.zeros_like(inside)
    inner = cv2.erode(inside.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    height = _plateau(height_map[inner & valid])
    if height is None or height <= FLOOR_GAP_M + TOP_BAND_M:
        return dict(evidence(top, side), valid=False, reason="no resolved elevated box top")

    face = _projected_box(mask8, k, floor_point, normal, rotation, floor_coeffs[0], height)
    if face is None:
        return dict(evidence(top, side), valid=False, reason="box silhouette does not fit a cuboid")

    x_floor = np.array([1., 0., floor_coeffs[0]])
    x_floor /= np.linalg.norm(x_floor)
    x_axis = rotation.T @ x_floor
    y_axis = np.cross(normal, x_axis)
    center = np.asarray(face["center_camera_m"])
    yaw = face["yaw_rad"]
    high = inside & valid & (np.abs(height_map-height) <= TOP_BAND_M)
    weak_outline = face.pop("needs_image_edges")
    if high.sum() < .40*inside.sum() or weak_outline:
        if image is None:
            return dict(evidence(top, side), valid=False, reason="box top rim needs aligned image edges")
        refined = _image_rectangle(image, mask8, k, normal@floor_point + height, normal,
                                   np.stack((x_axis, y_axis)), face, height)
        if refined is None:
            return dict(evidence(top, side), valid=False, reason="insufficient box top edge evidence")
        center, yaw, dims, support = refined
        face.update(center_camera_m=center.tolist(), yaw_rad=float(yaw), dimension_m=dims.tolist(),
                    box_outline_method="depth_plateau_and_rgb_edges")
        face["fit_quality"]["rgb_edge_coverage"] = np.round(support, 3).tolist()
    long_axis = np.cos(yaw)*x_axis + np.sin(yaw)*y_axis
    short_axis = np.cross(normal, long_axis)
    length, width = face["dimension_m"]
    # Build the rectangular footprint and verify its complete projected silhouette.
    corners = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    top_vertices = center + corners @ np.stack((length*long_axis, width*short_axis))/2
    vertices = np.concatenate((top_vertices, top_vertices-height*normal))
    projected = vertices @ k.T
    if np.any(projected[:, 2] <= 0):
        return dict(evidence(top, side), valid=False, reason="invalid projected cuboid")
    pixels = projected[:, :2]/projected[:, 2:] - [x0, y0]
    polygon = cv2.convexHull(np.rint(pixels).astype(np.int32))
    footprint = cv2.fillConvexPoly(np.zeros_like(inside, np.uint8), polygon, 1).astype(bool)
    iou = (footprint & inside).sum() / (footprint | inside).sum()
    top_poly = cv2.fillConvexPoly(np.zeros_like(mask8[region]), np.rint(pixels[:4]).astype(np.int32), 1)
    observed_top = high & cv2.erode(top_poly, np.ones((3, 3), np.uint8)).astype(bool)
    # A missing strip or a nearer object's plateau can look like a complete
    # upper face. It must span the cuboid center before dimensions are reported.
    y_top, x_top = np.nonzero(observed_top)
    center_px = k @ center
    center_uv = center_px[:2]/center_px[2] - [x0, y0]
    if len(x_top) < 24 or cv2.pointPolygonTest(cv2.convexHull(
            np.column_stack([x_top, y_top]).astype(np.float32)), tuple(center_uv), False) < 0:
        return dict(evidence(top, side), valid=False, reason="raised box plateau misses center")
    ring = cv2.dilate(inside.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool) & ~inside
    closer = valid & (height_map > height + .009)
    if (closer & inside).sum() > .04*inside.sum() or (closer & ring).sum() > .09*ring.sum():
        return dict(evidence(top, side), valid=False, reason="nearer surface occludes box")

    # Use metric face boundaries and actual optical-depth agreement for side pixels.
    # A grazing ray can be close to a wall in Euclidean distance even if it hits
    # the floor well behind that wall, so an optical Z residual is also necessary.
    resolution = face["fit_quality"]["resolution_m"]
    extent_slack = min(.004, 1.5*resolution)
    local = points-center
    long_coord, short_coord = local @ long_axis, local @ short_axis
    bounded = (np.abs(long_coord) <= length/2+extent_slack) & (np.abs(short_coord) <= width/2+extent_slack)
    top = observed_top & bounded
    # A YOLO outline can stop midway across a visible wall. Only extend it
    # along measured wall pixels connected to the instance, within the model.
    between = (valid & footprint & (top_poly == 0) &
               (height_map > FLOOR_GAP_M) & (height_map < height-.005))
    if all_objects_mask is not None:
        others = (np.asarray(all_objects_mask)[region] != 0) & ~inside
        forbidden = cv2.dilate(others.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        between &= ~forbidden
    extra = np.zeros_like(side)
    side_counts = {}
    for axis, dimension, other_coord, other_size, axis_name in (
            (long_axis, length, short_coord, width, "long"),
            (short_axis, width, long_coord, length, "short")):
        for sign in (-1, 1):
            outward = sign*axis
            plane_offset = (center + outward*dimension/2) @ outward
            if plane_offset >= 0:  # camera lies inside this wall's inward half-space
                continue
            denominator = rays @ outward
            predicted = np.divide(plane_offset, denominator, out=np.zeros_like(data, dtype=float),
                                  where=denominator < -1.e-6)
            wall = (between & (np.abs(other_coord) <= other_size/2+extent_slack) &
                    (np.abs(local @ outward - dimension/2) <= extent_slack + .0025) &
                    (np.abs(data-predicted) <= .010 + extent_slack/np.maximum(.10, -denominator)))
            # Require a contiguous patch, since isolated stereo returns do not verify a face.
            count, labels, stats, _ = cv2.connectedComponentsWithStats(wall.astype(np.uint8), 8)
            if count > 1:
                major = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
                patch = labels == major
                if ((patch & inside).sum() >= max(8, .004*inside.sum()) and
                        np.ptp(height_map[patch]) >= .12*height):
                    side |= patch & inside
                    extra |= patch & ~inside
                    side_counts[f"{axis_name}_{'positive' if sign > 0 else 'negative'}"] = int(patch.sum())

    # When the plateau is sharply resolved, the rest of the measured object
    # must also lie on the cuboid. A lying hexagon can present a rectangular
    # central face, but its two sloping flanks cannot be cuboid walls.
    sharp = inside & valid & (np.abs(height_map - height) <= TOP_BAND_M/2)
    lower = inside & valid & (height_map > FLOOR_GAP_M) & (height_map < height - .006)
    if sharp.sum() > .20*inside.sum() and (lower & ~side).sum() > .08*inside.sum():
        return dict(evidence(top, side), valid=False, reason="observed flanks disagree with cuboid walls")
    recovered_iou = (footprint & (inside | extra)).sum() / (footprint | inside).sum()
    face["fit_quality"]["silhouette_iou"] = round(float(iou), 3)
    face["fit_quality"]["depth_supported_silhouette_iou"] = round(float(recovered_iou), 3)
    face["fit_quality"]["outside_wall_pixels"] = int(extra.sum())
    if recovered_iou < .83:
        if face["box_outline_method"] == "depth_plateau_and_rgb_edges" and iou >= .65:
            return dict(evidence(top, side), valid=False,
                        reason="box RGB top edges and projected silhouette disagree",
                        dimension_candidate_m=face["dimension_m"], height_candidate_m=height,
                        box_outline_method=face["box_outline_method"], fit_quality=face["fit_quality"])
        return dict(evidence(top, side), valid=False, reason="box silhouette incomplete or inconsistent")

    # Check that the high points extend across the projected top in both axes.
    # Dark materials can leave the peripheral depth unresolved even with a valid
    # full silhouette. Their heights must remain unclassified.
    if top.sum() < max(24, .075*inside.sum()) or (
            np.ptp(long_coord[top]) < .24*length or np.ptp(short_coord[top]) < .24*width):
        return dict(evidence(top, side), valid=False, reason="insufficient measured box top")
    missing = inside & ~valid
    if missing.sum() > .22*inside.sum() or floor.sum() > .14*inside.sum():
        return dict(evidence(top, side), valid=False, reason="insufficient cuboid depth coverage")
    top_px = projected[:4, :2]/projected[:4, 2:]
    center_px = k@center
    face.update(outline_px=top_px.tolist(), span_px=top_px[[0, 2]].tolist(),
                center_px=(center_px[:2]/center_px[2]).tolist(), span_m=float(np.hypot(length, width)))
    face.update(evidence(top, side | extra), height_m=height, body_camera_m=(center-height*normal/2).tolist(),
                long_axis_camera=long_axis.tolist(), short_axis_camera=short_axis.tolist(),
                normal_camera=normal.tolist(), visible_side_pixels=side_counts)
    return face
