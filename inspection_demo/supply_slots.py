"""Project the two supply positions into the rectified D435 image and verify occupancy."""
import cv2
import numpy as np


# Rectified color intrinsics used to select the 640 x 480 layout.
REFERENCE_K = np.array([[608.942260742, 0., 329.468078613],
                        [0., 607.384338379, 242.950775146], [0., 0., 1.]])
SLOTS_PX = {"A": (330., 195.), "B": (330., 302.)}
WORK_ROI = (143, 118, 368, 272)
RADIUS_M = .010


def project(points, k):
    homogeneous = np.asarray(points) @ k.T
    return homogeneous[..., :2] / homogeneous[..., 2:]


def rays(pixels, k):
    uv = np.asarray(pixels).reshape(-1, 2)
    return np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(k).T


def map_roi(roi, k, shape):
    """Only the saved board layout is expressed in reference-camera pixels."""
    if roi is None or tuple(roi) != WORK_ROI:
        return roi
    x, y, width, height = WORK_ROI
    bounds = np.array([[x, y], [x+width, y+height]])
    if k is None:
        projected = bounds * np.array([shape[1]/640., shape[0]/480.])
    else:
        projected = project(rays(bounds, REFERENCE_K), k)
    low, high = np.clip(np.rint(projected).astype(int), 0, [shape[1], shape[0]])
    return (*low, *(high-low))


def plane_points(directions, normal, offset):
    denom = directions @ normal
    if not np.isfinite(denom).all() or np.any(denom >= -.05) or not offset > 0:
        return None
    return directions * (-offset / denom[:, None])


def tangent(axis, normal):
    v = axis - np.dot(axis, normal)*normal
    return v / np.linalg.norm(v)


def add_grasp(obj, face, k):
    """Derive the contact midpoint, footprint center and jaw direction, in optical axes."""
    top = np.asarray(face["center_camera_m"])
    body = np.asarray(face["body_camera_m"])
    normal = (top - body) / np.linalg.norm(top-body)
    foot = 2*body - top
    obj.update(ground_center_camera_mm=np.round(foot*1000., 2).tolist(),
               ground_center_px=np.round(project(foot, k), 1).tolist(),
               support_normal_camera=np.round(normal, 6).tolist())
    if obj.get("pose_kind") == "lying_hexagonal_prism":
        return
    if obj["class"] == "B":
        closing, width = np.asarray(face["short_axis_camera"]), obj["width_mm"]
    elif obj["class"] == "C":
        # A round cap has no preferred yaw. Close perpendicular to the A-B row.
        slot_rays = rays(list(SLOTS_PX.values()), REFERENCE_K)
        row_points = plane_points(slot_rays, normal, -np.dot(foot, normal))
        if row_points is None:
            return
        closing, width = np.cross(normal, row_points[1]-row_points[0]), obj["diameter_mm"]
    else:
        # Close against two opposite flats of an upright regular hexagon.
        cap = plane_points(rays(face["outline_px"], k), normal, -np.dot(top, normal))
        if cap is None or len(cap) != 6:
            return
        mids = (cap + np.roll(cap, -1, axis=0))/2
        axes = [tangent(mids[i]-mids[i+3], normal) for i in range(3)]
        closing = max(axes, key=lambda a: abs(a[0]))
        width = float(face["span_m"])*1000*np.cos(np.pi/6)
    closing = tangent(closing, normal)
    if closing[np.argmax(np.abs(closing))] < 0:
        closing = -closing
    contacts = project([body-closing*width/2000., body+closing*width/2000.], k)
    direction = contacts[1] - contacts[0]
    obj.update(grasp_center_camera_mm=np.round(body*1000., 2).tolist(),
               grasp_height_mm=round(obj["height_mm"]/2., 2), grasp_width_mm=round(width, 1),
               grasp_closing_axis_camera=np.round(closing, 6).tolist(),
               grasp_center_px=np.round(project(body, k), 1).tolist(),
               grasp_image_angle_deg=round(float(np.rad2deg(np.arctan2(direction[1], direction[0]))) % 180., 1),
               grasp_line_px=np.round(contacts, 1).tolist())


def visible_floor(depth, k, normal, offset, ring):
    x, y, w, h = cv2.boundingRect(ring.astype(np.float32))
    crop = depth[y:y+h, x:x+w]
    mask = np.zeros_like(crop, dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(ring-[x,y]).astype(np.int32), 1)
    v, u = np.nonzero(mask)
    if len(u) < 8:
        return False
    measured = crop[v,u]
    signed = measured*(rays(np.column_stack((u+x,v+y)), k) @ normal) + offset
    return np.count_nonzero((measured > 0) & (np.abs(signed) <= .012)) >= .80*len(u)


def assess_slots(observations, depth, k, rect, plane, shape):
    objects = [o for o, _, _ in observations]
    for obj in objects:
        obj.update(slot=None, slot_distance_mm=None)
    results = {key: dict(status="unverified", radius_mm=RADIUS_M*1000., object_index=None)
               for key in SLOTS_PX}
    reference_rays = rays(list(SLOTS_PX.values()), REFERENCE_K)
    uv = (project(reference_rays, k) if k is not None else
          np.array(list(SLOTS_PX.values()))*[shape[1]/640., shape[0]/480.])
    for slot, pixel in zip(results.values(), uv):
        slot["center_px"] = np.round(pixel, 1).tolist()
    if plane is None or depth is None or k is None:
        return results, []
    normal, offset = plane[2,:3], plane[2,3]
    centers = plane_points(reference_rays, normal, offset)
    if centers is None:
        return results, []
    x, y, r, b = rect
    work = map_roi(WORK_ROI, k, shape)
    left, upper = max(x, work[0]), max(y, work[1])
    right, lower = min(r, work[0]+work[2]), min(b, work[1]+work[3])
    corners = None
    if right > left and lower > upper:
        corners = plane_points(rays([[left,upper],[right-1,upper],[right-1,lower-1],[left,lower-1]], k),
                               normal, offset)
    theta = np.arange(40)*2*np.pi/40
    lateral = tangent(np.array([1., 0., 0.]), normal)
    disk = RADIUS_M*(np.cos(theta)[:,None]*lateral + np.sin(theta)[:,None]*np.cross(normal,lateral))
    for (key, slot), center in zip(results.items(), centers):
        ring = project(center + disk, k)
        slot.update(center_camera_mm=np.round(center*1000., 2).tolist(),
                    outline_px=np.round(ring, 2).tolist())
        if not np.all((ring >= [left, upper]) & (ring < [right, lower])):
            slot["status"] = "outside_roi"
            continue
        # A partly visible object may cover the slot away from its floor pixel
        # because of parallax. Include the vertical column of the supported parcels.
        column = np.vstack((ring, project(center + .125*normal + disk, k)))
        lo, hi = column.min(axis=0), column.max(axis=0)
        valid, obscured = [], False
        for index, obj in enumerate(objects):
            bx, by, br, bb = obj["bbox_px"]
            covers = bx <= hi[0] and br >= lo[0] and by <= hi[1] and bb >= lo[1]
            if not obj.get("metric_valid") or "ground_center_camera_mm" not in obj:
                obscured |= covers
                continue
            foot = np.array(obj["ground_center_camera_mm"])/1000.
            above = np.dot(foot-center, normal)
            distance = np.linalg.norm(foot-center-above*normal)
            if abs(above) > .008 or np.dot(normal,obj["support_normal_camera"]) < np.cos(np.deg2rad(12)):
                obscured |= covers or distance <= RADIUS_M
                continue
            mm = round(float(distance)*1000., 2)
            if mm < obj.get("nearest_slot_distance_mm", float("inf")):
                obj.update(nearest_slot=key, nearest_slot_distance_mm=mm)
            if distance <= RADIUS_M + 1e-8:
                valid.append(index)
                obj.update(slot=key, slot_distance_mm=mm)
        if len(valid) > 1 or (obscured and valid):
            slot["status"] = "ambiguous"
        elif obscured:
            slot["status"] = "unverified"
        elif valid:
            index = valid[0]
            obj = objects[index]
            ready = (obj.get("identity", {}).get("status") == "matched" and
                     "grasp_closing_axis_camera" in obj)
            slot.update(status="ready" if ready else "unverified", object_index=index if ready else None)
        elif visible_floor(depth, k, normal, offset, ring):
            slot["status"] = "empty"
    return results, (np.round(corners*1000., 2).tolist() if corners is not None else [])


def draw_slots(image, slots, objects):
    for obj in objects:
        key = obj.get("nearest_slot")
        if key is not None and obj["slot"] is None:
            source = tuple(np.rint(obj["ground_center_px"]).astype(int))
            target = tuple(np.rint(slots[key]["center_px"]).astype(int))
            cv2.arrowedLine(image, source, target, (255, 245, 160), 1, cv2.LINE_AA, tipLength=.12)
    for key, slot in slots.items():
        color = (255, 255, 255) if slot["status"] in ("ready", "empty") else (25, 180, 255)
        cx, cy = np.rint(slot["center_px"]).astype(int)
        if "outline_px" in slot:
            ring = np.rint(slot["outline_px"]).astype(np.int32)
            cv2.polylines(image, [ring], True, (5, 5, 5), 4, cv2.LINE_AA)
            cv2.polylines(image, [ring], True, color, 2, cv2.LINE_AA)
        cv2.drawMarker(image, (cx,cy), color, cv2.MARKER_CROSS, 7, 1)
        label = f"{key} {slot['status']}"
        for ink, weight in (((10, 10, 10), 3), (color, 1)):
            cv2.putText(image, label, (cx+11,cy+5), cv2.FONT_HERSHEY_SIMPLEX, .45, ink, weight, cv2.LINE_AA)
