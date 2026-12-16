"""Convert the read-only supply_grid JSON stream to four observation records."""
from parcel_store import check, vector

# Team ObjectData v1.0 catalogue and the measured alternatives used by grid_models.
# Each pair is (local nominal value, team value), in mm.
BOX_EDGES = {
    "B1": ((40, 40), (44, 45), (70, 70)), "B2": ((42, 42), (45, 45), (80, 80)),
    "B3": ((55, 55), (57, 58), (71, 72)), "B4": ((66, 66), (70, 70)),
    "B5": ((45, 45), (56, 56), (76, 76)), "B6": ((60, 60), (110, 110)),
}
ROUND_EDGES = {"C1": (50, 80), "C2": (64, 60), "C3": (72, 110), "C4": (80, 45),
               "H1": (52, 70), "H2": (62, 50), "H3": (69, 90)}


def catalogue_height(code, posture, row, replay):
    if code in ROUND_EDGES:
        return ROUND_EDGES[code][0 if posture.startswith("lying_") else 1]
    check(code in BOX_EDGES, "unknown model")
    item = row["items"][0]
    value = row.get("grasp_preview", {}).get("model_height_mm")
    if value is None:
        value = item.get("nominal_height_mm")
    if replay and value is None and row["status"] == "matched":
        # Legacy recordings have no preview. Resolve only an unambiguous edge.
        dim = item["dims_mm"][-1]
        matches = [team for local, team in BOX_EDGES[code] if abs(local-dim) <= 4]
    else:
        matches = [team for local, team in BOX_EDGES[code] if local == value]
    return matches[0] if len(matches) == 1 else None


def snapshot(grid, replay=False):
    check(isinstance(grid, dict) and isinstance(grid.get("zones"), list), "expected grid.zones")
    result = []
    for row in grid["zones"]:
        check(isinstance(row, dict) and row.get("status") in ("matched", "measured_only", "estimated"),
              "not a complete grid")
        check(isinstance(row.get("items"), list) and len(row["items"]) == 1, "one item per zone required")
        item = row["items"][0]
        check(isinstance(item, dict), "invalid grid item")
        code, name = item["model"], item["object_id"]
        check(isinstance(code, str) and code and item["family"] == code[0], "inconsistent family")
        posture = item["pose"] or ("upright_cylinder" if code.startswith("C") else None)
        check(isinstance(posture, str), "unknown posture")
        if not replay:
            check(row.get("locked") is True and row.get("object_id") == name and
                  row.get("confirmed_model") == code and row.get("confirmed_pose") == posture,
                  "grid not locked or confirmation mismatch")
        estimated = row["status"] == "estimated"
        check(estimated == (item["method"] in ("white_profile", "surface_model")),
              "measurement provenance mismatch")
        dims, measured = None, None
        if not estimated:
            dims = item["dims_mm"]
            check(vector(dims, 3 if code.startswith("B") else 2), "invalid dimensions")
            measured = dims[0] if not code.startswith("B") and posture.startswith("lying_") else dims[-1]
        # Never relabel an image angle, a grasp axis or base_link as the team's world pose.
        observation = dict(zone=row["zone"], confirmed_ns=row.get("confirmed_ns"),
                           frame="base_link", xy_mm=item["xy_mm"], axis_base=item["axis_base"],
                           posture=posture, dims_mm=dims, height_mm=measured,
                           method=item["method"], status=row["status"])
        result.append(dict(id=name, type=code, height=catalogue_height(code, posture, row, replay),
                           pose=None, location="TABLE", label="UNKNOWN", observation=observation))
    check(len(result) == 4, "expected four confirmed objects")
    return sorted(result, key=lambda obj: obj["observation"]["zone"])
