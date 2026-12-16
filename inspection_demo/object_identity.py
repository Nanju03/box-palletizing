"""Identify the physical supply models from independently measured RGB-D dimensions."""

import math


# Physical model bounds in millimetres, measured from the STL vertices in
# /home/operator/development/projects/cobot_design/택배 적제/stl/objects.
# B lists ascending edges, C lists diameter and axial length, H flat-to-flat
# distance and axial length. B1 and C2 use the operator's measurements in
# place of nominal 40×45×70 and Ø64×60. H3's 69 mm across flats is confirmed.
MODELS = {
    "B": {
        "B1": (40, 44, 70), "B2": (42, 45, 80), "B3": (55, 58, 72),
        "B4": (66, 66, 70), "B5": (45, 56, 76), "B6": (60, 60, 110),
    },
    "C": {"C1": (50, 80), "C2": (63, 60), "C3": (72, 110), "C4": (80, 45)},
    "H": {"H1": (52, 70), "H2": (62, 50), "H3": (69, 90)},
}
# Per-dimension acceptance band for this setup. Stored D435 observations of
# B1, C2 and lying H3 fit this band. Other model sizes are CAD references.
TOLERANCE_MM = 4.0
STABLE_FRAMES = 3


def _dimensions(obj):
    family = obj["class"]
    pose = obj.get("pose_kind")
    if family == "B" and pose in (None, "upright_cuboid"):
        fields = ("length_mm", "width_mm", "height_mm")
    elif family == "C" and pose in (None, "upright_cylinder"):
        fields = ("diameter_mm", "height_mm")
    elif family == "H" and pose == "lying_hexagonal_prism":
        fields = ("height_mm", "prism_length_mm")
    elif (family == "H" and pose in (None, "upright_hexagonal_prism")
          and obj.get("span_kind") == "long diagonal"):
        fields = ("span_mm", "height_mm")
    else:
        return None

    dims = [obj.get(field) for field in fields]
    if any(isinstance(value, bool) or not isinstance(value, (int, float))
           or not math.isfinite(value) or value <= 0 for value in dims):
        return None
    if family == "B":
        return sorted(dims)
    if fields[0] == "span_mm":
        # Convert the upright regular hexagon's vertex-to-vertex diagonal to
        # flat-to-flat distance, the same dimension measured in a lying pose.
        dims[0] *= math.sqrt(3) / 2
    return dims


def _label(model_id, reference):
    if model_id.startswith("B"):
        return "직육면체 " + "×".join(map(str, reference)) + " mm"
    if model_id.startswith("C"):
        return f"원기둥 지름 {reference[0]} mm · 높이 {reference[1]} mm"
    return f"육각기둥 대면 {reference[0]} mm · 축 길이 {reference[1]} mm"


def _single_frame(obj):
    result = {"status": "unmeasured", "id": None, "label": "", "reason": ""}
    family = obj.get("class")
    if family not in MODELS:
        return dict(result, status="unknown", reason="unsupported shape family")
    if not (obj.get("height_valid") and obj.get("metric_valid")):
        return dict(result, reason="incomplete depth geometry")
    if any(other != family for other in obj.get("also_detected_as", [])):
        return dict(result, status="ambiguous", reason="conflicting shape families")
    dims = _dimensions(obj)
    if dims is None:
        return dict(result, reason="missing dimensions or unsupported pose")
    candidates = [key for key, ref in MODELS[family].items()
                  if all(abs(value - target) <= TOLERANCE_MM for value, target in zip(dims, ref))]
    if not candidates:
        return dict(result, status="unknown", reason="dimensions outside model tolerance")
    if len(candidates) > 1:
        return dict(result, status="ambiguous", reason="dimensions fit multiple models",
                    candidates=candidates)
    key = candidates[0]
    return dict(result, status="matched", id=key, label=_label(key, MODELS[family][key]),
                reason="dimensions fit one model")


def identify_object(obj, history=None):
    """With a per-track history, require consecutive independent depth frames.

    The caller owns track lifetime and calls once per distinct frame. Omitting
    history evaluates a single measurement for offline catalog comparisons.
    """
    result = _single_frame(obj)
    if history is None:
        return result
    if result["status"] != "matched":
        history.clear()
        return result
    signature = (result["id"], obj.get("pose_kind"))
    if history and history[-1] != signature:
        history.clear()
    if len(history) < STABLE_FRAMES:
        history.append(signature)
    if len(history) < STABLE_FRAMES:
        return dict(result, status="pending", id=None, label="", reason="waiting for stable model")
    return result
