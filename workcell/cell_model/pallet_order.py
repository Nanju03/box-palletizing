"""Online inspection staging and single-pallet rearrangement, in tabletop millimetres."""

import argparse
import json
import math
import random
import sys
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp, minimize, linear_sum_assignment
from scipy.sparse import coo_matrix

from build_cell import (
    BUFFER_EXTENSION_XY,
    free_buffer_sites_mm,
    BUFFER_LAYOUTS,
    INDEPENDENT_PAD_LAYOUTS,
    main_buffer_offsets,
    BUFFER_XY,
    EXTENSION_OFFSETS,
    PALLET_SIZE,
    PALLET_XY,
    STL,
)

# The mission inventory and rectangle subtraction are shared with the course planner.
COURSE_DEMO = Path.home() / "courses/cobot_design/final_project/box_palletizing/gazebo_demo"
sys.path.insert(0, str(COURSE_DEMO))
from packing import BASE_COUNTS, BASE_FRAGILE, BASE_HEAVY, CATALOG, CHALLENGE_EXTRA, Rect, subtract_spaces

DECK_W, DECK_D = (round(v * 1000) for v in PALLET_SIZE)
DECK_Z, HEIGHT_LIMIT, GAP = 40, 150, 2
LEFT, FRONT = (c * 1000 - span / 2 for c, span in zip(PALLET_XY, (DECK_W, DECK_D)))
MIN_CONTACT = 0.75
# Deck centres from a 2 mm clearance rectangle packing, measured from the front-left deck corner.
# A quarter turn refers to the object's STL frame. Duplicate kinds have interchangeable staging sites.
STAGE_DECK = {
    "C1": ((99, 27, 0), (273, 90, 0)),
    "B1": ((37, 24.5, 0), (95.5, 89, 1)),
    "H1": ((152, 32.5, 0), (272, 32.5, 0)),
    "B2": ((277, 157, 1), (24, 158, 1)),
    "B6": ((224, 168, 0),),
    "C2": ((212, 34, 0),),
    "B3": ((149, 102, 1), (76, 162, 1)),
    "B5": ((145, 168, 0),),
    "B4": ((38, 82, 0), (213, 101, 0)),
}
STAGE_BUFFER = {"C3": (1, 2), "C4": (3, 4), "H2": (5,), "H3": (6, 7)}
# Two-millimetre-separated floor bays in pallet-local XY. Additional layouts are fitted at runtime.
BAY_LAYOUTS = json.loads(Path(__file__).with_name("pallet_bays.json").read_text())
TRIANGLE = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attribute", "<u2")])


def vertices(path):
    return np.fromfile(path, TRIANGLE, offset=84)["v"]


@dataclass(frozen=True)
class Item:
    id: str
    kind: str
    label: str


@dataclass(frozen=True)
class Place:
    surface: str
    x: float
    y: float
    z: float
    turn: int = 0
    slot: int = 0
    support: str = ""


@dataclass(frozen=True)
class Move:
    item: str
    source: Place
    target: Place


@dataclass(frozen=True)
class PalletExchange:
    outgoing: tuple


def deck(x, y, turn=0, height=0, support=""):
    return Place("pallet", LEFT + x, FRONT + y, DECK_Z + height, turn, support=support)


def buffer_sites(layout="standard8"):
    if layout in INDEPENDENT_PAD_LAYOUTS:
        return {i: Place("buffer", *xyz, slot=i) for i, xyz in free_buffer_sites_mm(layout).items()}
    offsets = {i: (BUFFER_XY, xy) for i, xy in main_buffer_offsets(layout).items()}
    offsets.update({i: (BUFFER_EXTENSION_XY, xy) for i, xy in enumerate(EXTENSION_OFFSETS, 7)})
    return {
        i: Place("buffer", round((c[0] + p[0]) * 1000, 6), round((c[1] + p[1]) * 1000, 6), 10, slot=i)
        for i, (c, p) in sorted(offsets.items())
    }


BUFFERS = buffer_sites()
HANDOFF = Place("handoff", 165 * math.sqrt(3) / 2, 150 - 165 / 2, 130)


@lru_cache(None)
def shape(kind):
    points = vertices(STL / "objects" / (kind + ".stl")).reshape(-1, 3)
    low, high = points.min(axis=0), points.max(axis=0)

    def face(z):
        xy = points[np.isclose(points[:, 2], z), :2]
        return cv2.convexHull(np.ascontiguousarray(xy), clockwise=False).reshape(-1, 2)

    return high - low, face(low[2]), face(high[2])


@lru_cache(None)
def face_at(kind, turn, top=False):
    polygon = shape(kind)[2 if top else 1]
    if turn:
        return np.ascontiguousarray(np.column_stack((-polygon[:, 1], polygon[:, 0])))
    return polygon


@lru_cache(None)
def size(kind, turn):
    w, d, h = map(float, shape(kind)[0])
    return (d, w, h) if turn else (w, d, h)


@lru_cache(None)
def contact(lower, upper, relative_turn):
    a, b = face_at(lower, 0, True), face_at(upper, relative_turn)
    area, clip = cv2.intersectConvexConvex(a, b)
    if clip is None or len(clip) < 3 or cv2.pointPolygonTest(clip, (0, 0), True) < GAP:
        return 0.0
    return min(1.0, area / cv2.contourArea(b))


@lru_cache(None)
def deck_triangles():
    mesh = vertices(STL / "pallet/pallet_full_300x200.stl")
    return [
        np.ascontiguousarray(t[:, :2])
        for t in mesh[np.all(np.isclose(mesh[:, :, 2], DECK_Z), axis=1)]
        if cv2.contourArea(np.ascontiguousarray(t[:, :2])) > 1e-4
    ]


@lru_cache(maxsize=20000)
def supported_on_deck(kind, x, y, turn):
    offset = np.array([x - PALLET_XY[0] * 1000, y - PALLET_XY[1] * 1000], np.float32)
    bottom = face_at(kind, turn) + offset
    clips, area = [], 0.0
    for tri in deck_triangles():
        value, poly = cv2.intersectConvexConvex(bottom, tri)
        if value > 1e-4:
            area += value
            clips.extend(poly.reshape(-1, 2))
    if area < MIN_CONTACT * cv2.contourArea(bottom):
        return False
    hull = cv2.convexHull(np.asarray(clips, np.float32))
    return cv2.pointPolygonTest(hull, tuple(map(float, offset)), True) >= GAP


def footprint(kind, place):
    w, d, _ = size(kind, place.turn)
    return Rect(place.x - w / 2, place.y - d / 2, w, d)


def conflict(a, b):
    return (
        a.x < b.right + GAP - 1e-5
        and b.x < a.right + GAP - 1e-5
        and a.y < b.top + GAP - 1e-5
        and b.y < a.top + GAP - 1e-5
    )


def inventory(mission):
    if mission not in ("base", "challenge"):
        raise ValueError("mission must be base or challenge")
    counts = Counter(dict(zip(CATALOG, BASE_COUNTS)))
    if mission == "challenge":
        counts.update(k for k, _ in CHALLENGE_EXTRA)
    return counts


def arrivals(mission, seed, labels="random"):
    entries = []
    for k, n in zip(CATALOG, BASE_COUNTS):
        group = ["H"] * (k in BASE_HEAVY) + ["F"] * (k in BASE_FRAGILE)
        entries.extend((k, label) for label in group + ["N"] * (n - len(group)))
    if mission == "challenge":
        entries.extend(CHALLENGE_EXTRA)
    rng = random.Random(seed)
    marks = [label for _, label in entries]
    if labels == "random":
        rng.shuffle(marks)
    elif labels in ("heavy", "fragile"):
        marks = [("H" if labels == "heavy" else "F")] * len(entries)
    elif labels != "practice":
        raise ValueError("unknown label mode")
    items = [
        Item(f"{kind}-{i + 1:02d}", kind, label)
        for i, ((kind, _), label) in enumerate(zip(entries, marks))
    ]
    rng.shuffle(items)
    return items


class Staging:
    """Inspect one arrival at a time. Sorting copies in their own sites removes order dependence."""

    def __init__(self, mission, buffer_layout="standard8"):
        self.buffer_layout = buffer_layout
        self.buffers = buffer_sites(buffer_layout)
        self.counts = inventory(mission)
        self.items, self.places = {}, {}
        self.by_kind = defaultdict(list)

    def accept(self, item):
        if item.id in self.items or item.kind not in self.counts or item.label not in ("N", "H", "F"):
            raise ValueError(f"invalid or duplicate inspection {item}")
        occupants = self.by_kind[item.kind]
        if len(occupants) == self.counts[item.kind]:
            raise ValueError(f"too many {item.kind} parcels")
        sites = (
            [deck(*p) for p in STAGE_DECK[item.kind]]
            if item.kind in STAGE_DECK
            else [self.buffers[i] for i in STAGE_BUFFER[item.kind]]
        )
        order = sorted([*occupants, item], key=lambda p: (p.label, p.id))
        index = order.index(item)
        moves = []
        for j in range(len(occupants) - 1, index - 1, -1):
            old = occupants[j]
            moves.append(Move(old.id, sites[j], sites[j + 1]))
            self.places[old.id] = sites[j + 1]
        moves.append(Move(item.id, HANDOFF, sites[index]))
        self.items[item.id] = item
        self.places[item.id] = sites[index]
        self.by_kind[item.kind] = order
        return moves

    def exchange(self):
        """Simulate a confirmed replacement at the same table position after all arrivals are staged."""
        if len(self.items) != self.counts.total():
            raise ValueError("exchange requires a completely inspected batch")
        outgoing = tuple(sorted(k for k, pos in self.places.items() if pos.surface == "pallet"))
        # Two single-layer rows hold every object that can occupy one of these seven initial slots.
        second = {
            1: (40, 48),
            2: (114, 48),
            6: (187.5, 48),
            5: (258.5, 48),
            3: (45, 145),
            4: (128, 145),
            7: (207, 145),
        }
        moves = [PalletExchange(outgoing)]
        for ident, src in sorted(self.places.items()):
            if src.surface == "buffer":
                moves.append(Move(ident, src, deck(*second[src.slot])))
        return moves

    def finish(self):
        if len(self.items) != self.counts.total():
            raise ValueError("finish requires a completely inspected inventory")
        items = [p for k in sorted(self.by_kind) for p in self.by_kind[k]]
        starts = [self.places[p.id] for p in items]
        floor_area = sum(cv2.contourArea(face_at(p.kind, 0)) for p in items if p.label == "H")
        if all(p.label == "F" for p in items):
            floor_area = sum(cv2.contourArea(face_at(p.kind, 0)) for p in items)
        if floor_area > DECK_W * DECK_D:
            return "floor_area_exceeded", []
        columns = stack_options(items)
        compact, prefix = compact_staging(items, starts)
        layouts = [(compact, prefix), (starts, [])]
        if any(p.surface == "buffer" for p in compact):
            parked, extra = park_in_gaps(items, compact)
            if extra:
                layouts.insert(0, (parked, prefix + extra))

        def try_layout(goals):
            candidates = []
            for sites, moves in layouts:
                suffix = rearrange(items, sites, goals, self.buffers)
                if suffix is None:
                    continue
                candidate = moves + suffix
                if self.buffer_layout != "flow18":
                    return candidate
                candidates.append(candidate)
            return min(
                candidates,
                key=lambda path: (len(path), sum(
                    math.hypot(m.target.x - m.source.x, m.target.y - m.source.y) for m in path
                )),
                default=None,
            )

        rng = random.Random(7351)
        # Fixed subdivisions provide quick candidates. The adaptive search below packs the
        # actual inspected columns when these subdivisions do not suit a label assignment.
        for template in BAY_LAYOUTS:
            for flip_x, flip_y in ((False, False), (False, True), (True, False), (True, True)):
                bays = [
                    (DECK_W - x - w if flip_x else x, DECK_D - y - d if flip_y else y, w, d)
                    for x, y, w, d in template
                ]
                goals = fill_bays(items, layouts[0][0], columns, bays, rng)
                if goals is not None:
                    moves = try_layout(goals)
                    if moves is not None:
                        return "complete", moves
        for method in (rectangle_layouts, silhouette_layouts):
            for goals in method(items, columns, random.Random(13501)):
                moves = try_layout(goals)
                if moves is not None:
                    return "complete", moves
        return "no_checked_layout", []


def stack_options(items):
    """Enumerate legal centred columns; even four of the shortest parcels exceed 150 mm."""
    options = []

    def extend(column, turns, width, depth, height):
        options.append((column, turns, math.ceil(width), math.ceil(depth)))
        base = items[column[-1]]
        if base.label == "F":
            return
        for j, part in enumerate(items):
            if j in column or part.label == "H":
                continue
            for turn in (0, 1):
                w, d, h = size(part.kind, turn)
                if (
                    height + h <= HEIGHT_LIMIT
                    and contact(base.kind, part.kind, turns[-1] ^ turn) >= MIN_CONTACT
                ):
                    extend((*column, j), (*turns, turn), max(width, w), max(depth, d), height + h)

    for i, part in enumerate(items):
        extend((i,), (0,), *size(part.kind, 0))
    return options


def cover(indices, costs, n_items, n_bays=0):
    """Select columns covering each parcel exactly once and using at most one column per bay."""
    if len(costs) == 0:
        return None
    rows, cols = [], []
    for j, col in enumerate(indices):
        rows.extend(col)
        cols.extend([j] * len(col))
    a = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(n_items + n_bays, len(costs))).tocsc()
    result = milp(
        costs,
        integrality=np.ones(len(costs)),
        bounds=Bounds(0, 1),
        constraints=LinearConstraint(a, [1] * n_items + [0] * n_bays, 1),
        options={"node_limit": 400, "mip_rel_gap": 1.0 if n_bays else 0.035},
    )
    if result.x is None:
        return None
    selected = np.flatnonzero(result.x > 0.5).tolist()
    used = Counter(i for j in selected for i in indices[j])
    if any(used[i] != 1 for i in range(n_items)) or any(v != 1 for v in used.values()):
        return None
    return selected


def put_column(items, goals, column, x, y, rotate):
    ids, turns, _, _ = column
    z, parent = 0, ""
    for i, relative in zip(ids, turns):
        turn = rotate ^ relative
        goals[i] = deck(x, y, turn, z, parent)
        z += size(items[i].kind, turn)[2]
        parent = items[i].id


def fill_bays(items, starts, columns, bays, rng):
    choices, resources, costs = [], [], []
    floors = [
        (i, footprint(p.kind, loc))
        for i, (p, loc) in enumerate(zip(items, starts))
        if loc.surface == "pallet"
    ]
    for j, (x, y, w, d) in enumerate(bays):
        cx, cy = x + w / 2, y + d / 2
        hits = {}
        for col in columns:
            ids, turns, cw, cd = col
            for turn in (0, 1):
                a, b = (cd, cw) if turn else (cw, cd)
                if a > w or b > d:
                    continue
                base = items[ids[0]].kind
                if not supported_on_deck(base, LEFT + cx, FRONT + cy, turn):
                    continue
                if turn and all(size(items[i].kind, 0)[:2] == size(items[i].kind, 1)[:2] for i in ids):
                    continue
                obstacles = 0
                for i, r in zip(ids, turns):
                    key = (i, r ^ turn)
                    if key not in hits:
                        box = footprint(items[i].kind, deck(cx, cy, key[1]))
                        hits[key] = sum(i != other and conflict(box, old) for other, old in floors)
                    obstacles += hits[key]
                choices.append((col, cx, cy, turn))
                resources.append((*ids, len(items) + j))
                costs.append(obstacles + len(ids) * rng.uniform(-1.2, 1.2))
    selected = cover(resources, costs, len(items), len(bays))
    if selected is None:
        return None
    goals = [None] * len(items)
    for j in selected:
        put_column(items, goals, *choices[j])
    return goals


# A separating axis gives a conservative clearance for rectangles, cylinders and hexagons.
AXES = np.c_[np.cos(np.arange(12) * np.pi / 12), np.sin(np.arange(12) * np.pi / 12)]


@lru_cache(None)
def radii(kind, turn):
    points = vertices(STL / "objects" / (kind + ".stl")).reshape(-1, 3)[:, :2]
    if turn:
        points = np.c_[-points[:, 1], points[:, 0]]
    return np.max(np.abs(points @ AXES.T), axis=0)


@lru_cache(None)
def distances(kind, turn, other, other_turn):
    return radii(kind, turn) + radii(other, other_turn) + GAP


def obstructs(kind, pos, other, loc):
    delta = np.array([pos.x - loc.x, pos.y - loc.y])
    return np.all(np.abs(AXES @ delta) < distances(kind, pos.turn, other, loc.turn) - 1e-5)


def rectangle_layouts(items, columns, rng):
    """Backtrack over the lowest open floor strip using integer, padded column envelopes."""
    full_w, full_d = DECK_W - GAP, DECK_D - GAP
    resources = [c[0] for c in columns]
    for trial in range(18):
        costs = [(w + GAP) * (d + GAP) * rng.uniform(0.95, 1.05) for _, _, w, d in columns]
        chosen = cover(resources, costs, len(items))
        if chosen is None:
            continue
        physical = [columns[j][2:] for j in chosen]
        initial = (1 << len(chosen)) - 1
        visited = set()

        def search(profile, left):
            if not left:
                return []
            key = (profile, left)
            if key in visited or len(visited) >= 4500:
                return None
            visited.add(key)
            floor = min(y for _, y in profile)
            k = next(i for i, (_, y) in enumerate(profile) if y == floor)
            span = profile[k][0]
            origin = sum(w for w, _ in profile[:k])
            ids = [i for i in range(len(chosen)) if left & (1 << i)]
            if sum((physical[i][0] + GAP) * (physical[i][1] + GAP) for i in ids) > sum(
                w * (full_d - h) for w, h in profile
            ):
                return None

            def update(new):
                merged = []
                for w, y in profile[:k] + tuple(new) + profile[k + 1 :]:
                    if not w:
                        continue
                    if merged and merged[-1][1] == y:
                        merged[-1] = (merged[-1][0] + w, y)
                    else:
                        merged.append((w, y))
                return tuple(merged)

            options = []
            seen = set()
            for i in ids:
                for r, (w, d) in enumerate((physical[i], physical[i][::-1])):
                    if (w, d) in seen or w + GAP > span or floor + d + GAP > full_d:
                        continue
                    seen.add((w, d))
                    options.append((span - w - GAP, -w * d, i, r, w + GAP, d + GAP))
            for _, __, i, r, w, d in sorted(options):
                raised = (w, floor + d)
                empty = (span - w, floor)
                for right in (False, True) if span > w and k + 1 < len(profile) else (False,):
                    nxt = update((empty, raised) if right else (raised, empty))
                    trace = search(nxt, left ^ (1 << i))
                    if trace is not None:
                        x = GAP + origin + (span - w if right else 0) + (w - GAP) / 2
                        y = GAP + floor + (d - GAP) / 2
                        return [(i, x, y, r), *trace]
            neighbours = [profile[j][1] for j in (k - 1, k + 1) if 0 <= j < len(profile)]
            if neighbours:
                return search(update(((span, min(neighbours)),)), left)
            return None

        trace = search(((full_w, 0),), initial)
        if trace is None:
            continue
        for mirror_x, mirror_y in ((False, False), (True, False), (False, True), (True, True)):
            goals = [None] * len(items)
            for j, x, y, r in trace:
                col = columns[chosen[j]]
                x, y = (DECK_W - x if mirror_x else x), (DECK_D - y if mirror_y else y)
                if not supported_on_deck(items[col[0][0]].kind, LEFT + x, FRONT + y, r):
                    break
                put_column(items, goals, col, x, y, r)
            else:
                yield goals


def silhouette_layouts(items, columns, rng):
    """Pack actual projected STL outlines. Each trial moves a whole supported column as one unit."""
    resources = [c[0] for c in columns]
    envelopes = np.array(
        [np.maximum.reduce([radii(items[i].kind, r) for i, r in zip(c[0], c[1])]) for c in columns]
    )
    # Integrating squared support radii rewards rounder columns, with an XY envelope tie-break.
    costs = np.mean(envelopes**2, axis=1) + 0.1 * np.array([w * d for _, _, w, d in columns])
    rand = np.random.default_rng(rng.randrange(2**32))
    for _ in range(12):
        chosen = cover(resources, costs * rand.uniform(0.93, 1.07, len(columns)), len(items))
        if chosen is None:
            continue
        n = len(chosen)
        first, second = np.triu_indices(n, 1)
        gx = round(math.sqrt(n * DECK_W / DECK_D))
        gy = math.ceil(n / gx)
        points = np.array(
            [((x + 0.5) * DECK_W / gx, (y + 0.5) * DECK_D / gy) for y in range(gy) for x in range(gx)]
        )
        best_score = math.inf
        best_xy = best_turns = None
        for trial in range(85):
            if trial % 12 == 0 and n == len(BAY_LAYOUTS[0]):
                bays = np.array(BAY_LAYOUTS[(trial // 12) % len(BAY_LAYOUTS)])
                widths = envelopes[chosen][:, [0, 6]] * 2

                def mismatch(spans):
                    diff = spans[:, None, :] - bays[None, :, 2:]
                    return np.maximum(diff, 0).sum(axis=-1) + 0.05 * np.abs(diff).sum(axis=-1)

                normal, turned = mismatch(widths), mismatch(widths[:, ::-1])
                _, placement = linear_sum_assignment(
                    np.minimum(normal, turned) + rand.uniform(0, 5, normal.shape)
                )
                turns = (turned[np.arange(n), placement] < normal[np.arange(n), placement]).astype(int)
                initial = (bays[:, :2] + bays[:, 2:] / 2)[placement]
                if rand.integers(2):
                    initial[:, 0] = DECK_W - initial[:, 0]
                if rand.integers(2):
                    initial[:, 1] = DECK_D - initial[:, 1]
            elif best_xy is None or trial % 12 == 1:
                turns = rand.integers(2, size=n)
                initial = points[rand.permutation(len(points))[:n]] + rand.uniform(-7, 7, (n, 2))
            else:
                turns, initial = best_turns.copy(), best_xy.copy()
                swap = rand.choice(n, 2, replace=False)
                if rand.random() < 0.72:
                    initial[swap] = initial[swap[::-1]]
                if rand.random() < 0.65:
                    turns[swap[0]] ^= 1
                if rand.random() < 0.18:
                    initial += rand.uniform(-10, 10, (n, 2))

            extents = np.array(
                [np.roll(envelopes[j], 6) if r else envelopes[j] for j, r in zip(chosen, turns)]
            )
            # The 0° and 90° axes give the exact deck edge limits.
            minimum = extents[:, [0, 6]] + GAP + 0.05
            maximum = [DECK_W, DECK_D] - minimum
            thresholds = extents[first] + extents[second] + GAP + 0.35
            pairs = np.arange(len(first))

            def residual(xy):
                delta = xy.reshape(-1, 2)[second] - xy.reshape(-1, 2)[first]
                offsets = delta @ AXES.T
                overlap = thresholds - np.abs(offsets)
                axis = overlap.argmin(axis=1)
                return np.maximum(overlap[pairs, axis], 0), axis, offsets[pairs, axis]

            def objective(xy):
                depth, axis, sign = residual(xy)
                direction = (2 * depth * np.where(sign >= 0, 1, -1))[:, None] * AXES[axis]
                grad = np.zeros((n, 2))
                np.add.at(grad, first, direction)
                np.add.at(grad, second, -direction)
                return depth @ depth, grad.ravel()

            initial = np.clip(initial, minimum, maximum)
            fit = minimize(
                objective,
                initial.ravel(),
                jac=True,
                bounds=list(zip(minimum.ravel(), maximum.ravel())),
                method="L-BFGS-B",
                options={"maxiter": 120, "ftol": 1e-11, "gtol": 1e-6},
            )
            if fit.fun < best_score or trial % 12 == 0:
                best_xy, best_turns, best_score = fit.x.reshape(n, 2).copy(), turns.copy(), fit.fun
            if residual(fit.x)[0].max() > 0.20:
                continue
            goals = [None] * len(items)
            for j, (x, y), r in zip(chosen, fit.x.reshape(n, 2), turns):
                x, y = round(float(x), 3), round(float(y), 3)
                col = columns[j]
                if not supported_on_deck(items[col[0][0]].kind, LEFT + x, FRONT + y, int(r)):
                    break
                put_column(items, goals, col, x, y, int(r))
            else:
                yield goals


def park_in_gaps(items, starts):
    """Use empty floor rectangles made by temporary stacking to release physical buffer slots."""
    sites, moves = starts.copy(), []
    spaces = [Rect(LEFT + GAP, FRONT + GAP, DECK_W - 2 * GAP, DECK_D - 2 * GAP)]

    def reserve(box):
        return subtract_spaces(
            spaces, Rect(box.x - GAP, box.y - GAP, box.width + 2 * GAP, box.depth + 2 * GAP)
        )

    for part, pos in zip(items, sites):
        if pos.surface == "pallet":
            spaces = reserve(footprint(part.kind, pos))
    for i in sorted(range(len(items)), key=lambda k: -math.prod(size(items[k].kind, 0)[:2])):
        if sites[i].surface != "buffer":
            continue
        choices = []
        for turn in (0, 1):
            w, d, _ = size(items[i].kind, turn)
            for s in spaces:
                if w <= s.width and d <= s.depth:
                    for x, y in ((s.x + w / 2, s.y + d / 2), (s.right - w / 2, s.top - d / 2)):
                        if supported_on_deck(items[i].kind, x, y, turn):
                            choices.append((s.area - w * d, x, y, turn))
        if choices:
            _, x, y, turn = min(choices)
            dst = Place("pallet", x, y, DECK_Z, turn)
            moves.append(Move(items[i].id, sites[i], dst))
            sites[i] = dst
            spaces = reserve(footprint(items[i].kind, dst))
    return sites, moves


def rearrange(items, starts, goals, buffers=BUFFERS):
    """Clear the vertical access to a target first. Each displaced piece uses a real, vacant buffer."""
    n = len(items)
    all_bits = (1 << n) - 1
    idx = {p.id: i for i, p in enumerate(items)}
    start_floor = sum(1 << i for i, p in enumerate(starts) if p.surface == "pallet")
    blockers, dependencies = [], []
    above = [0] * n
    for j, pos in enumerate(starts):
        if pos.support:
            above[idx[pos.support]] |= 1 << j
    for i, (item, dst) in enumerate(zip(items, goals)):
        hit = sum(
            1 << j
            for j, old in enumerate(starts)
            if j != i and start_floor & (1 << j) and obstructs(item.kind, dst, items[j].kind, old)
        )
        for j, upper in enumerate(above):
            if hit & (1 << j) or j == i:
                hit |= upper
        blockers.append(hit & ~(1 << i))
        dependencies.append(1 << idx[dst.support] if dst.support else 0)
    parents = [1 << idx[pos.support] if pos.support else 0 for pos in starts]
    failed = set()

    def search(done, floor):
        if done == all_bits:
            return []
        if (done, floor) in failed or len(failed) >= 5000:
            return None
        spare = len(buffers) - (all_bits & ~(done | floor)).bit_count()
        options = []
        for i, mask in enumerate(blockers):
            bit = 1 << i
            if done & bit or dependencies[i] & ~done:
                continue
            displaced = mask & floor
            # Lift an upper piece into a free slot before evacuating its original base.
            if bit & floor and parents[i] & displaced:
                displaced |= bit
            if displaced.bit_count() <= spare:
                cost = displaced.bit_count() - int(not (floor & bit))
                options.append((cost, displaced.bit_count(), i, displaced))
        for _, _, i, removed in sorted(options):
            suffix = search(done | (1 << i), floor & ~((1 << i) | removed))
            if suffix is not None:
                return [(i, removed), *suffix]
        failed.add((done, floor))
        return None

    sequence = search(0, start_floor)
    if sequence is None:
        return None
    places = starts.copy()
    moves = []
    for i, removed in sequence:
        for j in sorted(range(n), key=lambda k: -starts[k].z):
            if not removed & (1 << j):
                continue
            occupied = {p.slot for p in places if p.surface == "buffer"}
            dst = next(site for k, site in buffers.items() if k not in occupied)
            moves.append(Move(items[j].id, places[j], dst))
            places[j] = dst
        if places[i] != goals[i]:
            moves.append(Move(items[i].id, places[i], goals[i]))
            places[i] = goals[i]
    return moves


def compact_staging(items, starts):
    """Make legal temporary pairs on the deck after inspection, before rearranging the full pallet."""
    sites = starts.copy()
    busy = set()
    moves = []
    while True:
        best = None
        for i, (upper, src) in enumerate(zip(items, sites)):
            if i in busy or upper.label == "H":
                continue
            for j, (lower, base) in enumerate(zip(items, sites)):
                if i == j or j in busy or base.surface != "pallet" or lower.label == "F":
                    continue
                total = size(lower.kind, 0)[2] + size(upper.kind, 0)[2]
                if total > HEIGHT_LIMIT:
                    continue
                for turn in (0, 1):
                    fraction = contact(lower.kind, upper.kind, base.turn ^ turn)
                    if fraction < MIN_CONTACT:
                        continue
                    dst = Place(
                        "pallet", base.x, base.y, DECK_Z + size(lower.kind, 0)[2], turn, support=lower.id
                    )
                    box = footprint(upper.kind, dst)
                    if (
                        box.x < LEFT + GAP
                        or box.right > LEFT + DECK_W - GAP
                        or box.y < FRONT + GAP
                        or box.top > FRONT + DECK_D - GAP
                        or any(
                            k not in (i, j)
                            and loc.surface == "pallet"
                            and conflict(box, footprint(items[k].kind, loc))
                            for k, loc in enumerate(sites)
                        )
                    ):
                        continue
                    score = (src.surface == "buffer", round(fraction, 3), -src.x, base.x)
                    if best is None or score > best[0]:
                        best = score, i, j, dst
        if best is None:
            return sites, moves
        _, i, j, dst = best
        moves.append(Move(items[i].id, sites[i], dst))
        busy.update((i, j))
        sites[i] = dst


def verify(items, moves, require_complete=True, allow_exchange=False, buffers=BUFFERS):
    """Independently replay custody, buffer occupation, XY clearance, vertical access and support."""
    catalog = {p.id: p for p in items}
    places = {}
    peak = 0
    exchanged = False
    for move in moves:
        if isinstance(move, PalletExchange):
            outgoing = tuple(sorted(k for k, v in places.items() if v.surface == "pallet"))
            if (
                not allow_exchange
                or exchanged
                or not outgoing
                or outgoing != move.outgoing
                or places.keys() != catalog.keys()
            ):
                raise ValueError("unexpected or incomplete pallet exchange")
            for k in outgoing:
                places[k] = replace(places[k], surface="dispatched")
            exchanged = True
            continue
        ident, src, dst = move.item, move.source, move.target
        if (
            src.surface == "dispatched"
            or src != places.get(ident, HANDOFF)
            or (src == HANDOFF and ident in places)
        ):
            raise ValueError(f"incorrect pickup: {move}")
        item = catalog[ident]
        for other, pos in places.items():
            if pos.support == ident:
                raise ValueError(f"covered pickup: {move}")
            if (
                other != ident
                and src.surface == "pallet"
                and pos.surface == "pallet"
                and pos.z > src.z
                and obstructs(item.kind, src, catalog[other].kind, pos)
            ):
                raise ValueError(f"blocked pickup: {move}")
        if dst.surface == "buffer":
            if buffers.get(dst.slot) != dst or any(
                p.slot == dst.slot and p.surface == "buffer" for k, p in places.items() if k != ident
            ):
                raise ValueError(f"occupied buffer: {move}")
        elif dst.surface == "pallet":
            box = footprint(item.kind, dst)
            h = size(item.kind, dst.turn)[2]
            if (
                box.x < LEFT + GAP - 1e-5
                or box.right > LEFT + DECK_W - GAP + 1e-5
                or box.y < FRONT + GAP - 1e-5
                or box.top > FRONT + DECK_D - GAP + 1e-5
                or dst.z < DECK_Z
                or dst.z + h > DECK_Z + HEIGHT_LIMIT
            ):
                raise ValueError(f"outside pallet: {move}")
            if dst.z == DECK_Z:
                if dst.support or not supported_on_deck(item.kind, dst.x, dst.y, dst.turn):
                    raise ValueError(f"unsupported deck pose: {move}")
            else:
                underneath = places.get(dst.support)
                base = catalog.get(dst.support)
                if (
                    underneath is None
                    or underneath.surface != "pallet"
                    or base.label == "F"
                    or item.label == "H"
                    or (underneath.x, underneath.y) != (dst.x, dst.y)
                    or abs(underneath.z + size(base.kind, underneath.turn)[2] - dst.z) > 1e-5
                    or contact(base.kind, item.kind, underneath.turn ^ dst.turn) < MIN_CONTACT
                ):
                    raise ValueError(f"illegal stack: {move}")
            permitted = {ident}
            under = dst.support
            while under:
                permitted.add(under)
                under = places[under].support
            for k, p in places.items():
                if (
                    k not in permitted
                    and p.surface == "pallet"
                    and obstructs(item.kind, dst, catalog[k].kind, p)
                ):
                    raise ValueError(f"obstructed drop: {move}")
        else:
            raise ValueError(f"unknown target: {move}")
        places[ident] = dst
        peak = max(peak, sum(p.surface == "buffer" for p in places.values()))
    if require_complete and (
        places.keys() != catalog.keys()
        or any(p.surface not in ("pallet", "dispatched") for p in places.values())
    ):
        raise ValueError("incomplete pallet")
    return peak, places


def plan(mission, seed, labels="random", pallets=1, buffer_layout="standard8"):
    if pallets not in (1, 2):
        raise ValueError("pallets must be 1 or 2")
    parts = arrivals(mission, seed, labels)
    staging = Staging(mission, buffer_layout)
    moves = []
    for item in parts:
        moves.extend(staging.accept(item))
    status, repack = staging.finish()
    if status != "complete" and pallets == 2:
        repack = staging.exchange()
        status = "complete_after_exchange"
    moves.extend(repack)
    peak, places = verify(
        parts, moves, status.startswith("complete"), allow_exchange=pallets == 2, buffers=staging.buffers
    )
    return status, parts, moves, places, peak


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", choices=("base", "challenge"), default="challenge")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--labels", choices=("practice", "random", "heavy", "fragile"), default="random")
    parser.add_argument(
        "--pallets",
        type=int,
        choices=(1, 2),
        default=1,
        help="Allow a simulated exchange at the same position only if one pallet is insufficient.",
    )
    parser.add_argument("--buffer-layout", choices=BUFFER_LAYOUTS, default="standard8")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    status, parts, moves, places, peak = plan(
        args.mission, args.seed, args.labels, args.pallets, args.buffer_layout
    )
    result = {
        "buffer_layout": args.buffer_layout,
        "status": status,
        "count": len(parts),
        "on_pallet": sum(p.surface == "pallet" for p in places.values()),
        "dispatched": sum(p.surface == "dispatched" for p in places.values()),
        "buffers_at_end": sum(p.surface == "buffer" for p in places.values()),
        "placed_total": sum(p.surface in ("pallet", "dispatched") for p in places.values()),
        "pallets_used": 1 + int(status == "complete_after_exchange"),
        "peak_buffer": peak,
        "moves": sum(isinstance(m, Move) for m in moves),
        "model": "placement_geometry",
    }
    print(json.dumps(result))
    if args.output:
        args.output.write_text(
            json.dumps(
                {
                    **result,
                    "arrivals": [asdict(p) for p in parts],
                    "transfers": [
                        (
                            {"event": "simulated_pallet_exchange", **asdict(m)}
                            if isinstance(m, PalletExchange)
                            else asdict(m)
                        )
                        for m in moves
                    ],
                    "locations": {k: asdict(p) for k, p in places.items()},
                },
                indent=2,
            )
        )
    sys.exit(0 if status.startswith("complete") else 2)
