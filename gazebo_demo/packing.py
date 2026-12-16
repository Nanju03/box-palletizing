"""Online packing for the IC-PBL Gazebo demo, in millimetres."""

from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations, islice
from math import ceil, cos, pi, sin, sqrt
from random import Random


BIN_WIDTH = 400
BIN_DEPTH = 300
BIN_HEIGHT = 150
BUFFER_SIZE = 250
GAP = 2
MAX_FEASIBILITY_TRIALS = 6

# IC-PBL_기말팀프로젝트.pdf, pp. 6 and 9. Hexagon width is opposite flats.
CATALOG = {
    "B1": ("box", 70, 45, 40),
    "B2": ("box", 110, 65, 45),
    "B3": ("box", 130, 90, 55),
    "B4": ("box", 160, 95, 70),
    "B5": ("box", 210, 100, 45),
    "B6": ("box", 85, 85, 110),
    "C1": ("cylinder", 50, 50, 80),
    "C2": ("cylinder", 75, 75, 60),
    "C3": ("cylinder", 90, 90, 110),
    "C4": ("cylinder", 100, 100, 45),
    "H1": ("hexagon", 60, 60, 70),
    "H2": ("hexagon", 85, 85, 50),
    "H3": ("hexagon", 100, 100, 90),
}
BASE_COUNTS = (2, 2, 1, 1, 1, 1, 2, 1, 1, 2, 2, 1, 1)
BASE_HEAVY = {"B4", "B5", "C4", "H3"}
BASE_FRAGILE = {"B2", "C1", "C4", "H2"}
CHALLENGE_EXTRA = (("B3", "H"), ("B4", "N"), ("C3", "N"), ("H3", "F"))


@dataclass(frozen=True)
class Item:
    id: str
    kind: str
    label: str
    batch: int

    @property
    def shape(self):
        return CATALOG[self.kind][0]

    @property
    def dimensions(self):
        shape, width, depth, height = CATALOG[self.kind]
        if shape == "hexagon":
            width = ceil(2 * depth / sqrt(3))
        return width, depth, height

    @property
    def grasp_width(self):
        return CATALOG[self.kind][2]

    @property
    def mass_g(self):
        return 600 if self.label == "H" else 250


@dataclass(frozen=True)
class Placement:
    item: Item
    batch: int
    x: int
    y: int
    z: int
    width: int
    depth: int
    height: int
    yaw: float
    support: tuple[str, ...] = ()

    @property
    def footprint(self):
        return Rect(self.x, self.y, self.width, self.depth)


@dataclass(frozen=True)
class MissionPlan:
    batches: tuple[tuple[Item, ...], ...]
    placements: tuple[Placement, ...]
    unplaced: tuple[Item, ...]
    buffered: tuple[Placement, ...] = ()
    events: tuple[tuple[str, Placement], ...] = ()


@dataclass(frozen=True)
class Rect:
    x: int
    y: int
    width: int
    depth: int

    @property
    def right(self):
        return self.x + self.width

    @property
    def top(self):
        return self.y + self.depth

    @property
    def area(self):
        return self.width * self.depth

    def intersection_area(self, other):
        return max(0, min(self.right, other.right) - max(self.x, other.x)) * max(
            0, min(self.top, other.top) - max(self.y, other.y)
        )

    def contains(self, other):
        return (
            self.x <= other.x and self.y <= other.y
            and other.right <= self.right and other.top <= self.top
        )

    def with_gap(self):
        return Rect(self.x - GAP, self.y - GAP, self.width + 2 * GAP, self.depth + 2 * GAP)


def mission_size(mission: str) -> int:
    if mission not in {"base", "challenge"}:
        raise ValueError(f"unknown mission: {mission}")
    return sum(BASE_COUNTS) + (len(CHALLENGE_EXTRA) if mission == "challenge" else 0)


def validate_batch_size(batch_size: int | None) -> None:
    if batch_size is not None and (type(batch_size) is not int or batch_size not in (1, 3)):
        raise ValueError("batch_size must be None (random 4–6), 1, or 3")


def iter_batches(
    mission="base", seed=42, *, shuffle_labels=True, batch_size: int | None = None,
) -> Iterator[tuple[Item, ...]]:
    """Reveal the next arrival batch only when requested by the runner."""
    mission_size(mission)
    validate_batch_size(batch_size)
    rng = Random(seed)
    entries = []
    for kind, count in zip(CATALOG, BASE_COUNTS):
        labels = ["H"] * (kind in BASE_HEAVY) + ["F"] * (kind in BASE_FRAGILE)
        entries.extend((kind, label) for label in labels + ["N"] * (count - len(labels)))
    if mission == "challenge":
        entries.extend(CHALLENGE_EXTRA)
    rng.shuffle(entries)
    if shuffle_labels:
        labels = [label for _, label in entries]
        rng.shuffle(labels)
        entries = [(kind, label) for (kind, _), label in zip(entries, labels)]
    offset = 0
    batch = 1
    while offset < len(entries):
        remaining = len(entries) - offset
        if batch_size is None:
            valid_sizes = [n for n in (4, 5, 6) if remaining - n in (0, 4, 5, 6) or remaining - n >= 8]
            size = rng.choice(valid_sizes)
        else:
            size = min(batch_size, remaining)
        yield tuple(
            Item(f"item_{index:02d}_{kind.lower()}_{label.lower()}", kind, label, batch)
            for index, (kind, label) in enumerate(entries[offset:offset + size], offset + 1)
        )
        offset += size
        batch += 1


def generate_batches(mission="base", seed=42, *, shuffle_labels=True, batch_size: int | None = None):
    """Collect all arrivals for deterministic offline replay and tests."""
    return tuple(iter_batches(mission, seed, shuffle_labels=shuffle_labels, batch_size=batch_size))


def orientations(item):
    width, depth, _ = item.dimensions
    yield width, depth, 0.0
    if width != depth:
        yield depth, width, pi / 2


def subtract_spaces(spaces, occupied):
    """Maintain maximal free AABB rectangles, with a lateral clearance."""
    spaces_after = set()
    for space in spaces:
        if not space.intersection_area(occupied):
            spaces_after.add(space)
            continue
        if space.x < occupied.x:
            spaces_after.add(Rect(space.x, space.y, occupied.x - space.x, space.depth))
        if occupied.right < space.right:
            spaces_after.add(Rect(occupied.right, space.y, space.right - occupied.right, space.depth))
        if space.y < occupied.y:
            spaces_after.add(Rect(space.x, space.y, space.width, occupied.y - space.y))
        if occupied.top < space.top:
            spaces_after.add(Rect(space.x, occupied.top, space.width, space.top - occupied.top))
    ordered = sorted(spaces_after, key=lambda s: (-s.area, s.y, s.x, s.width))
    maximal = []
    for candidate in ordered:
        if not any(space.contains(candidate) for space in maximal):
            maximal.append(candidate)
    return maximal


def open_spaces(width, depth, occupied):
    spaces = [Rect(GAP, GAP, width - 2 * GAP, depth - 2 * GAP)]
    for placement in occupied:
        spaces = subtract_spaces(spaces, placement.footprint.with_gap())
    return spaces


def floor_choices(item, batch, spaces):
    height = item.dimensions[2]
    for width, depth, yaw in orientations(item):
        for space in spaces:
            if width > space.width or depth > space.depth:
                continue
            score = (space.area - width * depth, min(space.width - width, space.depth - depth))
            for x, y in (
                (space.x, space.y), (space.right - width, space.y),
                (space.x, space.top - depth), (space.right - width, space.top - depth),
            ):
                yield score, Placement(item, batch, x, y, 0, width, depth, height, yaw)


@lru_cache(maxsize=None)
def profile(kind, yaw):
    """Flat top/bottom cross-section about the object's centre."""
    shape, width, depth, _ = CATALOG[kind]
    if shape == "box":
        points = ((-width / 2, -depth / 2), (width / 2, -depth / 2),
                  (width / 2, depth / 2), (-width / 2, depth / 2))
    else:
        count = 24 if shape == "cylinder" else 6
        radius = depth / 2 if shape == "cylinder" else depth / sqrt(3)
        points = tuple((radius * cos(2 * pi * i / count), radius * sin(2 * pi * i / count))
                       for i in range(count))
    if yaw:
        points = tuple((-y, x) for x, y in points)
    return points


def polygon_area(points):
    return abs(sum(
        ax * by - bx * ay
        for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1])
    )) / 2


def polygon_intersection(points, clip):
    """Clip a convex polygon to each counterclockwise edge of another."""
    for (ax, ay), (bx, by) in zip(clip, clip[1:] + clip[:1]):
        if not points:
            break
        result = []
        sx, sy = points[-1]
        side = (bx - ax) * (sy - ay) - (by - ay) * (sx - ax)
        for px, py in points:
            next_side = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
            if (side < 0) != (next_side < 0):
                fraction = side / (side - next_side)
                result.append((sx + fraction * (px - sx), sy + fraction * (py - sy)))
            if next_side >= 0:
                result.append((px, py))
            sx, sy, side = px, py, next_side
        points = result
    return points


def convex_hull(points):
    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def chain(sequence):
        result = []
        for point in sequence:
            while len(result) >= 2 and cross(result[-2], result[-1], point) <= 0:
                result.pop()
            result.append(point)
        return result

    ordered = sorted(set(points))
    return chain(ordered)[:-1] + chain(reversed(ordered))[:-1]


def supported_area(kind, yaw, cx, cy, surfaces):
    upper = profile(kind, yaw)
    contacts = []
    for surface in surfaces:
        dx = surface.x + surface.width / 2 - cx
        dy = surface.y + surface.depth / 2 - cy
        lower = [(x + dx, y + dy) for x, y in profile(surface.item.kind, surface.yaw)]
        contacts.append(polygon_intersection(upper, lower))
    area = sum(polygon_area(contact) for contact in contacts) / polygon_area(upper)
    if area < 0.75:
        return 0
    hull = lower if len(contacts) == 1 else convex_hull(
        point for contact in contacts for point in contact
    )
    for (ax, ay), (bx, by) in zip(hull, hull[1:] + hull[:1]):
        length = sqrt((bx - ax) ** 2 + (by - ay) ** 2)
        if length > 1e-9 and ax * by - ay * bx <= GAP * length:
            return 0
    return area


@lru_cache(maxsize=None)
def separating_axes(kind, yaw):
    points = profile(kind, yaw)
    axes = []
    for (x1, y1), (x2, y2) in zip(points[:len(points) // 2], points[1:]):
        nx, ny = y1 - y2, x2 - x1
        length = sqrt(nx * nx + ny * ny)
        axes.append((nx / length, ny / length))
    return tuple(axes)


@lru_cache(maxsize=None)
def projection_limits(kind, yaw, axes):
    points = profile(kind, yaw)
    values = [[x * nx + y * ny for x, y in points] for nx, ny in axes]
    return tuple((min(row), max(row)) for row in values)


def separated(kind, yaw, cx, cy, existing):
    lower_kind, lower_yaw = existing.item.kind, existing.yaw
    axes = separating_axes(kind, yaw) + separating_axes(lower_kind, lower_yaw)
    dx = cx - (existing.x + existing.width / 2)
    dy = cy - (existing.y + existing.depth / 2)
    candidate = projection_limits(kind, yaw, axes)
    base = projection_limits(lower_kind, lower_yaw, axes)
    # The cylinder profile has only 24 edges, so keep an extra millimetre
    # beyond the nominal clearance for the exact curved Gazebo collision.
    clearance = GAP + 1
    for (nx, ny), (upper_min, upper_max), (lower_min, lower_max) in zip(axes, candidate, base):
        shift = dx * nx + dy * ny
        if upper_min + shift >= lower_max + clearance or upper_max + shift <= lower_min - clearance:
            return True
    return False


def dense_floor_choices(item, batch, placed):
    """Try a 4 mm grid when round neighbours leave space between their bounding boxes."""
    if item.shape == "box" and all(other.item.shape == "box" for other in placed):
        return
    height = item.dimensions[2]
    occupied = tuple((other, other.footprint.with_gap()) for other in placed)
    for width, depth, yaw in orientations(item):
        for y in range(GAP, BIN_DEPTH - depth - GAP + 1, 4):
            for x in range(GAP, BIN_WIDTH - width - GAP + 1, 4):
                xx, yy = x + width, y + depth
                if all(
                    bounds.right <= x or xx <= bounds.x or bounds.top <= y or yy <= bounds.y
                    or separated(item.kind, yaw, x + width / 2, y + depth / 2, other)
                    for other, bounds in occupied
                ):
                    yield Placement(item, batch, x, y, 0, width, depth, height, yaw)


def dense_floor_choice(item, batch, placed):
    return next(dense_floor_choices(item, batch, placed), None)


def support_surfaces(placements, max_z, allow_pair):
    eligible = [p for p in placements if p.item.label != "F" and p.z + p.height <= max_z]
    for p in eligible:
        yield p.footprint, p.z + p.height, (p,)
    if not allow_pair:
        return
    for first, second in combinations(eligible, 2):
        z = first.z + first.height
        if z != second.z + second.height:
            continue
        a, b = first.footprint, second.footprint
        gap_x = max(a.x - b.right, b.x - a.right)
        gap_y = max(a.y - b.top, b.y - a.top)
        if gap_x > 15 or gap_y > 15:
            continue
        x, y = min(a.x, b.x), min(a.y, b.y)
        cover = Rect(x, y, max(a.right, b.right) - x, max(a.top, b.top) - y)
        yield cover, z, (first, second)


def stack_choices(item, batch, placements, *, allow_pair=False):
    if item.label == "H":
        return
    height = item.dimensions[2]
    for surface, z, supports in support_surfaces(placements, BIN_HEIGHT - height, allow_pair):
        for width, depth, yaw in orientations(item):
            for x in {surface.x, (surface.x + surface.right - width) // 2, surface.right - width}:
                for y in {surface.y, (surface.y + surface.top - depth) // 2, surface.top - depth}:
                    foot = Rect(x, y, width, depth)
                    if not Rect(GAP, GAP, BIN_WIDTH - 2 * GAP, BIN_DEPTH - 2 * GAP).contains(foot):
                        continue
                    area = surface.intersection_area(foot)
                    if area * 5 < foot.area * 3:
                        continue
                    cx, cy = x + width / 2, y + depth / 2
                    if not (surface.x + GAP < cx < surface.right - GAP and surface.y + GAP < cy < surface.top - GAP):
                        continue
                    if any(
                        (other.z + other.height > z or other.item.label == "F")
                        and foot.with_gap().intersection_area(other.footprint)
                        for other in placements
                    ):
                        continue
                    overlap = supported_area(item.kind, yaw, cx, cy, supports)
                    if overlap < 0.75:
                        continue
                    yield (z, surface.area - area, -overlap), Placement(
                        item, batch, x, y, z, width, depth, height, yaw, tuple(p.item.id for p in supports)
                    )


def placement_key(choice):
    score, position = choice
    return score, position.y, position.x, position.yaw


def higher_tight_support(choice):
    (z, unused_area, overlap), position = choice
    return -z, unused_area, overlap, position.y, position.x, position.yaw


def pack_one(item, batch, placements, *, top_only=False, reserve_floor=False):
    best_stack = min(
        stack_choices(item, batch, placements, allow_pair=reserve_floor),
        key=higher_tight_support if reserve_floor else placement_key, default=None,
    )
    if best_stack is not None:
        return best_stack[1]
    if top_only:
        return None
    floors = open_spaces(BIN_WIDTH, BIN_DEPTH, placements)
    best_floor = min(floor_choices(item, batch, floors), key=placement_key, default=None)
    return best_floor[1] if best_floor else dense_floor_choice(item, batch, placements)


def priority(item):
    width, depth, _ = item.dimensions
    return item.label != "H", item.label == "F", item.shape != "box", -width * depth, item.id


def footprint_priority(item):
    width, depth, _ = item.dimensions
    return item.label != "H", -width * depth, item.id


Feasible = Callable[[str, Placement], bool]


def target_key(position):
    return position.x, position.y, position.z, position.width, position.depth, position.yaw


def target_distance_squared(a, b):
    dx = a.x + a.width / 2 - b.x - b.width / 2
    dy = a.y + a.depth / 2 - b.y - b.depth / 2
    dz = 2 * (a.z - b.z)
    return dx * dx + dy * dy + dz * dz + 1600 * (a.yaw != b.yaw)


def reachable_target(action, nominal, alternatives, feasible):
    if nominal is None or feasible is None or feasible(action, nominal):
        return nominal
    tested = [nominal]
    pending = {target_key(nominal): nominal}
    for position in alternatives:
        pending.setdefault(target_key(position), position)
    del pending[target_key(nominal)]
    while pending and len(tested) < MAX_FEASIBILITY_TRIALS:
        # Cover separated locations before making small changes to a failed pose.
        position = max(pending.values(), key=lambda p: min(target_distance_squared(p, q) for q in tested))
        if feasible(action, position):
            return position
        tested.append(position)
        del pending[target_key(position)]
    return None


def placement_alternatives(item, batch, placed, *, reserve_floor, top_only):
    for _, position in stack_choices(item, batch, placed, allow_pair=reserve_floor):
        yield position
    if not top_only:
        spaces = open_spaces(BIN_WIDTH, BIN_DEPTH, placed)
        for _, position in floor_choices(item, batch, spaces):
            yield position
        yield from islice(dense_floor_choices(item, batch, placed), 8)


def choose_place(item, batch, placed, *, reserve_floor, top_only=False, feasible=None):
    nominal = pack_one(item, batch, placed, reserve_floor=reserve_floor, top_only=top_only)
    alternatives = placement_alternatives(item, batch, placed, reserve_floor=reserve_floor, top_only=top_only)
    return reachable_target("place", nominal, alternatives, feasible)


def choose_buffer(item, batch, waiting, feasible):
    spaces = open_spaces(BUFFER_SIZE, BUFFER_SIZE, waiting)
    choice = min(floor_choices(item, batch, spaces), key=placement_key, default=None)
    if choice is None:
        return None
    return reachable_target(
        "buffer", choice[1], (position for _, position in floor_choices(item, batch, spaces)), feasible,
    )


class OnlinePacking:
    """Commit one revealed batch at a time and hold parcels in the 250 mm buffer."""

    def __init__(
        self, total_items: int | None = None, *,
        reserve_floor: bool = False, batch_size: int | None = None,
    ):
        validate_batch_size(batch_size)
        self._total_items = total_items
        self._reserve_floor = reserve_floor
        self._batch_size = batch_size
        self._batches: list[tuple[Item, ...]] = []
        self._placed: list[Placement] = []
        self._waiting: list[Placement] = []
        self._transfers: list[Placement] = []
        self._unplaced: list[Item] = []
        self._events: list[tuple[str, Placement]] = []
        self._seen: set[str] = set()
        self._finished = False

    @property
    def plan(self) -> MissionPlan:
        """Snapshot of accepted batches. Pending buffer items fail only at finish."""
        unplaced = tuple(self._unplaced)
        if self._finished:
            unplaced += tuple(placement.item for placement in self._waiting)
        return MissionPlan(
            tuple(self._batches), tuple(self._placed), unplaced,
            tuple(self._transfers), tuple(self._events),
        )

    @property
    def pending(self) -> tuple[Placement, ...]:
        """Parcels still occupying a buffer slot."""
        return tuple(self._waiting)

    def observe_tray(self, placements: Iterable[Placement]) -> None:
        """Refresh confirmed tray coordinates without rewriting arrival or action history."""
        if self._finished:
            raise RuntimeError("cannot update the tray after the mission has finished")
        observed = list(placements)
        if [p.item for p in observed] != [p.item for p in self._placed]:
            raise ValueError("observed tray must contain all committed parcels in the same order")
        self._placed = observed

    def accept_batch(
        self, items: Iterable[Item], *, feasible: Feasible | None = None,
    ) -> tuple[tuple[str, Placement], ...]:
        """Plan the supplied batch and return its events. Optional preflight has no side effects."""
        if self._finished:
            raise RuntimeError("cannot accept a batch after the mission has finished")
        supplied = tuple(items)
        if self._batch_size is None:
            if not 4 <= len(supplied) <= 6:
                raise ValueError("a mission arrival batch must contain between 4 and 6 parcels")
        else:
            expected = self._batch_size
            if self._total_items is not None:
                expected = min(expected, self._total_items - len(self._seen))
            if expected < 1 or len(supplied) != expected:
                raise ValueError(f"expected {expected} parcels in this batch, received {len(supplied)}")
        batch_index = len(self._batches) + 1
        batch_ids = set()
        for item in supplied:
            if item.batch != batch_index or item.kind not in CATALOG or item.label not in {"N", "H", "F"}:
                raise ValueError(f"invalid parcel: {item}")
            if item.id in self._seen or item.id in batch_ids:
                raise ValueError(f"repeated parcel ID: {item.id}")
            batch_ids.add(item.id)
        if self._total_items is not None and len(self._seen) + len(supplied) > self._total_items:
            raise ValueError(f"batch would exceed the mission total of {self._total_items} parcels")
        # Commit after all preflight checks return. A caller can retry the same
        # batch if its external check raises before planning completes.
        placed = self._placed.copy()
        waiting = self._waiting.copy()
        unplaced: list[Item] = []
        events: list[tuple[str, Placement]] = []

        # Place heavy objects before using floor space for other shapes; create
        # reusable box tops before fitting the regular and fragile parcels.
        candidates = sorted(
            (*supplied, *(p.item for p in waiting)),
            key=footprint_priority if self._reserve_floor else priority,
        )
        reserve_for_future = (
            self._reserve_floor and self._total_items is not None
            and len(self._seen) + len(supplied) < self._total_items
        )
        for item in candidates:
            slot = next((p for p in waiting if p.item.id == item.id), None)
            width, depth, _ = item.dimensions
            defer = (
                reserve_for_future and item.label != "H"
                and (item.label == "F" or width * depth < 6000)
            )
            placement = choose_place(
                item, batch_index, placed, top_only=defer, reserve_floor=self._reserve_floor,
                feasible=feasible,
            )
            transfer = None
            if placement is None and defer:
                if slot is not None:
                    continue
                transfer = choose_buffer(item, batch_index, waiting, feasible)
                if transfer is None:
                    placement = choose_place(
                        item, batch_index, placed, reserve_floor=self._reserve_floor, feasible=feasible,
                    )
            if placement:
                placed.append(placement)
                events.append(("place", placement))
                if slot is not None:
                    waiting.remove(slot)
            elif slot is None:
                if not defer:
                    transfer = choose_buffer(item, batch_index, waiting, feasible)
                if transfer is None:
                    unplaced.append(item)
                else:
                    waiting.append(transfer)
                    events.append(("buffer", transfer))

        self._seen.update(batch_ids)
        self._batches.append(supplied)
        self._placed = placed
        self._waiting = waiting
        self._unplaced.extend(unplaced)
        self._events.extend(events)
        self._transfers.extend(position for action, position in events if action == "buffer")
        return tuple(events)

    def finish(self) -> MissionPlan:
        """Close the supplier and classify all parcels still in the buffer."""
        if self._total_items is not None and len(self._seen) != self._total_items:
            raise ValueError(f"expected {self._total_items} parcels, received {len(self._seen)}")
        self._finished = True
        return self.plan


def plan_batches(batches, *, total_items=None, reserve_floor=False, batch_size: int | None = None):
    """Run the incremental planner against a batch iterable."""
    planner = OnlinePacking(total_items, reserve_floor=reserve_floor, batch_size=batch_size)
    for batch in batches:
        planner.accept_batch(batch)
    return planner.finish()


def plan_mission(mission="base", seed=7, *, shuffle_labels=True, batch_size: int | None = None):
    batches = iter_batches(mission, seed, shuffle_labels=shuffle_labels, batch_size=batch_size)
    return plan_batches(
        batches, total_items=mission_size(mission),
        reserve_floor=mission == "challenge", batch_size=batch_size,
    )
