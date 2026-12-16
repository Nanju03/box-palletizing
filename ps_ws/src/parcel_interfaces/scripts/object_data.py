"""팀 ObjectData v1.0. Python 3.10 이상, 길이 mm, 각도 °, 외부 패키지 불필요."""

from dataclasses import asdict, dataclass
from enum import Enum
import json
from math import isfinite
import re


class Label(str, Enum):
    UNKNOWN = "UNKNOWN"
    NORMAL = "NORMAL"
    HEAVY = "HEAVY"
    FRAGILE = "FRAGILE"


# 프로젝트 물체 치수표. B는 각 변, C는 지름·지름·길이, H는 대변·대각·길이.
SIZES = {
    "B1": (70, 45, 40), "B2": (80, 42, 45), "B3": (72, 58, 55),
    "B4": (66, 66, 70), "B5": (76, 56, 45), "B6": (60, 60, 110),
    "C1": (50, 50, 80), "C2": (64, 64, 60),
    "C3": (72, 72, 110), "C4": (80, 80, 45),
    "H1": (52, 60.0444, 70), "H2": (62, 71.5914, 50), "H3": (69, 79.6743, 90),
}
PLATES = ("PLATE_1", "PLATE_2", "PLATE_3")


def _number(value: float) -> float:
    if type(value) not in (int, float):  # bool도 제외한다.
        raise ValueError("숫자가 필요합니다")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("숫자 범위 초과") from exc
    if not isfinite(value):
        raise ValueError("유한한 숫자가 필요합니다")
    return value


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float   # 물체가 놓인 받침면 높이. 물체 윗면은 z + height
    yaw: float  # +X축에서 반시계 방향

    def __post_init__(self):
        for name in ("x", "y", "z", "yaw"):
            object.__setattr__(self, name, _number(getattr(self, name)))


@dataclass(frozen=True)
class ObjectData:
    id: str
    type: str
    height: float
    pose: Pose | None
    location: str
    label: Label = Label.UNKNOWN

    def __post_init__(self):
        if not isinstance(self.id, str) or not self.id.strip() or self.id.strip() != self.id:
            raise ValueError("통합 제어에서 부여한 물체 ID를 확인하세요")
        if not isinstance(self.type, str) or self.type not in (*SIZES, "UNKNOWN"):
            raise ValueError("지원하지 않는 규격입니다")
        if not isinstance(self.location, str) or not (
            self.location in (*PLATES, "TABLE", "NERO", "PANDA", "PALLET")
            or re.fullmatch(r"BUFFER_[0-9]+", self.location)
        ):
            raise ValueError("location을 확인하세요")
        object.__setattr__(self, "label", Label(self.label))
        object.__setattr__(self, "height", _number(self.height))
        if self.height <= 0:
            raise ValueError("height는 양수여야 합니다")
        if self.type != "UNKNOWN" and self.height not in self._heights():
            raise ValueError("규격의 수직 방향 길이와 height가 다릅니다")
        if self.pose is not None:
            if not isinstance(self.pose, Pose) or self.location in ("NERO", "PANDA"):
                raise ValueError("로봇이 들고 있는 동안에는 pose가 null이어야 합니다")
            # 도형의 회전 대칭을 고려한다. UNKNOWN의 yaw는 원래 측정값 그대로 둔다.
            if self.type != "UNKNOWN":
                p = self.pose
                period = self._yaw_period()
                object.__setattr__(self, "pose", Pose(p.x, p.y, p.z, p.yaw % period if period else 0))

    def _heights(self):
        a, b, c = SIZES[self.type]
        return (a, b, c) if self.type.startswith("B") else (a, c)

    def size_mm(self) -> tuple[float, float, float] | None:
        """현재 자세의 밑면 두 치수와 높이. 규격 미확정이면 추측하지 않는다."""
        if self.type == "UNKNOWN":
            return None
        a, b, c = SIZES[self.type]
        if self.type.startswith("B"):
            sides = [a, b, c]
            sides.remove(self.height)
            return max(sides), min(sides), self.height
        return (a, b, c) if self.height == c else (c, b, a)

    def _yaw_period(self) -> int:
        if self.type.startswith("B"):
            a, b, _ = self.size_mm()
            return 90 if a == b else 180
        if self.height != SIZES[self.type][2]:
            return 180
        return 0 if self.type.startswith("C") else 60

    def handoff_issues(self, plate_at_exit: str | int | None, stopped: bool) -> list[str]:
        """빈 목록이면 Panda의 후보 계산 가능. 실제 파지 허가는 별도다."""
        if type(plate_at_exit) is int:
            plate_at_exit = f"PLATE_{plate_at_exit}"
        issues = []
        if stopped is not True:
            issues.append("NOT_STOPPED")
        if self.location not in PLATES or self.location != plate_at_exit:
            issues.append("WRONG_PLATE")
        if self.pose is None:
            issues.append("POSE_REQUIRED")
        if self.type == "UNKNOWN":
            issues.append("TYPE_UNKNOWN")
        if self.label == Label.UNKNOWN:
            issues.append("LABEL_UNKNOWN")
        if self.type == "B1" and self.height == 40:
            issues.append("B1_REORIENT")
        if self.type.startswith(("C", "H")) and self.height != SIZES[self.type][2]:
            issues.append("UPRIGHT_REQUIRED")
        return issues

    def as_dict(self) -> dict:
        return {**asdict(self), "label": self.label.value}

    def to_json(self) -> str:
        return json.dumps(self.as_dict(), ensure_ascii=False, allow_nan=False)

    @classmethod
    def from_dict(cls, data: dict) -> "ObjectData":
        if not isinstance(data, dict) or data.keys() != {"id", "type", "height", "pose", "location", "label"}:
            raise ValueError("ObjectData v1.0의 여섯 필드를 모두 보내세요")
        pose = data["pose"]
        if pose is not None:
            if not isinstance(pose, dict) or pose.keys() != {"x", "y", "z", "yaw"}:
                raise ValueError("pose에는 x, y, z, yaw가 필요합니다")
            pose = Pose(**pose)
        return cls(**{**data, "pose": pose})

    @classmethod
    def from_json(cls, message: str) -> "ObjectData":
        return cls.from_dict(json.loads(message))
