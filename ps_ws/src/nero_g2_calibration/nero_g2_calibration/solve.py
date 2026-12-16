"""Solve a fixed camera's pose from views of the NERO-mounted checkerboard."""

import argparse
import json
from dataclasses import dataclass
from itertools import combinations
from math import cos, degrees, radians, sin
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np

MIN_TRAINING_SAMPLES = 8


@dataclass(frozen=True)
class Sample:
    name: str
    frames: tuple[str, str, str]
    base_to_tool: np.ndarray
    optical_to_board: np.ndarray
    reprojection_rmse_px: float
    holdout: bool


def parse_transform(record):
    translation = np.asarray(record["translation"], dtype=np.float64)
    quat = np.asarray(record["quaternion_xyzw"], dtype=np.float64)
    if translation.shape != (3,) or quat.shape != (4,):
        raise ValueError("a transform needs 3 translation and 4 quaternion values")
    if not np.isfinite(translation).all() or not np.isfinite(quat).all():
        raise ValueError("transform values must be finite")
    norm = np.linalg.norm(quat)
    if not np.isclose(norm, 1.0, atol=0.01):
        raise ValueError("rotation must be a unit quaternion in xyzw order")
    x, y, z, w = quat / norm
    transform = np.eye(4)
    transform[:3, :3] = [
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ]
    transform[:3, 3] = translation
    return transform


def encode_transform(transform):
    rotvec = cv2.Rodrigues(transform[:3, :3])[0].ravel()
    angle = np.linalg.norm(rotvec)
    xyz = rotvec * (sin(angle / 2) / angle) if angle else np.zeros(3)
    return {
        "translation": transform[:3, 3].tolist(),
        "quaternion_xyzw": [*xyz.tolist(), cos(angle / 2)],
    }


def inverse_transform(transform):
    result = np.eye(4)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def load_samples(session, max_rmse_px):
    samples = []
    expected_frames = None
    expected_board = None
    expected_charuco = None
    board_fields = ("board_columns", "board_rows", "square_size_m")
    for path in sorted((session / "samples").glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(data, dict) or data.get("schema_version") != 1:
                raise ValueError("expected schema_version 1")
            is_charuco = data.get("orientation_mode") == "charuco"
            if expected_charuco is not None and is_charuco != expected_charuco:
                raise ValueError("ChArUco and legacy checkerboard samples require separate sessions")
            expected_charuco = is_charuco
            frames = tuple(data[name] for name in ("base_frame", "tool_frame", "optical_frame"))
            if any(not isinstance(name, str) or not name.strip() for name in frames):
                raise ValueError("frame IDs must be nonempty")
            if len(set(frames)) != 3:
                raise ValueError("base, tool and optical frames must be distinct")
            if expected_frames is not None and frames != expected_frames:
                raise ValueError(f"frames {frames} differ from session frames {expected_frames}")
            expected_frames = frames
            board = tuple(data.get(name) for name in board_fields)
            if board != (None, None, None):
                cols, rows, size = board
                if (type(cols) is not int or cols < 2 or type(rows) is not int or rows < 2
                        or not isinstance(size, (int, float)) or not np.isfinite(size) or size <= 0):
                    raise ValueError("board metadata must specify its internal corners and pitch in metres")
                if expected_board is not None and board != expected_board:
                    raise ValueError(f"board {board} differs from session board {expected_board}")
                expected_board = board
            rmse = float(data["reprojection_rmse_px"])
            if not np.isfinite(rmse) or not 0 <= rmse <= max_rmse_px:
                raise ValueError(f"reprojection RMSE {rmse:g} px exceeds limit {max_rmse_px:g} px")
            holdout = data.get("holdout", False)
            if not isinstance(holdout, bool):
                raise ValueError("holdout must be a Boolean")
            samples.append(Sample(
                path.stem, frames,
                parse_transform(data["base_to_tool"]),
                parse_transform(data["optical_to_board"]),
                rmse,
                holdout,
            ))
        except (OSError, TypeError, KeyError, ValueError) as error:
            raise ValueError(f"{path.name}: {error}") from error
    if not samples:
        raise ValueError(f"No sample JSON files in {session / 'samples'}")
    return samples


def split_samples(samples, holdout_count, holdout_names):
    names = {Path(name).name.removesuffix(".json") for name in holdout_names}
    unknown = names - {sample.name for sample in samples}
    if unknown:
        raise ValueError(f"Unknown holdout samples: {', '.join(sorted(unknown))}")
    names.update(sample.name for sample in samples if sample.holdout)
    if not names:
        if not 1 <= holdout_count <= len(samples) - MIN_TRAINING_SAMPLES:
            raise ValueError(
                f"Need at least {MIN_TRAINING_SAMPLES} fitting poses plus "
                f"{holdout_count} holdout poses, got {len(samples)}")
        # Keep endpoints for fitting and spread withheld examples through capture order.
        indices = np.linspace(0, len(samples) - 1, num=holdout_count + 2)[1:-1]
        names.update(samples[int(round(index))].name for index in indices)
    training = [sample for sample in samples if sample.name not in names]
    holdout = [sample for sample in samples if sample.name in names]
    if len(training) < MIN_TRAINING_SAMPLES:
        raise ValueError(f"Need {MIN_TRAINING_SAMPLES} fitting poses, got {len(training)}")
    return training, holdout


def pose_diversity(training):
    angles = []
    axes = []
    for left, right in combinations(training, 2):
        relative = left.base_to_tool[:3, :3].T @ right.base_to_tool[:3, :3]
        rotvec = cv2.Rodrigues(relative)[0].ravel()
        angle = np.linalg.norm(rotvec)
        if angle >= radians(7):
            axes.append(rotvec / angle)
            angles.append(angle)
    if len(axes) < 2:
        raise ValueError("Need more wrist rotation. Tilt around two nonparallel axes.")
    singular = np.linalg.svd(np.asarray(axes), compute_uv=False)
    second_axis_ratio = float(singular[1] / singular[0])
    if second_axis_ratio < 0.10:
        raise ValueError("Wrist rotations are nearly parallel. Add tilt about a second axis.")
    return {
        "motion_pairs_at_least_7_deg": len(axes),
        "largest_rotation_deg": degrees(max(angles)),
        "second_axis_ratio": second_axis_ratio,
    }


def fit_camera(training):
    # With a fixed camera, inv(base_T_tool) @ base_T_optical @ optical_T_board
    # is constant across all poses. The first OpenCV argument therefore uses
    # tool_T_base even though the API calls it gripper2base.
    tool_to_base = [inverse_transform(sample.base_to_tool) for sample in training]
    optical_to_board = [sample.optical_to_board for sample in training]
    rotation, translation = cv2.calibrateHandEye(
        [pose[:3, :3] for pose in tool_to_base],
        [pose[:3, 3] for pose in tool_to_base],
        [pose[:3, :3] for pose in optical_to_board],
        [pose[:3, 3] for pose in optical_to_board],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    if (not np.isfinite(rotation).all()
            or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5)):
        raise ValueError("Hand-eye solve did not return a rigid transform")
    camera = np.eye(4)
    camera[:3, :3] = rotation
    camera[:3, 3] = translation.ravel()
    return camera


def estimate_mount(sample, camera):
    return inverse_transform(sample.base_to_tool) @ camera @ sample.optical_to_board


def mean_mount(training, camera):
    mounts = np.asarray([estimate_mount(sample, camera) for sample in training])
    left, _, right = np.linalg.svd(mounts[:, :3, :3].sum(axis=0))
    sign = np.linalg.det(left @ right)
    mean = np.eye(4)
    mean[:3, :3] = left @ np.diag([1, 1, sign]) @ right
    mean[:3, 3] = mounts[:, :3, 3].mean(axis=0)
    return mean


def residuals(samples, camera, mount):
    records = []
    for sample in samples:
        inferred = estimate_mount(sample, camera)
        relative = mount[:3, :3].T @ inferred[:3, :3]
        rotvec = cv2.Rodrigues(relative)[0]
        records.append({
            "id": sample.name,
            "translation_mm": np.linalg.norm(inferred[:3, 3] - mount[:3, 3]) * 1000,
            "rotation_deg": degrees(np.linalg.norm(rotvec)),
            "reprojection_rmse_px": sample.reprojection_rmse_px,
        })
    stats = {}
    for name in ("translation_mm", "rotation_deg", "reprojection_rmse_px"):
        values = np.asarray([record[name] for record in records])
        stats[name] = {
            "rms": float(np.sqrt(np.mean(values**2))),
            "p95": float(np.percentile(values, 95)),
            "max": float(np.max(values)),
        }
    return {"count": len(records), **stats, "samples": records}


def solve_session(session, holdout_count=3, holdout_names=(), max_rmse_px=1.5):
    if not np.isfinite(max_rmse_px) or max_rmse_px <= 0:
        raise ValueError("Maximum reprojection RMSE must be positive")
    samples = load_samples(session, max_rmse_px)
    training, holdout = split_samples(samples, holdout_count, holdout_names)
    diversity = pose_diversity(training)
    camera = fit_camera(training)
    mount = mean_mount(training, camera)
    base_frame, tool_frame, optical_frame = samples[0].frames
    return {
        "schema_version": 1,
        "method": "opencv_eye_to_hand_park",
        "base_frame": base_frame,
        "tool_frame": tool_frame,
        "optical_frame": optical_frame,
        "base_to_optical": encode_transform(camera),
        "tool_to_board": encode_transform(mount),
        "metrics": {
            "pose_diversity": diversity,
            "train": residuals(training, camera, mount),
            "holdout": residuals(holdout, camera, mount),
        },
    }


def save_result(path, result):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as handle:
        temporary = Path(handle.name)
        try:
            json.dump(result, handle, indent=2, allow_nan=False)
            handle.write("\n")
            handle.flush()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--holdout-count", type=int, default=3,
                        help="Automatically withhold this many captures when none are tagged")
    parser.add_argument("--holdout-sample", action="append", default=[],
                        help="Withhold a capture by JSON filename or stem, repeat as needed")
    parser.add_argument("--max-reprojection-rmse-px", type=float, default=1.5)
    parser.add_argument("--output", type=Path, help="Default: SESSION/calibration.json")
    args = parser.parse_args(argv)

    output = args.output or args.session / "calibration.json"
    try:
        result = solve_session(args.session, args.holdout_count,
                               args.holdout_sample, args.max_reprojection_rmse_px)
        save_result(output, result)
    except (ValueError, OSError, cv2.error) as error:
        parser.exit(1, f"Calibration failed: {error}\n")
    holdout = result["metrics"]["holdout"]
    print(f"Saved {result['base_frame']} <- {result['optical_frame']} to {output}")
    print(f"Holdout ({holdout['count']}): "
          f"RMS {holdout['translation_mm']['rms']:.3f} mm, "
          f"{holdout['rotation_deg']['rms']:.3f} deg; "
          f"max {holdout['translation_mm']['max']:.3f} mm, "
          f"{holdout['rotation_deg']['max']:.3f} deg")


if __name__ == "__main__":
    main()
