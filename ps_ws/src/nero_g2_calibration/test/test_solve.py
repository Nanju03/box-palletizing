"""Verify eye-to-hand frame direction and capture splitting with an exact virtual cell."""

import json

import cv2
import numpy as np
import pytest

from nero_g2_calibration.solve import (
    encode_transform,
    inverse_transform,
    main,
    parse_transform,
    solve_session,
)


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = cv2.Rodrigues(np.array(rotation, dtype=float))[0]
    result[:3, 3] = translation
    return result


@pytest.fixture
def sample_session(tmp_path):
    samples = tmp_path / "samples"
    samples.mkdir()
    base_to_optical = transform([2.8, 0.15, 0.2], [0.450, -0.100, 0.820])
    tool_to_board = transform([-0.10, 0.07, 0.14], [0.032, -0.019, 0.115])
    rng = np.random.default_rng(203)
    for i in range(14):
        base_to_tool = transform(rng.uniform(-0.35, 0.35, 3),
                                 rng.uniform([0.24, -0.15, 0.18], [0.52, 0.15, 0.47]))
        optical_to_board = inverse_transform(base_to_optical) @ base_to_tool @ tool_to_board
        row = {
            "schema_version": 1,
            "base_frame": "nero_base_link",
            "tool_frame": "nero_flange_link",
            "optical_frame": "d435_supply_color_optical_frame",
            "base_to_tool": encode_transform(base_to_tool),
            "optical_to_board": encode_transform(optical_to_board),
            "reprojection_rmse_px": 0.2,
            "board_columns": 7,
            "board_rows": 5,
            "square_size_m": 0.025,
        }
        (samples / f"{i:04}.json").write_text(json.dumps(row), encoding="utf-8")
    return tmp_path, base_to_optical, tool_to_board


def test_cli_recovers_camera_pose_in_robot_base_frame(sample_session):
    session, camera, board_mount = sample_session
    main(["--session", str(session)])
    result = json.loads((session / "calibration.json").read_text())
    np.testing.assert_allclose(parse_transform(result["base_to_optical"]), camera, atol=1e-8)
    np.testing.assert_allclose(parse_transform(result["tool_to_board"]), board_mount, atol=1e-8)
    np.testing.assert_allclose(result["metrics"]["holdout"]["translation_mm"]["max"], 0, atol=1e-7)
    assert result["metrics"]["train"]["count"] == 11
    assert [row["id"] for row in result["metrics"]["holdout"]["samples"]] == ["0003", "0006", "0010"]


def test_explicit_validation_sample_does_not_affect_fit(sample_session):
    session, camera, _ = sample_session
    name = session / "samples" / "0002.json"
    data = json.loads(name.read_text())
    data["holdout"] = True
    data["optical_to_board"]["translation"][0] += 0.020
    name.write_text(json.dumps(data))
    result = solve_session(session, holdout_names=["0009.json"])
    np.testing.assert_allclose(parse_transform(result["base_to_optical"]), camera, atol=1e-8)
    assert result["metrics"]["holdout"]["count"] == 2
    assert result["metrics"]["holdout"]["translation_mm"]["max"] == pytest.approx(20)


def test_rejects_motion_around_one_axis(sample_session):
    session, _, _ = sample_session
    for i, path in enumerate(sorted((session / "samples").glob("*.json"))):
        data = json.loads(path.read_text())
        data["base_to_tool"] = encode_transform(transform([0, 0, i / 20], [0, 0, 0]))
        path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="Add tilt about a second axis"):
        solve_session(session)


def test_rejects_mixed_board_scale(sample_session):
    session, _, _ = sample_session
    path = session / "samples" / "0004.json"
    data = json.loads(path.read_text())
    data["square_size_m"] = 0.024
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="0004.json: board .* differs"):
        solve_session(session)
