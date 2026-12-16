"""Detect corners of the printed ChArUco calibration board."""

import cv2
import numpy as np


CHARUCO_MARKER_RATIO = 0.70
MIN_CHARUCO_CORNERS = 12


def charuco_corners(gray, columns, rows, pitch, intrinsics=None, distortion=None):
    """Match detected inner corners to the IDs of the printed ChArUco board."""
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    board = aruco.CharucoBoard_create(
        columns + 1, rows + 1, pitch, pitch * CHARUCO_MARKER_RATIO, dictionary,
    )
    marker_corners, marker_ids, _ = aruco.detectMarkers(gray, dictionary)
    if marker_ids is None:
        raise ValueError("no ChArUco markers detected; check the printed board and lighting")

    known = np.flatnonzero(np.isin(marker_ids.ravel(), board.ids))
    visible_ids = marker_ids[known]
    if len(known) < 2:
        raise ValueError("too few markers from the ChArUco board are visible")
    if np.unique(visible_ids).size != visible_ids.size:
        raise ValueError("duplicate ChArUco marker IDs detected; keep only one board in view")

    count, corners, corner_ids = aruco.interpolateCornersCharuco(
        [marker_corners[index] for index in known],
        visible_ids,
        gray,
        board,
        cameraMatrix=intrinsics,
        distCoeffs=distortion,
    )
    if corner_ids is None or count < MIN_CHARUCO_CORNERS:
        raise ValueError(f"need at least {MIN_CHARUCO_CORNERS} ChArUco corners; show more of the board")

    ids = corner_ids.ravel()
    board_points = board.chessboardCorners.astype(np.float64)
    if ids.min() < 0 or ids.max() >= len(board_points) or np.unique(ids).size != count:
        raise ValueError("invalid or repeated ChArUco corner IDs")
    # Keep the origin at the first inner corner, as for the plain checkerboard.
    points = board_points[ids] - board_points[0]
    if np.unique(points[:, 0]).size < 3 or np.unique(points[:, 1]).size < 3:
        raise ValueError("ChArUco corners must cover at least three rows and three columns")
    return points, corners
