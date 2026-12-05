"""The overhead tracker on synthetic camera images with known poses."""

import cv2
import numpy as np
import pytest

from microbot.overhead import CORNER_IDS, DICTIONARY, ROBOT_ID, TARGET_ID, ArucoTracker, tag_sheet

PX_PER_M = 500
PAD = 100          # white border around the arena, pixels
ARENA = (1.2, 1.0)


def paste_tag(canvas, tag_id, xy, size_m, theta=0.0):
    """Draw a tag centered at arena position xy. theta is the direction its top edge faces."""
    d = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    s = int(size_m * PX_PER_M)
    tag = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(d, tag_id, s), 6, 6, 6, 6,
                             cv2.BORDER_CONSTANT, value=255)
    s = tag.shape[0]
    cx, cy = xy[0] * PX_PER_M + PAD, xy[1] * PX_PER_M + PAD
    # Tag image "up" is -y in the image. Rotate so up points along theta.
    ang = theta + np.pi / 2
    c, si = np.cos(ang), np.sin(ang)
    M = np.array([[c, -si, cx - (c * s / 2 - si * s / 2)],
                  [si, c, cy - (si * s / 2 + c * s / 2)]])
    mask = cv2.warpAffine(np.full_like(tag, 255), M, canvas.shape[::-1])
    warped = cv2.warpAffine(tag, M, canvas.shape[::-1], flags=cv2.INTER_NEAREST)
    canvas[mask > 0] = warped[mask > 0]


def scene(robot_xy, robot_theta, target_xy=None, corners=CORNER_IDS, tilt=True):
    h = int(ARENA[1] * PX_PER_M) + 2 * PAD
    w = int(ARENA[0] * PX_PER_M) + 2 * PAD
    canvas = np.full((h, w), 200, np.uint8)
    spots = [(0, 0), (ARENA[0], 0), ARENA, (0, ARENA[1])]
    for i, xy in zip(CORNER_IDS, spots):
        if i in corners:
            paste_tag(canvas, i, xy, 0.10)
    paste_tag(canvas, ROBOT_ID, robot_xy, 0.06, robot_theta)
    if target_xy is not None:
        paste_tag(canvas, TARGET_ID, target_xy, 0.06)
    if tilt:   # a camera that is off to one side, not straight overhead
        src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        dst = np.float32([[60, 30], [w - 20, 0], [w, h], [0, h - 50]])
        canvas = cv2.warpPerspective(canvas, cv2.getPerspectiveTransform(src, dst), (w, h),
                                     borderValue=200)
    return canvas


@pytest.mark.parametrize("xy,theta", [((0.3, 0.4), 0.0), ((0.9, 0.2), 1.2), ((0.6, 0.8), -2.5),
                                      ((0.2, 0.7), 3.0)])
def test_recovers_pose(xy, theta):
    tracker = ArucoTracker(camera=None, arena=ARENA)
    obs = tracker.locate(scene(xy, theta, target_xy=(0.7, 0.5)))
    assert obs is not None
    np.testing.assert_allclose(obs.robot_xy, xy, atol=0.01)
    np.testing.assert_allclose(obs.target_xy, (0.7, 0.5), atol=0.01)
    err = (obs.robot_theta - theta + np.pi) % (2 * np.pi) - np.pi
    assert abs(err) < np.radians(4)


def test_missing_tags():
    tracker = ArucoTracker(camera=None, arena=ARENA)
    # No homography yet and a corner tag hidden: nothing to report.
    assert tracker.locate(scene((0.5, 0.5), 0.0, corners=(0, 1, 2))) is None
    # Once the corners were seen, a hidden corner no longer matters.
    assert tracker.locate(scene((0.5, 0.5), 0.0)) is not None
    obs = tracker.locate(scene((0.4, 0.6), 0.5, corners=(0, 1, 2)))
    np.testing.assert_allclose(obs.robot_xy, (0.4, 0.6), atol=0.01)
    assert obs.target_xy is None
    assert tracker.locate(np.full((400, 400), 200, np.uint8)) is None


def test_tag_sheet_contains_all_six_tags():
    sheet = tag_sheet()
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARY),
                                  cv2.aruco.DetectorParameters())
    _, ids, _ = det.detectMarkers(sheet)
    assert sorted(ids.ravel().tolist()) == sorted(list(CORNER_IDS) + [ROBOT_ID, TARGET_ID])
