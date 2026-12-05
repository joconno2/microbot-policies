"""Overhead camera tracking with ArUco tags. This is how fitness is measured on the real robot.

Setup: one webcam looking down at the arena, six printed tags.

    tags 0, 1, 2, 3   flat on the floor, centers at the arena corners
                      (0, 0), (arena_x, 0), (arena_x, arena_y), (0, arena_y)
    tag 10            on top of the robot, the edge marked FRONT toward the robot's front
    tag 11            on top of the target (follow task only)

`python -m microbot tags` writes a printable sheet. Positions come out in
meters in the arena frame, the same frame the simulator uses.

The robot and target tags sit above the floor, so their positions shift a
little with camera angle. Mount the camera as close to straight overhead as
you can.
"""

from dataclasses import dataclass

import cv2
import numpy as np

CORNER_IDS = (0, 1, 2, 3)
ROBOT_ID = 10
TARGET_ID = 11
DICTIONARY = cv2.aruco.DICT_4X4_50


@dataclass
class Observation:
    robot_xy: np.ndarray     # meters
    robot_theta: float       # radians
    target_xy: object        # np.ndarray, or None if the target tag is not visible


class ArucoTracker:
    def __init__(self, camera=0, arena=(1.2, 1.2), width=1280, height=720):
        self.arena = arena
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARY),
                                                cv2.aruco.DetectorParameters())
        self.H = None
        self.cap = None
        if camera is not None:
            self.cap = cv2.VideoCapture(camera)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not self.cap.isOpened():
                raise RuntimeError(f"cannot open camera {camera}")

    def close(self):
        if self.cap is not None:
            self.cap.release()

    def _to_arena(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def locate(self, image):
        """Find the robot and target in one image. Returns an Observation, or None
        if the robot tag is missing or the arena corners have never been seen."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        tags = {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}

        # The camera is fixed, so the floor homography is refreshed whenever all
        # four corner tags are visible and reused when the robot hides one.
        if all(i in tags for i in CORNER_IDS):
            ax, ay = self.arena
            src = np.array([tags[i].mean(axis=0) for i in CORNER_IDS], dtype=np.float32)
            dst = np.array([[0, 0], [ax, 0], [ax, ay], [0, ay]], dtype=np.float32)
            self.H = cv2.getPerspectiveTransform(src, dst).astype(np.float64)
        if self.H is None or ROBOT_ID not in tags:
            return None

        # ArUco corner order: top-left, top-right, bottom-right, bottom-left.
        r = self._to_arena(tags[ROBOT_ID])
        front, back = (r[0] + r[1]) / 2, (r[2] + r[3]) / 2
        theta = float(np.arctan2(front[1] - back[1], front[0] - back[0]))
        target = self._to_arena(tags[TARGET_ID]).mean(axis=0) if TARGET_ID in tags else None
        return Observation(r.mean(axis=0), theta, target)

    def read(self):
        """Grab a camera image and locate the tags in it."""
        ok, image = self.cap.read()
        return self.locate(image) if ok else None


def tag_sheet(tag_px=300, margin=60) -> np.ndarray:
    """A printable image with the six tags, labeled."""
    ids = list(CORNER_IDS) + [ROBOT_ID, TARGET_ID]
    names = ["0 corner (0,0)", "1 corner (x,0)", "2 corner (x,y)", "3 corner (0,y)",
             "10 robot", "11 target"]
    d = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    cell = tag_px + 2 * margin
    sheet = np.full((2 * cell, 3 * cell), 255, np.uint8)
    for n, (i, name) in enumerate(zip(ids, names)):
        y, x = (n // 3) * cell + margin, (n % 3) * cell + margin
        sheet[y:y + tag_px, x:x + tag_px] = cv2.aruco.generateImageMarker(d, i, tag_px)
        cv2.putText(sheet, name, (x, y + tag_px + 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, 0, 2)
        if i == ROBOT_ID:
            cv2.putText(sheet, "FRONT", (x + tag_px // 2 - 45, y - 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, 0, 2)
    return sheet
