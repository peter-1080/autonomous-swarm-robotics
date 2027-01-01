import cv2
import numpy as np
from pupil_apriltags import Detector
from config import (
    CAMERA_INDEX, ARENA_WIDTH_MM, ARENA_HEIGHT_MM,
    CORNER_TAG_IDS, ROBOT_TAG_IDS, BOX_TAG_IDS, APRILTAG_FAMILY
)

class SwarmVision:
    def __init__(self):
        self.cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Cannot open DroidCam USB camera index {CAMERA_INDEX}. "
                "Check DroidCam and try CAMERA_INDEX 0, 1 or 2."
            )
        self.detector = Detector(
            families=APRILTAG_FAMILY,
            nthreads=2,
            quad_decimate=1.0,
            refine_edges=1
        )
        self.homography = None

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            return None, {}
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detections = self.detector.detect(gray, estimate_tag_pose=False)
        tags = {int(d.tag_id): d for d in detections}

        if all(tag_id in tags for tag_id in CORNER_TAG_IDS):
            src = np.float32([tags[i].center for i in CORNER_TAG_IDS])
            dst = np.float32([
                [0, 0], [ARENA_WIDTH_MM, 0],
                [ARENA_WIDTH_MM, ARENA_HEIGHT_MM], [0, ARENA_HEIGHT_MM]
            ])
            self.homography, _ = cv2.findHomography(src, dst)

        objects = {}
        if self.homography is not None:
            mapping = {f"robot{rid}": tid for rid, tid in ROBOT_TAG_IDS.items()}
            mapping.update({f"box{name}": tid for name, tid in BOX_TAG_IDS.items()})
            for name, tag_id in mapping.items():
                if tag_id in tags:
                    p = np.float32([[tags[tag_id].center]])
                    q = cv2.perspectiveTransform(p, self.homography)[0][0]
                    objects[name] = (float(q[0]), float(q[1]))
        return frame, objects

    def close(self):
        self.cap.release()
