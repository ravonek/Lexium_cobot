"""Tomato detection + ripeness + 3D position, independent of ROS.

Logic ported from vision/detect_camera.py:
  - YOLO-seg instance mask and class (type b/l + ripeness)
  - distance = median depth over the eroded mask -> robust to holes/edges
  - XYZ (m, camera optical frame) of the mask centroid, Z = front surface of the fruit
  - target = nearest fully ripe tomato with valid depth
"""
import time
from dataclasses import dataclass

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

# BGR colors per class
COLORS = {
    "b_fully_ripened": (40, 40, 230), "l_fully_ripened": (40, 40, 230),
    "b_half_ripened": (0, 150, 255), "l_half_ripened": (0, 150, 255),
    "b_green": (60, 200, 60), "l_green": (60, 200, 60),
}
RU = {"fully_ripened": "spelyj", "half_ripened": "polu", "green": "zelenyj"}  # ASCII: cv2 can't draw Cyrillic
MIN_DEPTH, MAX_DEPTH = 0.15, 3.0  # m, valid D435i working range for us


@dataclass
class Tomato:
    cls: str
    conf: float
    center_px: tuple
    dist: float          # m, 0 if unknown
    xyz: tuple           # m, camera frame (X right, Y down, Z forward)
    diameter: float      # m, approximate
    ripe: bool
    poly: np.ndarray = None

    @property
    def kind(self):
        return "cherry" if self.cls.startswith("l_") else "tomato"

    @property
    def ripeness(self):
        return self.cls.split("_", 1)[1]


def measure(mask, depth_m, intr, cls, conf):
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    cx, cy = int(xs.mean()), int(ys.mean())
    # erode so mask edges (background leaking in) don't spoil the depth
    k = max(3, int(np.sqrt(len(xs)) * 0.15) | 1)
    inner = cv2.erode(mask, np.ones((k, k), np.uint8))
    if inner.sum() < 20:
        inner = mask
    d = depth_m[inner.astype(bool)]
    d = d[(d > MIN_DEPTH) & (d < MAX_DEPTH)]
    dist = float(np.median(d)) if len(d) > 10 else 0.0
    xyz, diam = (0.0, 0.0, 0.0), 0.0
    if dist > 0:
        xyz = tuple(rs.rs2_deproject_pixel_to_point(intr, [cx, cy], dist))
        w_px = xs.max() - xs.min()
        diam = w_px * dist / intr.fx
    return Tomato(cls, conf, (cx, cy), dist, xyz, diam, cls.endswith("fully_ripened"))


def draw(img, t: Tomato, target=False):
    color = COLORS.get(t.cls, (255, 255, 255))
    mask = np.zeros(img.shape[:2], np.uint8)
    cv2.fillPoly(mask, [t.poly], 1)
    overlay = img.copy()
    overlay[mask.astype(bool)] = color
    cv2.addWeighted(overlay, 0.35, img, 0.65, 0, img)
    cv2.polylines(img, [t.poly], True, color, 3 if t.ripe else 1)
    label = f"{'cherry' if t.kind == 'cherry' else 'tomat'} {RU.get(t.ripeness, t.ripeness)} {t.conf:.2f}"
    label2 = f"{t.dist * 100:.0f} cm  d~{t.diameter * 100:.1f} cm" if t.dist else "no depth"
    x, y = t.center_px
    if t.ripe:
        cv2.drawMarker(img, (x, y), (255, 255, 255), cv2.MARKER_CROSS, 22, 2)
    if target:
        cv2.circle(img, (x, y), 30, (255, 255, 255), 2)
    for i, s in enumerate((label, label2)):
        org = (x - 60, y - 30 + i * 22)
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)


class RealSense:
    """D435i: color + depth aligned to color, with hole filling / smoothing."""

    def __init__(self, width=1280, height=720, fps=30, serial=""):
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        if serial:
            cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        profile = self.pipeline.start(cfg)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.align = rs.align(rs.stream.color)
        self.filters = [rs.spatial_filter(), rs.temporal_filter(), rs.hole_filling_filter()]
        for _ in range(15):  # warm up: auto-exposure settles in the first frames
            self.pipeline.wait_for_frames()

    def read(self, timeout_ms=1000):
        """-> (bgr image, depth in meters float32) or (None, None)."""
        fs = self.align.process(self.pipeline.wait_for_frames(timeout_ms))
        depth_f, color_f = fs.get_depth_frame(), fs.get_color_frame()
        if not depth_f or not color_f:
            return None, None
        for f in self.filters:
            depth_f = f.process(depth_f)
        depth_f = depth_f.as_depth_frame()
        img = np.asanyarray(color_f.get_data()).copy()
        depth_m = np.asanyarray(depth_f.get_data()).astype(np.float32) * self.depth_scale
        return img, depth_m

    def stop(self):
        self.pipeline.stop()


class TomatoDetector:
    def __init__(self, weights, conf=0.4, imgsz=640, device=None):
        self.model = YOLO(weights)
        self.names = self.model.names
        self.conf, self.imgsz, self.device = conf, imgsz, device or None

    def detect(self, img, depth_m, intr):
        """-> (list[Tomato], target index or -1, inference ms)."""
        t0 = time.time()
        r = self.model.predict(img, imgsz=self.imgsz, conf=self.conf, device=self.device, quantize=16,
                               agnostic_nms=True, verbose=False, retina_masks=False)[0]
        infer_ms = (time.time() - t0) * 1000

        tomatoes = []
        if r.masks is not None:
            for poly, c, cf in zip(r.masks.xy, r.boxes.cls.tolist(), r.boxes.conf.tolist()):
                if len(poly) < 3:
                    continue
                poly = poly.astype(np.int32)
                mask = np.zeros(img.shape[:2], np.uint8)
                cv2.fillPoly(mask, [poly], 1)
                t = measure(mask, depth_m, intr, self.names[int(c)], cf)
                if t:
                    t.poly = poly
                    tomatoes.append(t)

        ripe = [i for i, t in enumerate(tomatoes) if t.ripe and t.dist > 0]
        target = min(ripe, key=lambda i: tomatoes[i].dist) if ripe else -1
        return tomatoes, target, infer_ms
