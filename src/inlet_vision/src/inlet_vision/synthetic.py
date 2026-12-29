"""Pinhole fixture for offline tests only. SITL uses the Gazebo OpenNI RGB sensor."""
from pathlib import Path

import cv2
import numpy as np

from .board import DIRECTIONS, MODULES, QUIET
from .decode import detect

# Nominal camera: image top = forward, right = body right, optical Z down.
DOWN = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
# Approximate the FI675 bench optics for 50 mm symbols, with the principal
# point at image center. Live camera calibration still comes from uav_base_ws.
SIZE = (1920, 1080)
K = np.array([[1182.4, 0., 960.], [0., 1181.48, 540.], [0., 0., 1.]])


class Station:
    def __init__(self, board, marker_dir):
        self.board = board
        self.codes = {}
        for d in DIRECTIONS:
            img = cv2.imread(str(Path(marker_dir) / (d + ".png")), cv2.IMREAD_GRAYSCALE)
            if img is None or [name for name, _ in detect(img)] != [board.payload(d)]:
                raise ValueError("Regenerate printed markers for " + board.station)
            self.codes[d] = img

    def render(self, camera, center, yaw, visible=DIRECTIONS):
        image = np.full(camera.size[::-1], 182, np.uint8)
        if camera.xyz[2] - center[2] < 0.16:
            return image
        for d in visible:
            code = self.codes[d]
            scale = len(code) / (MODULES + QUIET*2)
            lo = QUIET * scale - 0.5
            hi = (QUIET + MODULES) * scale - 0.5
            source = np.float32([[lo, lo], [hi, lo], [hi, hi], [lo, hi]])
            corners = np.array(self.board.corners(d)) * np.exp(1j * yaw)
            world = center + np.column_stack((corners.real, corners.imag, np.zeros(4)))
            if ((world - camera.xyz) @ camera.r)[:, 2].min() < 0.05:
                continue
            dst = camera.project(world).astype(np.float32)
            # Only rasterize the region occupied by this label.
            margin = np.ptp(dst, axis=0).max() * 0.45 + 2
            x, y = np.maximum(0, np.floor(dst.min(axis=0) - margin).astype(int))
            u, v = np.minimum(camera.size, np.ceil(dst.max(axis=0) + margin).astype(int))
            if x < u and y < v:
                transform = cv2.getPerspectiveTransform(source, dst - np.float32([x, y]))
                cv2.warpPerspective(code, transform, (int(u-x), int(v-y)), dst=image[y:v, x:u],
                                    flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT)
        return cv2.GaussianBlur(image, (3, 3), 0.65)
