"""Pose interpolation and horizontal-plane, multi-QR resection. All lengths are SI."""
import math
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from .board import DIRECTIONS


def unit_quaternion(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q)
    if q.shape != (4,) or not 0.95 < n < 1.05:
        raise ValueError("invalid quaternion")
    return q / n


def rotation(q):
    """Active child-to-parent rotation, quaternion order x y z w."""
    x, y, z, w = unit_quaternion(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class PoseHistory:
    """Interpolate a bracketed map->body pose. Never substitute the latest pose."""
    def __init__(self, max_gap=0.12):
        self.samples = deque(maxlen=160)
        self.max_gap = max_gap

    def add(self, stamp, xyz, quat):
        xyz = np.asarray(xyz, dtype=np.float64)
        if (not math.isfinite(stamp) or stamp <= 0 or xyz.shape != (3,) or not np.isfinite(xyz).all()
                or (self.samples and stamp <= self.samples[-1][0])):
            return False
        self.samples.append((stamp, xyz, unit_quaternion(quat)))
        return True

    def at(self, stamp):
        nxt = None
        for sample in reversed(self.samples):
            t, p, q = sample
            if t == stamp:
                return p, rotation(q)
            if t < stamp:
                if nxt is None or nxt[0] - t > self.max_gap:
                    return None
                # At these short sample intervals normalized lerp is adequate.
                alpha = (stamp - t) / (nxt[0] - t)
                q2 = nxt[2] if q @ nxt[2] >= 0 else -nxt[2]
                mixed = q + alpha * (q2 - q)
                return p + alpha * (nxt[1] - p), rotation(mixed / np.linalg.norm(mixed))
            nxt = sample
        return None


class Camera:
    """Calibrated raw image with the optical frame expressed in map."""
    def __init__(self, size, k, d, model, xyz, attitude):
        self.size = tuple(size)
        self.k = np.asarray(k, dtype=np.float64).reshape(3, 3)
        self.d = np.asarray(d, dtype=np.float64).reshape(-1)
        self.xyz = np.asarray(xyz, dtype=np.float64).reshape(3)
        self.r = np.asarray(attitude, dtype=np.float64).reshape(3, 3)
        if (model not in ("plumb_bob", "rational_polynomial")
                or len(self.d) not in (4, 5, 8, 12, 14)
                or not all(np.isfinite(x).all() for x in (self.k, self.d, self.xyz, self.r))
                or min(self.k[0, 0], self.k[1, 1]) <= 0 or min(self.size) <= 0
                or not 0 <= self.k[0, 2] < self.size[0] or not 0 <= self.k[1, 2] < self.size[1]
                or not np.allclose(self.k[2], [0, 0, 1]) or not np.allclose(self.k[[0, 1], [1, 0]], 0)
                or not np.allclose(self.r.T @ self.r, np.eye(3), atol=1e-5)
                or np.linalg.det(self.r) < 0.99 or self.r[2, 2] > -0.5):
            raise ValueError("bad calibration or camera not downward-facing")

    def slopes(self, pixels):
        undistorted = cv2.undistortPoints(pixels.reshape(-1, 1, 2), self.k, self.d).reshape(-1, 2)
        rays = np.column_stack((undistorted, np.ones(len(undistorted)))) @ self.r.T
        if not np.isfinite(rays).all() or np.any(rays[:, 2] >= -0.25):
            raise ValueError("ray too close to horizon")
        return (rays[:, 0] + 1j * rays[:, 1]) / -rays[:, 2]

    def project(self, points):
        local = (points - self.xyz) @ self.r
        if not np.isfinite(local).all() or np.any(local[:, 2] <= 0):
            raise ValueError("point behind camera")
        return cv2.projectPoints(local, np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)


@dataclass(frozen=True)
class Estimate:
    center: np.ndarray
    yaw: float
    mask: int
    rms: float
    pixel: np.ndarray


def _similarity(model, image):
    # With a horizontal platform and known camera attitude the rectified rays
    # obey slope = offset + exp(i*yaw) * board_xy / camera_height.
    x = model - model.mean()
    coefficient = np.vdot(x, image - image.mean()) / np.vdot(x, x)
    if not math.isfinite(abs(coefficient)) or abs(coefficient) < 1e-8:
        raise ValueError("degenerate board")
    return image.mean() - coefficient * model.mean(), coefficient


def framing_target(camera, body_xyz, result):
    """Map XY to center the view at this attitude. Both poses belong to the image stamp."""
    axis = camera.r[:, 2]
    footprint = camera.xyz + axis * ((result.center[2] - camera.xyz[2]) / axis[2])
    return np.asarray(body_xyz)[:2] + result.center[:2] - footprint[:2]


def predicted_centers(board, camera, result):
    """Preview only. Project missing label centers, without creating any detections."""
    missing = {d: board.centers[d] for i, d in enumerate(DIRECTIONS) if not result.mask & (1 << i)}
    if not missing:
        return {}
    xy = np.asarray(list(missing.values())) * np.exp(1j * result.yaw)
    points = result.center + np.column_stack((xy.real, xy.imag, np.zeros(len(xy))))
    return dict(zip(missing, camera.project(points)))


def estimate(board, camera, detections, *, allow_framing=False):
    """Use measured black-symbol corners only. Two-code solutions are for framing only."""
    expected = {board.payload(d): d for d in DIRECTIONS}
    seen = {}
    for payload, points in detections:
        if payload not in expected:
            continue
        direction = expected[payload]
        if direction in seen:
            raise ValueError("duplicate " + direction)
        points = np.asarray(points, dtype=np.float64)
        if (points.shape != (4, 2) or not np.isfinite(points).all() or np.any(points < 1)
                or np.any(points >= np.array(camera.size) - 1)
                or not cv2.isContourConvex(points.astype(np.float32))
                or np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1).min() < board.min_side_px):
            raise ValueError("invalid/clipped/small " + direction)
        seen[direction] = points
    if len(seen) < (2 if allow_framing else board.min_codes):
        raise ValueError("only %d code(s)" % len(seen))

    polygons = np.array(list(seen.values()))
    slopes = camera.slopes(polygons).reshape(-1, 4)
    centers = np.array([board.centers[d] for d in seen])
    offset, coefficient = _similarity(centers, slopes.mean(axis=1))
    # ZBar returns a convex polygon; the first corner and winding can vary.
    # The ID-based fit predicts a unique corner association even at arbitrary yaw.
    model = np.array([board.corners(d) for d in seen])
    predicted = offset + coefficient * model
    order = np.abs(predicted[:, :, None] - slopes[:, None, :]).argmin(axis=2)
    if np.any(np.sort(order, axis=1) != np.arange(4)):
        raise ValueError("ambiguous corners")
    rows = np.arange(len(seen))[:, None]
    ordered = slopes[rows, order].reshape(-1)
    model = model.reshape(-1)
    offset, coefficient = _similarity(model, ordered)
    height = 1 / abs(coefficient)
    if not board.min_camera_height_m <= height <= board.max_camera_height_m:
        raise ValueError("height outside measurement range")
    center = camera.xyz + height * np.array([offset.real, offset.imag, -1.0])
    delta = model * (height * coefficient)
    corners = center + np.column_stack((delta.real, delta.imag, np.zeros(len(delta))))
    pixel_error = camera.project(corners) - polygons[rows, order].reshape(-1, 2)
    errors = np.linalg.norm(pixel_error, axis=1)
    rms = math.sqrt(np.mean(errors ** 2))
    if not math.isfinite(rms) or rms > board.max_rms_px or errors.max() > board.max_corner_px:
        raise ValueError("inconsistent board %.1f px" % rms)
    mask = sum(1 << DIRECTIONS.index(d) for d in seen)
    yaw = math.atan2(coefficient.imag, coefficient.real)
    return Estimate(center, yaw, mask, rms, camera.project(center[None, :])[0])
