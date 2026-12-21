"""Single source of dimensions for printing, simulation and measurement."""
from dataclasses import dataclass

from .config import code_count, number, read_yaml, station_id

DIRECTIONS = "UDLR"
MODULES = 21
QUIET = 4


@dataclass(frozen=True)
class Board:
    station: str
    symbol_size_m: float
    radius_ud_m: float
    radius_lr_m: float
    min_codes: int
    min_side_px: int
    max_rms_px: float
    max_corner_px: float
    min_camera_height_m: float
    max_camera_height_m: float

    def __post_init__(self):
        station_id(self.station)
        code_count(self.min_codes)
        for key in ("symbol_size_m", "radius_ud_m", "radius_lr_m", "min_side_px",
                    "max_rms_px", "max_corner_px", "min_camera_height_m", "max_camera_height_m"):
            number(getattr(self, key), key)
        if (self.radius_ud_m < self.paper_m and self.radius_lr_m < self.paper_m
                or min(self.radius_ud_m, self.radius_lr_m) <= self.paper_m / 2):
            raise ValueError("Overlapping labels or no opening at the center")
        if self.min_camera_height_m >= self.max_camera_height_m or self.max_corner_px < self.max_rms_px:
            raise ValueError("Inconsistent height or pixel error limits")

    @property
    def paper_m(self):
        return self.symbol_size_m * (MODULES + 2 * QUIET) / MODULES

    @property
    def centers(self):
        # Complex x + iy (forward, left). In the top view, U is +x, L is +y.
        return dict(zip(DIRECTIONS, (self.radius_ud_m, -self.radius_ud_m,
                                     1j * self.radius_lr_m, -1j * self.radius_lr_m)))

    def payload(self, direction):
        return self.station + "-" + direction

    def corners(self, direction):
        # TL, TR, BR, BL as seen from above, looking towards U.
        half = self.symbol_size_m * 0.5
        return [self.centers[direction] + half * delta
                for delta in (1+1j, 1-1j, -1-1j, -1+1j)]

    @classmethod
    def load(cls, path):
        return cls(**read_yaml(path))
