"""Single source of dimensions for printing, simulation and measurement."""
from dataclasses import dataclass

from .config import code_count, number, read_yaml, station_id

DIRECTIONS = "UDLR"
# IDs and mask bits are unchanged. The board's forward axis bisects U and R.
QUADRANTS = {"U": (1, 1), "D": (-1, -1), "L": (-1, 1), "R": (1, -1)}
MODULES = 21
QUIET = 4


@dataclass(frozen=True)
class Board:
    station: str
    symbol_size_m: float
    centers_m: dict
    min_codes: int
    min_side_px: int
    max_rms_px: float
    max_corner_px: float
    min_camera_height_m: float
    max_camera_height_m: float

    def __post_init__(self):
        station_id(self.station)
        code_count(self.min_codes)
        for key in ("symbol_size_m", "min_side_px",
                    "max_rms_px", "max_corner_px", "min_camera_height_m", "max_camera_height_m"):
            number(getattr(self, key), key)
        if not isinstance(self.centers_m, dict) or set(self.centers_m) != set(DIRECTIONS):
            raise ValueError("centers_m 需要 U、D、L、R 四个码心")
        for key, signs in QUADRANTS.items():
            xy = self.centers_m[key]
            if not isinstance(xy, list) or len(xy) != 2:
                raise ValueError("centers_m." + key + " 必须为 [前, 左]，单位 m")
            for val, sign in zip(xy, signs):
                number(val, "centers_m." + key, -1, 1, inclusive=True)
                # Each entire label must stay in its own quadrant, clear of axes.
                if val * sign <= self.paper_m / 2:
                    raise ValueError("核对码贴位置和尺寸，U 前左、R 前右、L 后左、D 后右")
                # The FI675 top plate ends at 335.7 mm and each pusher spans ±125 mm.
                if self.station == "FI675" and (abs(val) - self.paper_m/2 <= .125
                                                or abs(val) + self.paper_m/2 > .3357):
                    raise ValueError("FI675 码贴越出台面或进入推杆区域，请核对 centers_m 和白边")
        if self.min_camera_height_m >= self.max_camera_height_m or self.max_corner_px < self.max_rms_px:
            raise ValueError("Inconsistent height or pixel error limits")

    @property
    def paper_m(self):
        return self.symbol_size_m * (MODULES + 2 * QUIET) / MODULES

    @property
    def centers(self):
        # Preserve mask ordering even when YAML keys are in a different order.
        return {d: complex(*self.centers_m[d]) for d in DIRECTIONS}

    def payload(self, direction):
        return self.station + "-" + direction

    def corners(self, direction):
        # TL, TR, BR, BL as seen from above, looking away from the service door.
        half = self.symbol_size_m * 0.5
        return [self.centers[direction] + half * delta
                for delta in (1+1j, 1-1j, -1-1j, -1+1j)]

    @classmethod
    def load(cls, path):
        cfg = read_yaml(path)
        if {"radius_ud_m", "radius_lr_m"} & cfg.keys():
            raise ValueError(f"{path} 仍为十字布局。请按四角贴法更换码贴和 board.yaml，核对 centers_m")
        return cls(**cfg)
