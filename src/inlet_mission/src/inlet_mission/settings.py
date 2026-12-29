"""Validate the entire site profile before creating any command publisher."""
from dataclasses import dataclass, fields

from inlet_vision.config import code_count, number, read_yaml, station_id


@dataclass(frozen=True)
class Approach:
    timeout_s: float
    lost_timeout_s: float
    observation_max_age_s: float
    stable_time_s: float
    stable_frames: int
    max_target_shift_m: float
    max_target_yaw_shift_deg: float
    capture_radius_m: float
    xy_gain: float
    max_xy_mps: float
    max_descent_mps: float
    max_yaw_rate_deg_s: float
    xy_tolerance_m: float
    final_xy_tolerance_m: float
    yaw_tolerance_deg: float
    max_speed_mps: float
    max_tilt_deg: float
    min_height_m: float
    handoff_height_m: float
    max_height_m: float
    outlet_xy_m: list
    align_yaw: bool
    yaw_offset_deg: float
    # Defaults also apply to existing config/local profiles.
    max_pose_step_m: float = 0.10
    max_yaw_step_deg: float = 12.0
    coarse_max_xy_mps: float = 0.06
    coarse_timeout_s: float = 10.0
    pause_xy_m: float = 0.11
    track_stable_time_s: float = 0.35
    track_max_speed_mps: float = 0.12
    track_timeout_s: float = 40.0

    def __post_init__(self):
        for f in fields(self):
            if f.name not in ("outlet_xy_m", "align_yaw", "yaw_offset_deg"):
                number(getattr(self, f.name), f.name)
        number(self.yaw_offset_deg, "yaw_offset_deg", -180, 180, inclusive=True)
        if type(self.align_yaw) is not bool:
            raise ValueError("align_yaw must be boolean")
        if not isinstance(self.outlet_xy_m, list) or len(self.outlet_xy_m) != 2:
            raise ValueError("outlet_xy_m must be [forward, left]")
        for val in self.outlet_xy_m:
            number(val, "outlet_xy_m", -2, 2, inclusive=True)
        if type(self.stable_frames) is not int or not 2 <= self.stable_frames <= 120:
            raise ValueError("stable_frames must be an integer between 2 and 120")
        if not (self.observation_max_age_s <= 0.5
                and self.observation_max_age_s < self.lost_timeout_s < self.timeout_s
                and self.stable_time_s < self.timeout_s
                and self.final_xy_tolerance_m <= self.xy_tolerance_m < self.pause_xy_m < self.capture_radius_m
                and self.track_stable_time_s < self.track_timeout_s
                and self.track_max_speed_mps <= 0.30
                and self.xy_gain <= 5 and self.max_xy_mps <= 0.8 and self.max_descent_mps <= 0.4
                and self.min_height_m < self.handoff_height_m < self.max_height_m
                and self.max_yaw_rate_deg_s <= 30 and self.max_tilt_deg < 45
                and self.max_target_yaw_shift_deg < 90 and self.yaw_tolerance_deg < 90
                and self.max_pose_step_m <= 0.5 and self.max_yaw_step_deg <= 45
                and self.coarse_max_xy_mps <= 0.15 and self.coarse_timeout_s <= 40):
            raise ValueError("Inconsistent approach limits")


@dataclass(frozen=True)
class Release:
    post_disarm_delay_s: float
    capture_radius_m: float
    max_rebound_m: float
    landed_max_height_m: float
    angles_deg: list
    ack_timeout_s: float

    def __post_init__(self):
        number(self.post_disarm_delay_s, "post_disarm_delay_s")
        number(self.capture_radius_m, "release.capture_radius_m")
        number(self.max_rebound_m, "max_rebound_m")
        number(self.landed_max_height_m, "landed_max_height_m")
        number(self.ack_timeout_s, "ack_timeout_s")
        if (not isinstance(self.angles_deg, list) or len(self.angles_deg) not in (3, 6)
                or any(type(a) is not int or not 0 <= a <= 180 for a in self.angles_deg)):
            raise ValueError("angles_deg must contain exactly 3 or 6 integer angles in [0, 180]")


@dataclass(frozen=True)
class Settings:
    physical_verified: bool
    station: str
    approach: Approach
    release: Release
    sim_auto_start: bool = True
    release_enabled: bool = True  # Older profiles require the full servo interlock.

    def __post_init__(self):
        if type(self.physical_verified) is not bool:
            raise ValueError("physical_verified must be boolean")
        if type(self.sim_auto_start) is not bool:
            raise ValueError("sim_auto_start must be boolean")
        if type(self.release_enabled) is not bool:
            raise ValueError("release_enabled must be boolean")
        station_id(self.station)
        if self.release.capture_radius_m < self.approach.final_xy_tolerance_m:
            raise ValueError("pusher capture radius smaller than handoff tolerance")

    @classmethod
    def load(cls, path):
        params = read_yaml(path)
        # Accept previously validated local profiles without treating their
        # old post-lock visual options as flight-control parameters.
        approach = params["approach"]
        if "min_codes" in approach:
            code_count(approach.pop("min_codes"))
        if "review_frames" in approach:
            old = approach.pop("review_frames")
            if type(old) is not int or not 2 <= old <= 120:
                raise ValueError("invalid legacy review_frames")
        params["approach"] = Approach(**approach)
        params["release"] = Release(**params["release"])
        return cls(**params)


@dataclass(frozen=True)
class Route:
    waypoints: list
    frame: str
    startup: float
    waypoint: float
    landing: float

    @classmethod
    def load(cls, path):
        from uav_client import validate_mission
        return cls(*validate_mission(**read_yaml(path)))
