"""Validate the entire site profile before creating any command publisher."""
from dataclasses import dataclass, fields, replace
from pathlib import Path
import sys
from typing import Optional

from inlet_vision.config import code_count, number, read_yaml, station_id
from inlet_vision.config_paths import base_workspace


def servo_profile(*, vehicle=None, sim=False, snapshot=None):
    """Only base owns actuator calibration. A SITL run can replay its archived copy."""
    base = base_workspace()
    source = base / "src/uav_servo/src"
    if source.is_dir() and str(source) not in sys.path:
        sys.path.insert(0, str(source))
    try:
        from uav_servo.configuration import load_servo_config, validate_servo
    except ImportError as exc:
        raise ValueError("请更新 uav_base_ws 的 uav_servo，并核对 UAV_BASE_WS") from exc
    if sim:
        if vehicle is not None:
            raise ValueError("仿真不能指定实机舵机档案")
        path = (Path(snapshot) / "servo.yaml" if snapshot is not None
                else base / "src/uav_servo/config/simulation.yaml")
        return validate_servo(read_yaml(path), simulated=True)
    if not vehicle or snapshot is not None:
        raise ValueError("实机舵机需要指定底座机体档案 --vehicle")
    return load_servo_config(base / Path(vehicle).expanduser())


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
    touchdown_speed_mps: float = 0.30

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
                and self.touchdown_speed_mps <= 0.4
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
    # Derived at launch from the selected base profile, never set by mission.yaml.
    angles_deg: Optional[list] = None
    ack_timeout_s: Optional[float] = None

    def __post_init__(self):
        number(self.post_disarm_delay_s, "post_disarm_delay_s")
        number(self.capture_radius_m, "release.capture_radius_m")
        number(self.max_rebound_m, "max_rebound_m")
        number(self.landed_max_height_m, "landed_max_height_m")
        if self.angles_deg is None and self.ack_timeout_s is None:
            return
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
    release_enabled: bool
    sim_auto_start: bool = True
    autoland: bool = True
    disarm_height_m: float = 0.21

    def __post_init__(self):
        if type(self.physical_verified) is not bool:
            raise ValueError("physical_verified must be boolean")
        if type(self.sim_auto_start) is not bool:
            raise ValueError("sim_auto_start must be boolean")
        if type(self.autoland) is not bool:
            raise ValueError("autoland must be boolean")
        number(self.disarm_height_m, "disarm_height_m", upper=0.35)
        if not self.autoland and (self.disarm_height_m > self.release.landed_max_height_m
                                  or self.disarm_height_m >= self.approach.min_height_m):
            raise ValueError("disarm_height_m 必须低于引导下限，且不超过 landed_max_height_m")
        if type(self.release_enabled) is not bool:
            raise ValueError("release_enabled must be boolean")
        station_id(self.station)
        if self.release.capture_radius_m < self.approach.final_xy_tolerance_m:
            raise ValueError("pusher capture radius smaller than handoff tolerance")

    @property
    def landing_description(self):
        if self.autoland:
            return "autoland=true，末段交给 PX4 LAND"
        return (f"autoland=false，OFFBOARD 末段下降指令 {self.approach.touchdown_speed_mps:g} m/s，"
                f"ON_GROUND 且机体距码面不超过 {self.disarm_height_m:g} m 后请求正常上锁")

    def with_servo(self, profile):
        if not self.release_enabled:
            raise ValueError("禁止为已关闭投放的任务绑定舵机")
        angles = list(profile["idle_deg"])
        angles[profile["channel"]] = profile["open_deg"]
        return replace(self,
                       approach=replace(self.approach, outlet_xy_m=profile["position_flu_m"][:2]),
                       release=replace(self.release, angles_deg=angles, ack_timeout_s=profile["ack_timeout_s"]))

    @classmethod
    def load(cls, path):
        params = read_yaml(path)
        if "release_enabled" not in params:
            raise ValueError("请在 mission.yaml 明确设置 release_enabled")
        if params.get("autoland") is False and "disarm_height_m" not in params:
            raise ValueError("关闭 autoland 时请明确填写 disarm_height_m（单位 m）")
        if "outlet_xy_m" in params["approach"] or {"angles_deg", "ack_timeout_s"} & params["release"].keys():
            raise ValueError("请从 mission.yaml 删除 outlet_xy_m、angles_deg、ack_timeout_s，"
                             "在底座机体的 servo/servo.yaml 维护舵机参数")
        # Accept previously validated local profiles without treating their
        # old post-lock visual options as flight-control parameters.
        approach = params["approach"]
        if "min_codes" in approach:
            code_count(approach.pop("min_codes"))
        if "review_frames" in approach:
            old = approach.pop("review_frames")
            if type(old) is not int or not 2 <= old <= 120:
                raise ValueError("invalid legacy review_frames")
        params["approach"] = Approach(outlet_xy_m=[0., 0.], **approach)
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
