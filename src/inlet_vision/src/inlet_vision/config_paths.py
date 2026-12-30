"""File-level overrides shared by ROS nodes, SITL and ROS-free tools."""
import argparse
import os
from pathlib import Path


# Only the board and waypoints have different defaults for the two platforms.
# The mission (including sim_auto_start) is shared, as before.
PACKAGES = {
    "mission.yaml": "inlet_mission",
    "waypoints.yaml": "inlet_mission",
    "board.yaml": "inlet_vision",
    "sensors.yaml": "inlet_bringup",
    "simulation.yaml": "inlet_bringup",
    "sim/board.yaml": "inlet_bringup",
    "sim/waypoints.yaml": "inlet_bringup",
}


def _layout():
    module = Path(__file__).resolve()
    if module.parents[1].name == "src":  # source tree, also used by Catkin devel
        return module.parents[3], module.parents[4] / "config/local"
    # Installed Catkin packages live under <prefix>/share. An in-tree install
    # shares the workspace's local files without installing them into a package.
    import rospkg
    share = Path(rospkg.RosPack().get_path("inlet_vision")).parent
    prefix = share.parent
    root = prefix.parent if prefix.name == "install" else prefix
    return share, root / "config/local"


PACKAGE_ROOT, LOCAL = _layout()


def base_workspace():
    return Path(os.environ.get("UAV_BASE_WS", "~/uav_base_ws")).expanduser().resolve()


def template(key):
    return PACKAGE_ROOT / PACKAGES[key] / "config" / Path(key).name


def config_path(name, *, sim=False, explicit=None, snapshot=None):
    """Prefer explicit paths and archived run files. Only absence permits fallback."""
    if explicit is not None:
        return Path(explicit).expanduser().absolute()
    key = "sim/" + name if sim and "sim/" + name in PACKAGES else name
    default = template(key)
    choices = [LOCAL / key]
    if snapshot is not None:
        choices.insert(0, Path(snapshot) / name)
    for candidate in choices:
        try:
            candidate.lstat()  # A broken link, unreadable or invalid file must fail visibly.
        except FileNotFoundError:
            continue
        if not candidate.is_file():
            raise ValueError("配置不是可用的文件 " + str(candidate))
        return candidate
    return default


def initialize():
    for key in PACKAGES:
        target = LOCAL / key
        source = template(key)
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.is_file():
            print("[保留]", target)
            continue
        data = source.read_bytes()
        with target.open("xb") as output:
            output.write(data)
        print("[复制]", source, "->", target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="创建 config/local，仅补齐缺少的配置，不覆盖已有文件。")
    parser.add_argument("--show", action="store_true", help="只显示当前生效路径，不写入文件")
    args = parser.parse_args()
    try:
        if args.show:
            for key in PACKAGES:
                print(key, "->", config_path(Path(key).name, sim=key.startswith("sim/")))
        else:
            initialize()
            print("请在 sensors.yaml 指定底座机体档案，核对实机站号和航线。相机和舵机参数统一在 uav_base_ws 维护。")
    except (OSError, ValueError) as exc:
        parser.exit(1, "[配置] %s\n" % exc)
