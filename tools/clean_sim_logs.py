#!/usr/bin/env python3
"""手动清理进料口项目的旧仿真。默认只预览，绝不清空整个日志目录。"""
import argparse
import fcntl
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
RUN = re.compile(r"sitl_\d{8}_\d{6}_[A-Za-z0-9]{4}")
DATE = re.compile(r"\d{4}-\d{2}-\d{2}")
ULOG = re.compile(r"\d{2}_\d{2}_\d{2}\.ulg")


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def owned(path):
    return not path.is_symlink() and path.lstat().st_uid == os.getuid()


def valid_dir(path):
    return owned(path) and path.is_dir() and path.resolve(strict=True) == path


def check_run(path):
    require(path.parent == ROOT / "logs" and RUN.fullmatch(path.name) and valid_dir(path),
            "仿真路径异常，已停止 " + str(path))
    for p in [path, *path.rglob("*")]:
        if p.is_symlink():
            require(p == path / "ros/log/latest" and p.resolve().parent == path / "ros/log",
                    "发现其他软链接，已停止 " + str(p))
        else:
            require(owned(p) and not p.is_mount() and (p.is_file() or p.is_dir()),
                    "存在其他用户的文件、挂载点或特殊文件，已停止 " + str(p))


def candidates(keep, include_px4):
    logs = ROOT / "logs"
    runs = sorted((p for p in logs.iterdir() if RUN.fullmatch(p.name) and valid_dir(p)), reverse=True)
    old = []
    for p in runs[keep:]:
        if (p / ".keep").exists() or not (p / "station.world").is_file() or not (p / "iris_downward_depth_camera.sdf").is_file():
            print("保留已标记或无法确认的目录", p)
            continue
        check_run(p)
        old.append(p)
    print(f"进料口仿真目录共 {len(runs)} 个，将清理 {len(old)} 个。")
    if not include_px4:
        return old
    try:
        from pyulog import ULog
    except ImportError:
        raise SystemExit("缺少 pyulog，不能核验飞控型号。未删除任何内容。")
    base = Path.home() / ".ros/log"
    if not base.exists():
        return old
    require(valid_dir(base), "全局日志路径异常，已停止")
    files = []
    for d in base.iterdir():
        if not DATE.fullmatch(d.name) or not valid_dir(d) or d.is_mount() or (d / ".keep").exists():
            continue
        for p in d.iterdir():
            if not ULOG.fullmatch(p.name) or not owned(p) or not p.is_file() or p.stat().st_nlink != 1:
                continue
            try:
                meta = ULog(str(p), parse_header_only=True).msg_info_dict
            except Exception:
                print("跳过无法解析的文件", p)
                continue
            if (meta.get("ver_hw"), meta.get("sys_name"), meta.get("sys_os_name")) == ("PX4_SITL", "PX4", "Linux"):
                files.append(p)
    files.sort(key=lambda p: (p.stat().st_mtime_ns, p.name), reverse=True)
    print(f"~/.ros/log 中核实的 PX4 仿真 ULog 共 {len(files)} 份，将清理 {len(files[keep:])} 份。")
    return old + files[keep:]


def inventory(paths):
    info = {}
    for p in paths:
        for q in [p, *p.rglob("*")] if p.is_dir() else [p]:
            st = q.lstat()
            info[q] = (st.st_dev, st.st_ino, st.st_mode, st.st_mtime_ns, st.st_ctime_ns, st.st_blocks)
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--keep", type=int, default=10, help="每类至少保留最新 N 份，默认 10")
    ap.add_argument("--include-px4", action="store_true", help="也处理 ~/.ros/log 中所有工作空间的 PX4_SITL .ulg")
    ap.add_argument("--apply", action="store_true", help="列出候选后询问是否删除")
    args = ap.parse_args()
    require(args.keep >= 1, "--keep 至少为 1")
    require(os.getuid() != 0, "请使用普通 WSL 用户，不要用 sudo")
    logs = ROOT / "logs"
    require((ROOT / "src/inlet_bringup/launch/sitl.launch").is_file() and valid_dir(logs),
            "请在 uav_inlet_ws 产生仿真记录后，从 tools/ 运行此工具")
    items = candidates(args.keep, args.include_px4)
    if not items:
        print("没有需要清理的记录。")
        return
    before = inventory(items)
    for p in items:
        print("  ", p)
    size = sum(s[-1] for s in before.values()) / 2048
    print(f"共 {len(items)} 项，预计释放 {size:.2f} MiB。")
    if not args.apply:
        print("仅预览。确认需要删除时加 --apply。")
        return
    if input("删除后无法恢复。输入 yes 确认，其他输入取消：").strip() != "yes":
        print("已取消。")
        return
    require(shutil.rmtree.avoids_symlink_attacks, "系统缺少安全的目录删除支持")
    fd = os.open(logs / "sitl.lock", os.O_RDONLY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.include_px4:
            require(subprocess.run(["pgrep", "-x", "px4"], stdout=subprocess.DEVNULL).returncode == 1,
                    "PX4 仍在运行，请结束仿真后再试")
        require(items == candidates(args.keep, args.include_px4) and before == inventory(items),
                "日志发生变化，未执行清理，请重新预览")
        for p in items:
            if stat.S_ISDIR(before[p][2]):
                check_run(p)
                shutil.rmtree(p)
            else:
                require(p.parent.parent == Path.home() / ".ros/log" and p.resolve(strict=True) == p and owned(p),
                        "文件路径已变化，停止清理")
                p.unlink()
    finally:
        os.close(fd)
    print(f"已清理 {len(items)} 项。")


if __name__ == "__main__":
    try:
        main()
    except BlockingIOError:
        sys.exit("当前工作空间正在仿真，请稍后再试")
    except (KeyboardInterrupt, EOFError):
        sys.exit("已中止")
    except OSError as exc:
        sys.exit(f"清理停止，请检查后重新预览。{exc}")
