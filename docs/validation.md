# 验证记录与复跑

2026-12-24 在 WSL Ubuntu 20.04、Python 3.8.10、ROS Noetic、MAVROS 1.20.1、Gazebo Classic 11.15.1 和 PX4 源码 `8e658a6e2d` 上完成软件验证。基座为 `uav_base_ws` 的 `cbce1502`。**没有连接真实飞控、相机、推杆、串口设备或负载。以下数值是仿真样本，不能作为实机精度承诺。**

## 怎样复跑

在 Ubuntu 20.04 的 Git 工作目录里直接运行以下命令。依赖见[机载部署与验收](deployment.md)。完整飞控回归每次启动全新的隔离环境，约需数分钟。Linux 工程目录和 PX4 目录不要放在 `/tmp` 下，仿真会在自己的挂载命名空间里使用独立的 `/tmp`。

```bash
cd ~/uav_inlet_ws
bash build.sh install
bash tests/run_offline.sh
python3 tools/check_view.py --sim
python3 tools/check_photo.py --sim --output tmp/preview.png
python3 tests/check_print.py     # 另需 poppler-utils，读取打印 PDF
bash tests/run_serial.sh         # 另需 ros-noetic-rosserial-python、python3-serial
bash tests/run_sitl_suite.sh
```

本机将可选的制码、印刷检查和虚拟串口测试依赖保存在 `~/.cache/uav_inlet_ws/test-deps/`，清空工作空间的 `tmp/` 不影响这些检查。飞行程序不读取此缓存。换机部署请按文档安装正式依赖。若在已有 Python 串口库与 Poppler 运行库的 Focal 测试机上没有管理员权限，也可按以下方式从已配置的 apt 源解包测试依赖。

```bash
mkdir -p "$HOME/.cache/uav_inlet_ws/test-deps/debs"
(
  cd "$HOME/.cache/uav_inlet_ws/test-deps/debs"
  apt-get download ros-noetic-rosserial-msgs ros-noetic-rosserial-python poppler-utils
  for file in ./*.deb; do dpkg-deb -x "$file" ..; done
  touch ../opt/ros/noetic/.catkin
)
```

只做一次飞控仿真时执行 `bash start_sim.sh`。日志目录由首行给出。结果文件含 3 个已发送航点、首次视觉接管时已到达的航点数、首次速度指令时已到达的航点数、控制器与飞控状态、投放次数和测量值。可用 `python3 tests/check_sitl.py 路径/result.json` 单独复核。测试以仓库随附的仿真航点、角度、零出口偏移和 U 方向为基准，实机配置请另存到 `config/local/`。

## 视觉、流程与串口

| 项目 | 结果 |
|---|---|
| 构建与加载 | Catkin 编译和安装通过，安装目录包含独立的 FI675 码板、PNG、场景和航线 |
| 35 项离线测试 | 全部通过。包含自动与手动启动配置、机柜碰撞体尺寸、顶面标高、推杆位置、三点航线、视场和独立的仿真任务配置。OpenCV 4.13.0 + NumPy 1.24.4 |
| FI01 码贴一致性 | 150 dpi 渲染 A4 第 2–5 页，独立解出 FI01-U、D、L、R。每张码体边长约 125.984 mm，PNG 与 PDF 的 29 × 29 个模块中心一致。打印机缩放仍需用 50 mm 线检查 |
| FI675 码贴一致性 | 用仿真码板配置重新生成四张 PNG，均与材质目录中的文件逐字节相同。码体 52.5 mm，含白边 72.5 mm，码心距离孔心 82.5 mm |
| 视场 | 水平机体，前置 108 mm、下移 10 mm 的镜头。末点距码面 0.699 m、水平偏移 0.15 m、偏航 12°，交接阶段距码面 0.62 m、水平偏移 0.055 m。各检查 16 个偏移方向，四码均可完整入画。最短码边分别为 76.2 和 86.1 px，白边外最小余量分别为 45.5 和 137.6 px |
| 离线单帧 | 末点水平静态投影。四码均解出，估计中心前 −0.3 mm、左 −0.1 mm、下 699.5 mm、偏航 12.01°。这项检查只验证图像几何 |
| 观测异常 | 覆盖各单码遮挡、倾斜、角点乱序、镜头畸变、重复和错误站号、几何不符、旧帧、时间跳变及位姿插值 |
| 任务异常 | 覆盖失去控制权、过期回执、未到末点、航点超时、不稳定、着陆服务无回执、异常高度和反弹、状态断流、重新解锁、再次离地和舵机断连 |
| 推杆等待 | 模拟时钟验证 5.0 s 和 1.2 s 两种配置。确认延时后若缺少新飞控或位置状态会继续等待，超出新鲜度限制则失败 |
| 舵机协议 | 在私有回环网络中使用模板 `uav_servo/servo.launch` 和 rosserial 0.9.2，通过虚拟串口核验 3 路及 6 路消息、空布局、命令 ID、无关回执和匹配回执。测试机用临时依赖目录，未改系统安装 |
| 静态检查 | Bash 语法、ShellCheck、ROS XML、SDF、SVG 和 Python 语法均通过 |

## 录制前手动启动

复跑步骤见[等录屏就绪后再起飞](../README.md#等录屏就绪后再起飞)。常规回归脚本使用默认的 `sim_auto_start: true`。保留 `false` 运行整套回归时，每个新场景都需要独立的启动信号，控制台输出会保存在 `logs/suite_*/`。

本次单独使用平台偏航 20°、相机 20 Hz 的配置验证启动开关。下方原有飞控闭环数据保留了采样时的 12° 和 10 Hz。

| 工况 | 观察结果 |
|---|---|
| 默认值 `true` | 自动执行三个航点、视觉对准、降落和锁桨后延时投放。自动模式没有启动服务 |
| 手动等待超过 180 秒 | Gazebo 和双路图像正常运行。触发前 3,840 帧记录持续至仿真时间 192.468 s，机体在地面原点。飞控连接且未解锁，未启动任务或发送速度指令 |
| 首次调用 | 第二个终端的 `bash start_sim.sh --start` 调用 `/inlet_sim/start`，返回 `success: True`。仿真时间 197.400 s 发出第一个航点。最终水平误差 24.1 mm，航向误差约 −0.04°，锁桨后等待 6.006 s，模拟投放一次 |
| 暂停、退出和重复调用 | 暂停物理仿真导致飞控状态过期时，服务拒绝请求。恢复并收到新状态后可启动。等待中按 Ctrl+C 取消不会启动任务。触发后、自动模式及退出后再次调用均未发出新任务 |
| 录屏窗口 | `--gui --view both --keep-open` 下，Gazebo 和两个图像窗口一起启动，任务结束后场景保留至 Ctrl+C |

手动模式先启动传感器和模拟站。服务收到启动请求后才加载和自动模式相同的[仿真控制器](../src/inlet_bringup/launch/sitl_controller.launch)。控制器进程的输出在该轮 `control.log`，任务进度在 `mission.log`。

## 飞控闭环

使用模板 `uav_sim`、`uav_ctrl`、MAVROS 和 PX4 SITL。[仿真航线](../src/inlet_bringup/config/waypoints.yaml)沿初始机头 +X 前进 2 m，再向左 +Y 飞行 2 m。[世界](../src/inlet_bringup/worlds/station.world)的地面 Z 为 0，机柜碰撞体为 675 × 675 × 400 mm。孔心在 (2, 2, 0.400) m，四码平面高 1 mm，U 朝向 12°。顶面有进料口、导槽、支架和四根静态推杆。只有机柜和地面承重，计时等待期间没有推杆动力学或到位反馈。

### 真实渲染路径

1. [场景生成器](../scripts/scene.py) 读取 PX4 的 `iris_downward_depth_camera` 和 `depth_camera` 模型。保留原机身、相机网格、关节与 10 Hz 下视传感器。镜头前置 108 mm、下移 10 mm，安装俯角 90°。本轮模型副本设为 1600 × 1200、焦距 1000 px，插件的附加节流关闭以同步 RGB 和 CameraInfo。原版 PX4 源文件保持不变。
2. 每轮独立生成 `models/inlet_labels/model.sdf`。四张码以实际米制大小放在四个具有 UV 坐标的网格上。OGRE 材质的纹理来自 `models/inlet_labels/materials/textures/{U,D,L,R}.png`，与[FI675 纹理](../src/inlet_bringup/models/inlet_labels/materials/textures)逐字节一致。遮挡一码或两码时直接省去相应网格。
3. `/gazebo` 独立发布 `/iris/camera/rgb/image_raw` 与 `/iris/camera/rgb/camera_info`。从图像、标定、观测和调试图中提取相同时间戳的样本。[启动检查](../scripts/check_camera.py)与[回归检查](../tests/check_sitl.py)核对发布者、画幅、K、有效观测与实际扫码结果。
4. 仿真站只用 `/gazebo/model_states` 统计位置和误差，不能向飞行任务提供目标或图像。离线投影工具仅供单元测试与台架示例使用。仿真不接入物理串口。

[Gazebo 界面](images/gazebo.png) · [Gazebo 和双路 rqt 窗口](images/gazebo-rqt.png) · [下视原图](images/low_raw.png) · [同帧叠加图](images/low_debug.png) · [观测记录](images/low.json) · [下降丢码原图](images/loss_raw.png)

[仿真图像样本](images/low.json)来自四码工况。两张低空图使用同一时间戳，仿真时间 34.660 s，四码掩码为 15，重投影 RMS 约 0.43 px。图中的 `du/dv` 是像素差，不能直接作为投放口的水平误差。Gazebo 和双路 rqt 截图来自另一次相同配置的隔离 Xvfb 图形运行，补充了[起飞点](images/takeoff.png)与[停稳位置](images/landed.png)。

### 任务判据

默认路线为 (0,0) → (2,0) → (2,2)，三个航点 Z 均为 1.10 m。台面高 0.40 m，标称进场高度为 0.70 m。实际的起落架高度和定位估计会使首帧高度略有不同。正常工况由独立的模拟站确认以下条件。

- 3 个目标与配置一致，收到 3 个不同的到点回执后才进入视觉阶段和速度控制，确实发生视觉下降。
- 服务交接时的最后一轮视觉误差 ≤30 mm。飞控完成降落后，模拟站看到 `LANDED`、`armed=false` 和 `ON_GROUND`，至少经过设定等待才收到一次符合协议的命令。独立接收端的计时判据容许 50 ms 的跨进程回调差。任务计时使用单调时钟，不扣减等待值。
- 投放时 Gazebo 机体原点高出台面 20 至 100 mm，到进料口中心的水平距离小于 80 mm，偏航误差小于 8°。这是本仿真自定的回归判据，实际允许偏差由推杆和机构决定。仿真默认投放口水平偏移为零。

### 正常工况

下面三次均在 WSL2 原生目录运行，图像来自 Gazebo 传感器。交接误差来自最后一次请求 LAND 时的视觉估计，停稳误差来自投放时 Gazebo 的真实位置。等待从模拟站同时确认落地和上锁起计。

| 工况 | 同步帧 | 有效视觉阶段帧 | 交接误差 | 停稳误差 | 偏航误差 | 等待 |
|---|---:|---:|---:|---:|---:|---:|
| 四码，`iris_vision` | 466 | 42 | 15 mm | 38.7 mm | -0.03° | 6.009 s |
| 缺下方码，`iris_vision` | 470 | 44 | 17 mm | 41.8 mm | -0.01° | 5.987 s |
| 四码，`iris` GPS | 749 | 335 | 19 mm | 38.7 mm | +0.00° | 5.987 s |

三次复测均只发送一条投放命令，且收到与命令 ID 一致的回执。可下载复核[四码数据](results/four.json)、[遮挡一码数据](results/three.json)与 [GPS 数据](results/gps.json)。默认计时下限为 5 秒，等待下一轮遥测使实测间隔约为 6 秒。

`iris_vision` 使用 PX4 的仿真视觉里程计，`iris` 用于对比 GPS 漂移。本轮 GPS 从进入 VISUAL 到请求降落用了约 33.5 s。另三次同配置的 GPS 复测均完成任务，停稳水平误差分别为 32.9、33.4 和 30.3 mm。早期试验用过 Z 为 1.20 至 1.40 m 的航点，GPS 对照中曾出现低空位置漂移、无法稳定交接而退出。最终选择 Z 为 1.10 m，仿真镜头的焦距为 1000 px，便于在较低的进场高度保留四码视场。对准门槛、飞行控制和投放条件保持不变。

飞控交接后的惯性、定位漂移与接触反弹都会影响停稳位置。这些结果只用于复核场景，实际推杆行程与防卡滞能力仍须现场验证。

### 故障注入

| 工况 | 本轮实际结果 |
|---|---|
| 仅 U、D 两码 | 全部到点后等待，连续无有效观测约 3 s 退出。没有速度接管、降落请求和投放 |
| 开始下降后移除全部码 | 调用 Gazebo 服务移除视觉贴图。第一次下降指令时间为 34.516 s，34.616 s 发出零速度，此后保持零指令至退出。没有请求降落和投放。零指令不代表机体瞬时静止 |
| 舵机不发回执 | 落地上锁并等待后发一条命令。约 1.5 s 后报告结果未知，无重试、无成功状态 |

单独复现以下故障时，任务本身应返回 1。回归脚本另行读取日志和遥测，核对预期原因与结果，防止把任意启动失败当成保护成功。

```bash
bash start_sim.sh --visible UD
INLET_SIM_FAULT=lost bash start_sim.sh
INLET_SIM_FAULT=no_ack bash start_sim.sh
```

`logs/sitl_*/camera.json` 记录相机与内参，`acquired_*`、`descending_*` 和 `low_*` 分别保留接管、下降与低空的同帧图像。`mission.log` 记录阶段和误差，`tracking.csv` 记录观测、飞控位置及仿真位姿，`velocity.csv` 记录时间戳与速度指令，`platform.log` 记录平台日志。模拟站只在收到舵机命令时写入 `result.json`。需要保留 PX4 飞行日志时可在启动前设置 `INLET_KEEP_ULOG=1`。

## 打包和校验

直接从 Git 部署时可跳过此步。需要离线部署时，先用 `git status` 核对改动，提交要发布的文件，再在仓库根目录执行以下命令。打包工具用 `git archive` 导出当前提交（`HEAD`），不包含暂存区或工作区中尚未提交的修改。源码包与校验文件都保存在 `output/`。

```bash
python3 tools/make_archive.py
(cd output && sha256sum -c uav_inlet_ws.tar.gz.sha256)
```

源码包保留工作空间、安装说明、码图和测试。编译产物、测试日志、虚拟环境、Git 历史和 `config/local/` 不随包分发。单独备份机载配置。
