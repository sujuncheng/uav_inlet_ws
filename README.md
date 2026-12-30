# FI675 进料口四码定位、降落与锁桨后投放

本工作空间叠加在 `uav_base_ws` 上。实机和仿真都使用 **FI675**，两者的[码贴尺寸和航点](#布置四个码)分别配置。仿真默认起飞后向前 2 m、再向左 2 m。第 3 个航点到达并稳定后，用多帧四码锁定固定进料口。识别节点随后退出，任务依据地图位姿对准位置和航向，低速下降，再交给 PX4 着陆。控制器确认本轮降落、飞控报告在地面且已上锁后才开始等待校位推杆。**默认最少等待 5 秒，随后只发送一次投放命令。**

## 三个启动入口

在 `~/uav_inlet_ws` 下运行。首次使用先[构建工作空间](#在-ubuntu-2004-中开发和测试)并[初始化配置](#初始化本地参数)。

| 用途 | 命令 | 启动内容 |
|---|---|---|
| 仿真 | `bash start_sim.sh` | 隔离的 PX4、Gazebo、控制器、相机和任务。加 `--gui --view both` 看场景与双画面 |
| 单独测试视觉 | `bash start_vision.sh` | 底座相机和 FI675 预览节点。默认只解码，水平台架加 `--level` 可测相对位姿 |
| 实机 | `bash start_physical.sh` | 一次启动底座、雷达定位、控制器、相机、识别、可选舵机和任务。由飞手用遥控器解锁、切入 OFFBOARD |

**实机只需运行 inlet 的入口。** 先退出视觉测试和独立运行的底座。用 `bash start_physical.sh --check` 离线核对配置。正式启动后，等到 `[inlet] 系统就绪，等待遥控器解锁并切入 OFFBOARD`。飞手操作后，控制器进入 `HOVER` 且实时数据满足条件才会发第一个航点。`sim_auto_start` 仅对仿真生效。

## 初始化本地参数

在工作空间根目录运行。初始化只需要 Python 3，不连接设备，也不要求先编译。

```bash
cd ~/uav_inlet_ws
bash init_local_config.sh
bash init_local_config.sh --show
```

第一次运行创建 `config/local/` 并复制下表的 7 份 YAML。重复运行只补缺失文件，已有配置与其他资料原样保留。`--show` 只列出当前选用的路径。此目录由 Git 忽略，部署时单独备份。

| `config/local/` 下的文件 | 缺少时使用的 ROS 包模板 | 用途 |
|---|---|---|
| `mission.yaml` | [inlet_mission](src/inlet_mission/config/mission.yaml) | 视觉、投放开关 `release_enabled`、投放参数与仿真自动启动开关 |
| `board.yaml` | [inlet_vision](src/inlet_vision/config/board.yaml) | FI675 实机码板，码体 50 mm，对侧码心距 170 mm |
| `waypoints.yaml` | [inlet_mission](src/inlet_mission/config/waypoints.yaml) | 实机三点示例，前进 1.5 m，再左移 2 m |
| `sensors.yaml` | [inlet_bringup](src/inlet_bringup/config/sensors.yaml) | 仅指定底座机体档案路径 `vehicle` |
| `simulation.yaml` | [inlet_bringup](src/inlet_bringup/config/simulation.yaml) | 仿真机库和下视相机 |
| `sim/board.yaml` | [inlet_bringup](src/inlet_bringup/config/board.yaml) | FI675 仿真码板，码体 52.5 mm，对侧码心距 165 mm |
| `sim/waypoints.yaml` | [inlet_bringup](src/inlet_bringup/config/waypoints.yaml) | 仿真三点航线，前进 2 m，再左移 2 m |

**优先级为显式路径 → 本地同名文件 → 对应包内模板。** 按文件选择，不混合字段。要恢复某个默认值，可先把对应本地文件改名留存。显式路径错误、本地文件损坏或缺少必填参数时会报错。修改 YAML 后重启相应程序即可。每轮仿真把四份场景与任务配置保存到 `logs/sitl_*/`。启用投放时另存底座的模拟舵机档案 `servo.yaml`。

**同一机体使用同一份底座档案。** 在 `config/local/sensors.yaml` 中只填 `vehicle: config/vehicles/uav_360`（示例）。相对路径从 `UAV_BASE_WS` 解析，默认 `~/uav_base_ws`。相机采集、内外参和舵机参数分别放在该机体的 `camera/` 和 `servo/servo.yaml`。已有本地配置需要按[迁移说明](docs/deployment.md#指定底座机体档案)删除旧字段。

在 `config/local/mission.yaml` 顶层用 **`release_enabled` 一个开关**控制舵机和投放。`false` 时以机体原点对准，不要求舵机档案，确认落地上锁后结束。`true` 时读取底座舵机档案，实机启动串口桥，落地上锁后等待 `release.post_disarm_delay_s` 再发一次命令。两种模式都会飞行。详见[部署与验收](docs/deployment.md#选择是否投放)。

单测视觉时，`bash start_vision.sh --device 0 --size 1280 720` 可临时改变未标定取图分辨率。`--headless --frames 60` 统计 60 帧，`--photo 路径` 可[离线复测照片](docs/deployment.md#单独测试视觉)。该入口不需要飞控、雷达或舵机。

## 源码与资料

| 现场工作 | 包内模板或说明 |
|---|---|
| 仿真航线 | [三个 map 航点](src/inlet_bringup/config/waypoints.yaml) |
| 仿真机库与下视相机 | [位置、高度、朝向和相机](src/inlet_bringup/config/simulation.yaml) · [机柜、导槽和推杆](src/inlet_bringup/worlds/station.world) |
| FI675 仿真码板 | [码板尺寸](src/inlet_bringup/config/board.yaml) · [四张 PNG](src/inlet_bringup/models/inlet_labels/materials/textures) |
| FI675 实机打印与贴码 | [A4 安装图和四张码贴](output/pdf/inlet_markers_A4.pdf) · [单张 SVG / PNG](src/inlet_vision/markers) |
| 实机示例航点与超时 | [waypoints.yaml](src/inlet_mission/config/waypoints.yaml) |
| 实机示例站号与码板尺寸 | [board.yaml](src/inlet_vision/config/board.yaml) |
| 修改推杆等待、投放角度、投放口偏移、视觉速度与容差 | [mission.yaml](src/inlet_mission/config/mission.yaml) |
| 现场待测参数、标定、视场、ROS 话题和实机启动 | [机载部署与验收](docs/deployment.md) |
| 离线实拍验码，不接飞控 | [单张照片检查](docs/deployment.md#用实拍照片验证) · [示例程序](tools/check_photo.py) |
| 运行回归、查看仿真结果和限制 | [验证记录](docs/validation.md) |

**实机默认关闭。** `physical_verified: false` 会在发布任务指令前拒绝实机运行。仿真参考机库图纸。机型、相机、进料口、推杆和舵机仍需实测。请先完成[无桨核验](docs/deployment.md)。`[145, 90, 90]` 只是仿真样例，包括所有通道，可能与实际机构相反。

## 在 Ubuntu 20.04 中开发和测试

在 WSL2 的 Ubuntu 20.04 终端进入 `~/uav_inlet_ws`。编辑、Git、Catkin 编译和测试都在这个目录完成。首次使用先按[部署说明](docs/deployment.md)准备依赖和独立的 `uav_base_ws`。底座需包含 `/uav_ctrl/cmd_pose_ref`。升级时先编译 `uav_base_ws`，再编译本工作空间。仿真还需 PX4、Gazebo Classic 和可用的图形环境。

```bash
cd ~/uav_inlet_ws
git status
bash build.sh
bash tests/run_offline.sh
bash tests/run_reference.sh       # 隔离 ROS，合成飞控状态和位姿
bash tests/run_launchers.sh       # 隔离 ROS，模拟相机和上锁的底座
bash start_sim.sh --gui --view both
```

`--view both` 同时显示下视 RGB 原图和识别叠加图，单看一路可选 `raw` 或 `debug`。加 `--keep-open` 可在任务结束后保留场景，按 Ctrl+C 退出。无窗口运行使用 `bash start_sim.sh --headless`。

Git 保留源码、默认参数、四张码的 SVG 和 PNG、打印 PDF、仿真模型与验收样本。[.gitignore](.gitignore) 忽略本机构建目录、运行日志、缓存和发布压缩包。单独备份底座 `config/vehicles/<机体>/` 的硬件档案和本项目 `config/local/` 的任务参数。部署到 Ubuntu 20.04 机载机时，检出同一版本并在目标机重新构建。

### 等录屏就绪后再起飞

在 `config/local/mission.yaml` 顶层设置 `sim_auto_start`。未初始化时读取[包内模板](src/inlet_mission/config/mission.yaml)，默认值为 `true`，旧文件省略该项也会自动执行。录屏时改为下面的布尔值，保存后重新启动仿真即可，无需重新编译。

```yaml
sim_auto_start: false
```

在第一个 WSL 终端启动场景和两路相机窗口。

```bash
cd ~/uav_inlet_ws
bash start_sim.sh --gui --view both --keep-open
```

看到 `[SITL] 等待启动` 后可以摆好窗口并开始录屏。等待时飞控已连接，飞机落地锁桨，仿真时钟和下视图像继续运行。控制器和航点任务会等到触发后才启动，等待时间不计入航点启动超时或 180 秒任务上限。

在同一 WSL 发行版的第二个终端执行一次下面的命令。

```bash
cd ~/uav_inlet_ws
bash start_sim.sh --start
```

脚本通过 `nsenter` 进入本工作空间当前仿真的私有网络，执行 `rosservice call /inlet_sim/start`（`std_srvs/Trigger`，无参数）。无需 `sudo`、修改 `.bashrc` 或启动另一个 ROS Master。普通终端的 ROS 网络与仿真隔离，请从第二个终端使用 `--start`。收到 `success: True` 表示本轮启动请求已受理，实际飞行进度看第一个终端。

一次仿真只接受一次启动信号。如果暂停了 Gazebo，先恢复仿真并等飞控状态刷新后再调用。启动前可在第一个终端按 Ctrl+C 取消。`--keep-open` 会保留任务结束后的画面，录好后按 Ctrl+C 关闭。改回 `true` 即恢复自动启动。此设置只用于 `start_sim.sh`，不影响实机启动条件。

### 仿真航线与高台

起飞点在地面原点，机头沿地图 +X，左方为 +Y。三个航点都是绝对坐标，单位为米。

| 航点 | X | Y | Z | 到点后 |
|---|---:|---:|---:|---|
| 1 | 0 | 0 | 1.10 | 沿 +X 前进 |
| 2 | 2 | 0 | 1.10 | 沿 +Y 左移 |
| 3 | 2 | 2 | 1.10 | 稳定后进入视觉对准 |

`config/local/simulation.yaml` 中的 `station.center_m` 是台面孔心，默认 `[2.0, 2.0, 0.400]`。改水平位置时同步调整 `config/local/sim/waypoints.yaml` 里的末点。当前航点 Z 取台面 Z 加 0.70 m，为末点视觉对准留出距离。地图原点与 Gazebo 世界原点可能存在起落架高度和估计偏差，实际对准高度由图像测量。

机柜按 `675-675-400.STEP` 简化为一个 675 × 675 × 400 mm 碰撞箱，底面在地面，顶面承重。顶部显示 Ø80 mm 进料口、四条 200 × 5 mm 导槽和四根 250 × 18 × 10 mm 推杆。推杆保持图纸中的装配位置。前后推杆中心距孔心 201.775 mm，左右推杆中心距孔心 252.782 mm，杆底高出台面 25.457 mm。孔口、导槽、推杆只参与渲染。平台偏航由 `station.yaw_deg` 设置，机头在视觉阶段转向 U，背向原图中的检修门。没有模拟推杆运动、卡滞或到位反馈。

[起飞位置](docs/images/takeoff.png) · [视觉下降](docs/images/gazebo.png) · [停稳在台面](docs/images/landed.png) · [下视四码识别图](docs/images/low_debug.png)

### Gazebo 下视相机与二维码材质

仿真采用 PX4 的 `iris_downward_depth_camera` 和 Gazebo Classic OpenNI 插件。下视 RGB 为 1600 × 1200、焦距约 1000 px，帧率由 `camera.fps` 设置。FI675 的黑白码体边长 52.5 mm，含白边 72.5 mm，码心沿十字各距孔心 82.5 mm。贴图高出台面 1 mm 以避开孔口和导槽图形，不影响碰撞高度。

[场景生成器](scripts/scene.py)每次从仿真包复制独立纹理、生成 world 和相机模型，并按[本地配置规则](#初始化本地参数)读取 `mission.yaml`。仿真在本轮副本中使用仿真码板的站号，并设置 `physical_verified: false`。视觉对准、降落、锁桨等待和投放参数与实机共用。直接从工作空间根目录运行，无需试贴副本或额外的贴图路径。

| Gazebo 场景 | 下视 RGB | 识别叠加图 |
|---|---|---|
| [![场景](docs/images/gazebo.png)](docs/images/gazebo.png) | [![下视相机](docs/images/low_raw.png)](docs/images/low_raw.png) | [![四码定位](docs/images/low_debug.png)](docs/images/low_debug.png) |

[查看 Gazebo 与双路 rqt 的完整截图](docs/images/gazebo-rqt.png)。飞行画面的青色十字表示相机主点，橙色圆圈表示进料口。右上角 `du/dv` 是像素差，底栏是 map 坐标、U 方向和角点重投影误差。相机前置 108 mm，因此实际投放口已对准时两个标记仍可能相隔数十像素。`ROUTE` 阶段的定位只供监看，任务在最后一个航点稳定后才允许视觉接管。

- 图像与内参来自 `/gazebo` 发布的 `/iris/camera/rgb/image_raw` 和 `/iris/camera/rgb/camera_info`。识别结果为 `/inlet/observation`、`/inlet/debug_image`。进入 `TRACK` 后识别节点正常退出，标注画面停止刷新。要录制下降过程请选 `--view raw` 或 `--view both`。Gazebo 的模型状态只供独立的仿真记录和验收使用。
- 默认飞控配置为 `iris_vision`，带仿真视觉里程计。需要对比 GPS 时运行 `INLET_SIM_MODEL=iris bash start_sim.sh`。两者都使用下视相机机型。用 `INLET_SIM_FAULT=edge bash start_sim.sh` 验证末点视场边缘的粗对准。在本轮快照里平台沿 X 负方向移 30 cm，全部四码仍贴在台面。`bash start_sim.sh --visible ULR` 可验证只贴三码不能启动下降。只看场景用 `bash start_sim.sh --gui`，同样会执行模拟任务。
- 默认不显示窗口，仍需要可渲染的 X/GLX 显示。仿真只在任务启动后于独立的回环网络与进程命名空间中请求解锁，实机话题和物理串口不会接入。需要查看图像时使用同轮启动参数，外部终端直接连接同一端口无法进入私有 ROS 图。
- 成功会输出 `[SITL] PASS`。Linux 的 `logs/sitl_*/` 保留本轮原图、标注、内参、模型、遥测和 `result.json`。整套回归与结果见[验证记录](docs/validation.md)。
- `python3 tools/clean_sim_logs.py --keep 10` 只预览本项目的旧仿真目录。确认需要清理时再加 `--apply` 并按提示确认。

## 布置四个码

四张码的内容统一为 `FI675-U`、`FI675-D`、`FI675-L`、`FI675-R`。相同的二维码图案可以按不同尺寸印刷或渲染。定位时必须使用对应的物理尺寸。

| 用途 | 黑白码体边长 | 含白边边长 | 孔心至码心 | 对侧码心距 | 末点示例 (X, Y, Z)，单位 m |
|---|---:|---:|---:|---:|---|
| [实机打印件](output/pdf/inlet_markers_A4.pdf) | 50 mm | 约 69.05 mm | 85 mm | 170 mm | (1.5, 2, 1.0) |
| [Gazebo 贴图](src/inlet_bringup/config/board.yaml) | 52.5 mm | 72.5 mm | 82.5 mm | 165 mm | (2, 2, 1.1) |

**实机俯视贴法**见下图。检修门在下方 D 侧，期望机头朝 U，背向检修门。四张码共面，各自的上边都朝 U。

```text
                     FI675-U
                        │
                      85 mm
                        │
    FI675-L ── 85 mm ── 口 ── 85 mm ── FI675-R
                        │
                      85 mm
                        │
                     FI675-D
                     检修门侧
```

- 第 1 页为安装示意。第 2–5 页用 A4 原尺寸 100% 打印，关闭自动缩放。量取页脚的 50 mm 校核线，沿裁切线保留完整白边。
- 单码为 QR Version 1-H，21 × 21 模块。每边留 4 个模块白边，约 9.52 mm。实机整板包络约 239.05 × 239.05 mm，两轴中间净宽约 100.95 mm。核对开口和推杆行程。
- 实物尺寸改变时，按实测值更新 `config/local/board.yaml`。码体边长不含白边，两个半间距分别是上下、左右码心距的一半。仿真单独读取 `config/local/sim/board.yaml`。

## 运行顺序和保护

1. **航点。** 使用底座 `uav_client.validate_mission` 读取原格式，按 `cmd_pose` 时间戳核对受理和到点，约 10 Hz 续约。航点可以指定 `[x,y,z,yaw_deg]`。省略偏航时保留底座约定。视觉节点可提前用于监看，但末点前的观测不能用于对准。
2. **看全码板后锁定一次。** 末点受理、到点且悬停稳定后，若只能识别两码或三码，任务用至少两帧一致的测量结果进入 `COARSE`，按相机视场中心水平调整，默认上限 0.06 m/s。此阶段不发下降和偏航指令。看到完整四码就停止粗调。只有实际同帧识别的 UDLR 可参与锁定。至少 5 帧互相一致且跨度达到 0.65 秒时，对码板中心求平均，对 U 方向取圆周平均。日志 `LOCK map=(x, y, z) U=... frames=...` 对应本轮唯一的锁定点。每次切换控制接口时，任务先调用 `hover`，确认自己发起的暂停后调用 `resume`。直接看到四码时跳过粗调。
3. **定高对准。** 进入 `TRACK` 后识别节点退出。任务通过 `/uav_ctrl/cmd_pose_ref` 以约 20 Hz 发送地图位置参考，底座进入 `POSE_REF`。保持交接时的地图高度，同步平移和转向。默认水平误差 ≤8 cm、偏航误差 ≤5°、三维速度 ≤0.12 m/s，至少 5 条独立位姿且稳定 0.35 秒后下降。
4. **保持 XY 并降低 Z。** Z 参考下降限速 0.14 m/s，首次下降后不再指定偏航角。水平误差超过 11 cm 时暂停降高，回到 8 cm 内重新稳定后恢复。目标高度为锁定码面上方 0.62 m，实测高度进入交接范围、水平误差 ≤7 cm 且低速稳定后请求 `/uav_ctrl/land`。PX4 完成最后一段，任务不强制锁桨。
5. **确认着地。** 检查降落请求成功、底座 `LANDED`、连接正常、`armed=false`、`ON_GROUND` 和落地位置合理。`release_enabled: false` 时至此完成。启用投放时才进入推杆等待。修改 `release.post_disarm_delay_s` 来匹配实测推杆最长耗时并留余量。计时结束再等一轮控制器、飞控、着陆和位置状态更新，实际间隔可能更长。推杆由外部平台控制，这里只计时，不发送推杆命令。
6. **确认。** 通过 `/uav_servo/command` 发送正整数命令 ID 和全部 3 或 6 路角度。只接受匹配的 `/uav_servo/ack`。超时后结果未知，不重发、不自动回中。回执仅确认固件已写入，无法证明推杆对齐、舵机到位或物料已落下。

**锁定后不再用视觉复核。** 0.35 秒图像时效与 3 秒丢码超时只在锁定前生效。导航暂时过期或超出引导范围时进入 `HOLD`。定位中断或位姿跳变会中止引导。四码锁定和锁定后请求降落各有独立的 40 秒期限。超时不会绕过交接检查。固定平台和稳定的地图坐标是前提，锁定后不再纠正地图慢漂或平台移动。详见[固定目标与导航下降](docs/deployment.md#固定目标与导航下降)。

每轮实机任务结束后，启动器会请求底座核实上锁状态，按顺序关闭本轮进程。飞控仍解锁或状态无法确认时，底座会保留控制器和通信。请核实状态，按提示在同一终端再次按 Ctrl+C。下一轮重新运行 `bash start_physical.sh`。

定位与权限正常时底座根据看门狗恢复保持，飞手须检查实际状态。已受理航点超时沿用底座示例的应急降落逻辑，该分支永不投放。人工接管、连接中断、普通 `DISARMED`、重新解锁、异常反弹、超出推杆收拢范围均不会触发新的投放。

## 与基础模板的关系

- 依赖 `uav_base_ws` 的 `uav_client`、`uav_ctrl`、`uav_cam`、`uav_servo` 和仿真启动组。控制器需支持连续地图位置参考 `cmd_pose_ref`。旧版底座缺少此订阅时，任务预检会拒绝启动。
- 模板的 `run_waypoints_and_land` 在最后一个点后直接请求降落。因此这里保留公开校验函数和相同的航点回执、心跳及超时约定，由同一个任务节点管理从首个航点到舵机回执的全程。全图只运行一个飞行任务发布者，不同时启动 `uav_demo`。
- [inlet_vision](src/inlet_vision) 负责标记检测与观测发布。[inlet_mission](src/inlet_mission) 负责任务和投放联锁。[inlet_bringup](src/inlet_bringup) 负责相机、串口、仿真和接入底座。控制指令仅交给 `uav_ctrl`，感知代码不直接控制飞行或舵机。
