# FI675 进料口四码定位、降落与锁桨后投放

本工作空间叠加在 `uav_base_ws` 上。实机和仿真共用 [FI675 四角码板布局](#布置四个码)。末点稳定后，任务用多帧四码锁定孔心和平台朝向，关闭识别节点，按地图位姿对准并下降。默认交给 PX4 AUTO.LAND，旧飞控可选择保持 OFFBOARD 到触地。两条路径都要求确认本轮已落地、已上锁，才允许进入推杆等待。**默认最少等待 5 秒，随后只发送一次投放命令。**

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
| `mission.yaml` | [inlet_mission](src/inlet_mission/config/mission.yaml) | 视觉、降落模式 `autoland`、投放开关 `release_enabled`、推杆等待与仿真自动启动 |
| `board.yaml` | [inlet_vision](src/inlet_vision/config/board.yaml) | 实机四角码板，码体 126 mm，含白边 174 mm |
| `waypoints.yaml` | [inlet_mission](src/inlet_mission/config/waypoints.yaml) | 实机示例，孔心 (1.5, 2)，按前置 90 mm 相机调整取景点 |
| `sensors.yaml` | [inlet_bringup](src/inlet_bringup/config/sensors.yaml) | 仅指定底座机体档案路径 `vehicle` |
| `simulation.yaml` | [inlet_bringup](src/inlet_bringup/config/simulation.yaml) | 仿真机库和下视相机 |
| `sim/board.yaml` | [inlet_bringup](src/inlet_bringup/config/board.yaml) | 与实机相同的四角布局，按仿真独立读取 |
| `sim/waypoints.yaml` | [inlet_bringup](src/inlet_bringup/config/waypoints.yaml) | 仿真三点航线，孔心 (2, 2)，相机前置 108 mm |

**优先级为显式路径 → 本地同名文件 → 对应包内模板。** 按文件选择，不混合字段。要恢复某个默认值，可先把对应本地文件改名留存。显式路径错误、本地文件损坏或缺少必填参数时会报错。修改 YAML 后重启相应程序即可。每轮仿真把四份场景与任务配置保存到 `logs/sitl_*/`。启用投放时另存底座的模拟舵机档案 `servo.yaml`。

**从小码版升级**时，先备份 `config/local`。旧十字布局的 `board.yaml`、`sim/board.yaml` 需要换成上表的四角模板，移除台面旧码并按新图重新贴。同步核对 `simulation.yaml` 和两套航点，实机按实际台面地图高度和机体安装偏移设置。初始化脚本不会覆盖旧文件。旧任务配置省略 `autoland` 时默认使用 AUTO.LAND。

**同一机体使用同一份底座档案。** 在 `config/local/sensors.yaml` 中只填 `vehicle: config/vehicles/uav_360`（示例）。相对路径从 `UAV_BASE_WS` 解析，默认 `~/uav_base_ws`。相机采集、内外参和舵机参数分别放在该机体的 `camera/` 和 `servo/servo.yaml`。已有本地配置需要按[迁移说明](docs/deployment.md#指定底座机体档案)删除旧字段。

在 `config/local/mission.yaml` 顶层用 **`release_enabled` 一个开关**控制舵机和投放。`false` 时以机体原点对准，不要求舵机档案，确认落地上锁后结束。`true` 时读取底座舵机档案，实机启动串口桥，落地上锁后等待 `release.post_disarm_delay_s` 再发一次命令。两种模式都会飞行。详见[部署与验收](docs/deployment.md#选择是否投放)。

在同一文件顶层选择[降落方式](docs/deployment.md#选择降落方式)。保留 `autoland: true` 沿用 AUTO.LAND。旧飞控可设 `autoland: false`，并显式填写 `disarm_height_m: 0.21`。这表示飞控参考点离码面不超过 21 cm，且飞控已报告触地等条件全部满足后，才请求正常上锁。它与 `release_enabled` 独立。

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
| 1 | 0 | 0 | 1.90 | 沿 +X 前进 |
| 2 | 2 | 0 | 1.90 | 向左移并补偿相机前置量 |
| 3 | 1.892 | 2 | 1.90 | 镜头在孔心上方，稳定后进入视觉对准 |

`config/local/simulation.yaml` 中的 `station.center_m` 是台面孔心，默认 `[2.0, 2.0, 0.400]`。末点让飞控参考点比台面高约 1.50 m，给四角留出取景空间。相机前置 0.108 m，末点机头沿 +X，因此机体 X 取 2 − 0.108。**仅取景点后移**，下降时仍对准锁定孔心。改平台位置时同步调整 `config/local/sim/waypoints.yaml`。地图与 Gazebo 世界的原点可能有高度偏差。

机柜按 `675-675-400.STEP` 简化为一个 675 × 675 × 400 mm 碰撞箱，底面在地面，顶面承重。顶部显示 Ø80 mm 进料口、四条 200 × 5 mm 导槽和四根 250 × 18 × 10 mm 推杆。推杆保持图纸中的装配位置。前后推杆中心距孔心 201.775 mm，左右推杆中心距孔心 252.782 mm，杆底高出台面 25.457 mm。孔口、导槽、推杆只参与渲染。平台偏航由 `station.yaw_deg` 设置，机头在视觉阶段转向平台 +X，背向原图中的检修门。没有模拟推杆运动、卡滞或到位反馈。

### Gazebo 下视相机与二维码材质

仿真采用 PX4 的 `iris_downward_depth_camera` 和 Gazebo Classic OpenNI 插件。下视 RGB 默认 1920 × 1080，焦距约 1182.4 px，20 Hz。四张 174 mm 方形纹理按码心坐标铺在四角，贴图高出台面 1 mm 以避免闪烁，不影响碰撞高度。

[场景生成器](scripts/scene.py)每次从仿真包复制独立纹理、生成 world 和相机模型，并按[本地配置规则](#初始化本地参数)读取 `mission.yaml`。仿真在本轮副本中使用仿真码板的站号，并设置 `physical_verified: false`。视觉对准、降落、锁桨等待和投放参数与实机共用。直接从工作空间根目录运行，无需试贴副本或额外的贴图路径。

| 末点下视 RGB | 四码锁定前的识别画面 | 锁定后低空画面 |
|---|---|---|
| [![末点](docs/images/corners-raw.png)](docs/images/corners-raw.png) | [![识别](docs/images/corners-debug.png)](docs/images/corners-debug.png) | [![下降](docs/images/corners-low.png)](docs/images/corners-low.png) |

青色十字表示相机主点，橙色圆圈表示进料口。`du/dv` 为像素差，底栏显示 map 坐标、平台航向和角点重投影误差。`ROUTE` 阶段的观测只供监看。锁定后即使四角移出视场也可以继续按地图下降。

- 图像与内参来自 `/gazebo` 发布的 `/iris/camera/rgb/image_raw` 和 `/iris/camera/rgb/camera_info`。识别结果为 `/inlet/observation`、`/inlet/debug_image`。进入 `TRACK` 后识别节点正常退出，标注画面停止刷新。要录制下降过程请选 `--view raw` 或 `--view both`。Gazebo 的模型状态只供独立的仿真记录和验收使用。
- 飞控默认为带视觉里程计的 `iris_vision`，对比 GPS 可用 `INLET_SIM_MODEL=iris bash start_sim.sh`。`INLET_SIM_FAULT=edge bash start_sim.sh` 在本轮快照里将平台沿 −X 平移 30 cm、焦距增至 1.17 倍，验证部分可见时的粗调。`bash start_sim.sh --visible ULR` 验证只贴三码无法锁定。`bash start_sim.sh --gui` 显示场景并执行仿真任务。
- 默认不显示窗口，仍需要可渲染的 X/GLX 显示。仿真只在任务启动后于独立的回环网络与进程命名空间中请求解锁，实机话题和物理串口不会接入。需要查看图像时使用同轮启动参数，外部终端直接连接同一端口无法进入私有 ROS 图。
- 成功会输出 `[SITL] PASS`。Linux 的 `logs/sitl_*/` 保留本轮原图、标注、内参、模型、遥测和 `result.json`。整套回归与结果见[验证记录](docs/validation.md)。
- `python3 tools/clean_sim_logs.py --keep 10` 只预览本项目的旧仿真目录。确认需要清理时再加 `--apply` 并按提示确认。

## 布置四个码

[实机 A4 安装图和四张码贴](output/pdf/inlet_markers_A4.pdf) 与 Gazebo 使用同一方案。每个约 200 × 200 mm 的角落放一张 **174 × 174 mm** 码贴，黑白码体 126 mm，四边各留 24 mm 白边。码体为 QR Version 1-H，21 × 21 模块，每模块 6 mm。

俯视时检修门在下，机头背向检修门。**四张码的上边都朝平台正前方**。字母用于区分码贴，机头对准前排 U、R 的中点方向。

```text
                      机头 +X
                         ↑
              FI675-U         FI675-R
                前左             前右

      +Y ←              孔心

              FI675-L         FI675-D
                后左             后右
                      检修门侧
```

- 从孔心沿前后、左右各量 230 mm 得到四个码心。前后排间距和左右列间距都是 460 mm，整板外包络 634 × 634 mm。按图纸，码贴到推杆端部投影最少留 18 mm。实贴前核对台面、推杆行程与起落架。
- 第 1 页为安装示意。第 2–5 页用 A4 纸按 100% 打印，关闭自动缩放。量取页脚 50 mm 校核线和码体边长，沿裁切线保留完整白边。请移除旧码，避免重复 ID。
- 在 `config/local/board.yaml` 设置 `symbol_size_m`（不含白边）与 `centers_m`（逐码填写相对孔心的 `[前, 左]`，单位 m）。仿真独立读取 `config/local/sim/board.yaml`。

## 运行顺序和保护

1. **航点。** 使用底座 `uav_client.validate_mission` 读取原格式，按 `cmd_pose` 时间戳核对受理和到点，约 10 Hz 续约。航点可以指定 `[x,y,z,yaw_deg]`。省略偏航时保留底座约定。视觉节点可提前用于监看，但末点前的观测不能用于对准。
2. **看全码板后锁定一次。** 末点受理、到点且悬停稳定后，若只能识别两码或三码，任务用至少两帧一致的测量结果进入 `COARSE`，按相机视场中心水平调整，默认上限 0.06 m/s。此阶段不发下降和偏航指令。看到完整四码就停止粗调。只有实际同帧识别的 UDLR 可参与锁定。至少 5 帧互相一致且跨度达到 0.65 秒时，对码板中心求平均，对平台前向取圆周平均。日志 `LOCK map=(x, y, z) heading=... frames=...` 对应本轮唯一的锁定点。每次切换控制接口时，任务先调用 `hover`，确认自己发起的暂停后调用 `resume`。直接看到四码时跳过粗调。
3. **定高对准。** 进入 `TRACK` 后识别节点退出。任务通过 `/uav_ctrl/cmd_pose_ref` 以约 20 Hz 发送地图位置参考，底座进入 `POSE_REF`。保持交接时的地图高度，同步平移和转向。默认水平误差 ≤8 cm、偏航误差 ≤5°、三维速度 ≤0.12 m/s，至少 5 条独立位姿且稳定 0.35 秒后下降。
4. **保持 XY 并降低 Z。** Z 参考下降限速 0.14 m/s，首次下降后不再指定航向。水平误差超过 11 cm 时暂停降高，回到 8 cm 内重新稳定后恢复。引导至码面上方 0.62 m，水平误差 ≤7 cm 且低速稳定后进入末段。默认请求 `/uav_ctrl/land`。关闭 `autoland` 后，继续 OFFBOARD 速度控制，在触地及高度等条件满足后请求一次正常上锁。
5. **确认着地。** 默认路径等待底座 `LANDED`，备用路径只在本轮正常上锁请求成功后接纳 `DISARMED`。两者都要确认飞控连接正常、`armed=false`、`ON_GROUND` 和落地位置合理。禁止投放时任务至此完成。启用投放时才开始计时。`release.post_disarm_delay_s` 应覆盖推杆最长耗时并留余量，计时结束还要等新鲜状态复核。推杆由外部平台控制。
6. **确认。** 通过 `/uav_servo/command` 发送正整数命令 ID 和全部 3 或 6 路角度。只接受匹配的 `/uav_servo/ack`。超时后结果未知，不重发、不自动回中。回执仅确认固件已写入，无法证明推杆对齐、舵机到位或物料已落下。

**锁定后不再用视觉复核。** 0.35 秒图像时效与 3 秒丢码超时只在锁定前生效。导航暂时过期或超出引导范围时进入 `HOLD`。定位中断或位姿跳变会中止引导。四码锁定和锁定后请求降落各有独立的 40 秒期限。超时不会绕过交接检查。固定平台和稳定的地图坐标是前提，锁定后不再纠正地图慢漂或平台移动。纯 GPS 对照出现过落点超限和收拢保护中止，实机需核对雷达融合定位在下降全程的稳定性。参见[固定目标与导航下降](docs/deployment.md#固定目标与导航下降)和[GPS 对照记录](docs/validation.md#单独的-gps-对照)。

每轮实机任务结束后，启动器会请求底座核实上锁状态，按顺序关闭本轮进程。飞控仍解锁或状态无法确认时，底座会保留控制器和通信。请核实状态，按提示在同一终端再次按 Ctrl+C。下一轮重新运行 `bash start_physical.sh`。

定位与权限正常时底座根据看门狗恢复保持，飞手须检查实际状态。已受理航点超时时，只有启用 `autoland` 才会请求应急降落，该分支永不投放。关闭后任务中止，不主动切换 LAND。底座与 PX4 自身的保护仍独立生效。人工接管、失联、非预期锁桨、重新解锁、异常反弹或超出推杆收拢范围均会阻止投放。

## 与基础模板的关系

- 依赖 `uav_base_ws` 的 `uav_client`、`uav_ctrl`、`uav_cam`、`uav_servo` 和仿真启动组。控制器需支持连续地图位置参考 `cmd_pose_ref`。旧版底座缺少此订阅时，任务预检会拒绝启动。
- 模板的 `run_waypoints_and_land` 在最后一个点后直接请求降落。因此这里保留公开校验函数和相同的航点回执、心跳及超时约定，由同一个任务节点管理从首个航点到舵机回执的全程。全图只运行一个飞行任务发布者，不同时启动 `uav_demo`。
- [inlet_vision](src/inlet_vision) 负责标记检测与观测发布。[inlet_mission](src/inlet_mission) 负责任务和投放联锁。[inlet_bringup](src/inlet_bringup) 负责相机、串口、仿真和接入底座。航点、位置与速度指令交给 `uav_ctrl`。仅 OFFBOARD 末段通过 MAVROS 请求正常上锁。感知节点不控制飞行或舵机。
