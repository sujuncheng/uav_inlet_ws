# 进料口四码定位、降落与锁桨后投放

本工作空间叠加在 `uav_base_ws` 上。默认飞完模板的 5 个航点，在末点上方识别平台，校正投放口位置和航向，低速下降，再交给 PX4 着陆。控制器确认本轮降落、飞控报告在地面且已上锁后才开始等待校位推杆。**默认最少等待 5 秒，随后只发送一次投放命令。**

| 现场工作 | 入口 |
|---|---|
| 打印与贴码 | [A4 安装图和四张码贴](output/pdf/inlet_markers_A4.pdf) · [单张 SVG / PNG](src/inlet_vision/markers) |
| 修改航点、末点和超时 | [waypoints.yaml](src/inlet_mission/config/waypoints.yaml) |
| 修改站号、码体边长、上下和左右间距 | [board.yaml](src/inlet_vision/config/board.yaml) |
| 修改推杆等待、投放角度、投放口偏移、视觉速度与容差 | [mission.yaml](src/inlet_mission/config/mission.yaml) |
| 现场待测参数、标定、视场、ROS 话题和实机启动 | [机载部署与验收](docs/deployment.md) |
| 离线实拍验码，不接飞控 | [单张照片检查](docs/deployment.md#用实拍照片验证) · [示例程序](tools/check_photo.py) |
| 运行回归、查看仿真结果和限制 | [验证记录](docs/validation.md) |

**实机默认关闭。** `physical_verified: false` 会在发布任务指令前拒绝实机运行。没有实测机型、相机、进料口、推杆和舵机数据。请先完成[无桨核验](docs/deployment.md)。`[145, 90, 90]` 只是仿真样例，包括所有通道，可能与实际机构相反。

## 在 Ubuntu 20.04 中开发和测试

在 WSL2 的 Ubuntu 20.04 终端进入 `~/uav_inlet_ws`。编辑、Git、Catkin 编译和测试都在这个目录完成。首次使用先按[部署说明](docs/deployment.md)准备依赖和独立的 `uav_base_ws`。仿真还需 PX4、Gazebo Classic 和可用的图形环境。

```bash
cd ~/uav_inlet_ws
git status
bash build.sh
bash tests/run_offline.sh
bash start_sim.sh --gui --view both
```

`--view both` 同时显示下视 RGB 原图和识别叠加图，单看一路可选 `raw` 或 `debug`。加 `--keep-open` 可在任务结束后保留场景，按 Ctrl+C 退出。无窗口运行使用 `bash start_sim.sh --headless`。

Git 保留源码、默认参数、四张码的 SVG 和 PNG、打印 PDF、仿真模型与验收样本。[.gitignore](.gitignore) 忽略本机构建目录、运行日志、缓存和发布压缩包。现场标定和专用任务参数放到 `config/local/`，单独备份。部署到 Ubuntu 20.04 机载机时，检出同一版本并在目标机重新构建。

### Gazebo 下视相机与二维码材质

仿真采用 PX4 的 `iris_downward_depth_camera` 机架、下视 RGB-D 相机和 Gazebo Classic OpenNI 插件。程序在本轮 Linux 日志目录生成模型副本和 world，直接加载[制码程序](tools/make_markers.py)输出的 U、D、L、R 四张 PNG。每张贴图覆盖含白边的 174 mm 方形网格。板面尺寸跟随 [board.yaml](src/inlet_vision/config/board.yaml)。[仿真配置](src/inlet_bringup/config/simulation.yaml)可以调整安装位置、视场和站点位置。

| Gazebo 场景 | 下视 RGB | 识别叠加图 |
|---|---|---|
| [![场景](docs/images/gazebo.png)](docs/images/gazebo.png) | [![下视相机](docs/images/low_raw.png)](docs/images/low_raw.png) | [![四码定位](docs/images/low_debug.png)](docs/images/low_debug.png) |

[查看 Gazebo 与双路 rqt 的完整截图](docs/images/gazebo-rqt.png)。飞行画面的青色十字表示相机主点，橙色圆圈表示进料口。右上角 `du/dv` 是像素差，底栏是 map 坐标、U 方向和角点重投影误差。相机前置 108 mm，因此实际投放口已对准时两个标记仍可能相隔数十像素。图中 `ROUTE` 阶段的定位只供监看，任务在最后一个航点稳定后才允许视觉接管。

- 图像与内参来自 `/gazebo` 发布的 `/iris/camera/rgb/image_raw` 和 `/iris/camera/rgb/camera_info`。识别结果为 `/inlet/observation`、`/inlet/debug_image`。Gazebo 的模型状态只供独立的仿真记录和验收使用。
- 默认飞控配置为 `iris_vision`，带仿真视觉里程计。需要对比 GPS 时运行 `INLET_SIM_MODEL=iris bash start_sim.sh`。两者都使用下视相机机型。缺下方码测试用 `bash start_sim.sh --visible ULR`。只看场景用 `bash start_sim.sh --gui`，同样会执行模拟任务。
- 默认不显示窗口，仍需要可渲染的 X/GLX 显示。仿真在独立的回环网络与进程命名空间中自动解锁，实机话题和物理串口不会接入。需要查看图像时使用同轮启动参数，外部终端直接连接同一端口无法进入私有 ROS 图。
- 成功会输出 `[SITL] PASS`。Linux 的 `logs/sitl_*/` 保留本轮原图、标注、内参、模型、遥测和 `result.json`。整套回归与结果见[验证记录](docs/validation.md)。

## 布置四个码

平台必须近似水平，四张码共面，中心分别位于进料口上、下、左、右。俯视平台时将期望机头方向定为 U。四张码的上边都指向 U，不要分别旋转朝向进料口。

```text
                    FI01-U
                       │
                     200 mm
                       │
    FI01-L ── 200 mm ── 口 ── 200 mm ── FI01-R
                       │
                     200 mm
                       │
                    FI01-D
```

- 第 1 页为示意，打印第 2–5 页时用 A4 原尺寸 100%，关闭自动缩放。先量 50 mm 校核线。按裁切线保留完整白边。
- 单码为 QR Version 1-H，21 × 21 模块。黑白码体 126 mm，每侧白边 24 mm，裁后 174 mm。对侧码心间距 400 mm。默认整体占地 574 × 574 mm，中间沿两轴的净宽 226 mm。另留机械余量。
- 实物尺寸改变后同步调整 `board.yaml`。更换站号还要同步修改 `mission.yaml` 里的 `station` 并重新制码。现场不要同时摆放两套同站号标记。原图的像素尺寸不代表打印尺寸。

## 运行顺序和保护

1. **航点。** 使用底座 `uav_client.validate_mission` 读取原格式，按 `cmd_pose` 时间戳核对受理和到点，约 10 Hz 续约。航点可以指定 `[x,y,z,yaw_deg]`。省略偏航时保留底座约定。视觉节点可提前用于监看，但末点前的观测不能用于对准。
2. **末点接管。** 末点的受理、到点和当前稳定状态均成立后，重新累计新图像。有效码至少 3 张，观测至少 5 帧且持续 0.65 秒。任务节点按底座协议调用 `hover`，确认自身暂停后调用 `resume`，获得速度控制权。不会自动恢复外部暂停。
3. **视觉对准。** 联合估计进料口中心和 U 方向，补偿相机外参及投放口偏移。默认水平速度不超过 0.20 m/s，偏航速率不超过 15°/s。水平误差在 55 mm、航向误差在 5° 内稳定后才能向下，下降指令不超过 0.14 m/s。
4. **降落。** `base_link` 高于码平面约 0.62 m 时停止主动下降，复核水平误差 ≤30 mm、速度和姿态稳定，再请求 `/uav_ctrl/land`。之后由 PX4 完成最后一段，不能保证触地误差等同于交接误差。任务不强制锁桨。
5. **等待和投放。** 只有降落请求成功、底座 `LANDED`、连接正常、`armed=false`、`ON_GROUND`、落地位置合理时才进入延时。修改 `release.post_disarm_delay_s` 来匹配实测推杆最长耗时并留余量。计时结束再等一轮控制器、飞控、着陆和位置状态更新，实际间隔可能更长。推杆由外部平台控制，这里只计时，不发送推杆命令。
6. **确认。** 通过 `/uav_servo/command` 发送正整数命令 ID 和全部 3 或 6 路角度。只接受匹配的 `/uav_servo/ack`。超时后结果未知，不重发、不自动回中。回执仅确认固件已写入，无法证明推杆对齐、舵机到位或物料已落下。

缺码或异常时不沿用旧目标下降。最新有效图像超过 0.35 秒失效，连续丢失 3 秒或视觉总时长超过 40 秒则任务退出，停止续约或速度输出。定位与权限正常时底座根据看门狗恢复保持，飞手须检查实际状态。已受理航点超时沿用底座示例的应急降落逻辑，该分支永不投放。人工接管、连接中断、普通 `DISARMED`、重新解锁、异常反弹、超出推杆收拢范围均不会触发新的投放。

## 与基础模板的关系

- 底座版本为 `cbce150280b67088e0e081de72e38b52d4ef83b5`。依赖其 `uav_client`、`uav_ctrl`、`uav_cam`、`uav_servo` 和仿真启动组。底座源代码保持原样。
- 模板的 `run_waypoints_and_land` 在最后一个点后直接请求降落。因此这里保留公开校验函数和相同的航点回执、心跳及超时约定，由同一个任务节点管理从首个航点到舵机回执的全程。全图只运行一个飞行任务发布者，不同时启动 `uav_demo`。
- [inlet_vision](src/inlet_vision) 负责标记检测与观测发布。[inlet_mission](src/inlet_mission) 负责任务和投放联锁。[inlet_bringup](src/inlet_bringup) 负责相机、串口、仿真和接入底座。控制指令仅交给 `uav_ctrl`，感知代码不直接控制飞行或舵机。
