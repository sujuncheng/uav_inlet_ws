# 安装、标定与机载部署

## 现场待测参数

机库外形和推杆位置已有 STEP 图纸。下表是保留的 FI01 实机模板，机载相机和机构仍需实测。实测前保持 `physical_verified: false`。当前 FI675 仿真采用独立的小码、镜头和航线，见[仿真航线与高台](../README.md#仿真航线与高台)。

| 要测什么 | 当前示例 | 填写位置与核验方法 |
|---|---|---|
| 进料口外径或长宽、四周有效贴码区域、推杆扫过区域 | 两轴可用净宽 226 mm，整板包络 574 × 574 mm | `board.yaml` 中码体边长和 U/D、L/R 各自的半间距。先检查白边、开口和行程互不干涉 |
| 原始图像分辨率、内参与畸变、光心位置和方向 | 960 × 720，光心在机体原点前方 108 mm、下方 10 mm | `camera.yaml` 和 `mount_xyz_q`。相机标定和测量均使用实际安装姿态，实拍核对方向 |
| 机体原点到舵机出口的水平偏移、期望进场航向 | 前 0、左 0，机头朝 U | `approach.outlet_xy_m` 和 `yaw_offset_deg`。出口偏移填写米，航向偏移填写度 |
| 末点高度、可用视场、接触后机体原点到码平面的高度 | 末点高约 1 m，交接高 0.62 m，落地后高度上限 0.35 m | `waypoints.yaml`、`approach.handoff_height_m` 和 `release.landed_max_height_m`。实测落地高度需计入起落架和码板高差 |
| 推杆能可靠收拢的最小半径、从飞控上锁到推杆完全停稳的最长时间 | 0.15 m，至少 5 s | `release.capture_radius_m` 和 `post_disarm_delay_s`。从不同初始位置多次计时，减小可接受半径、给最慢时间留余量 |
| 固件通道数、供电、串口、初始和投放角度 | 3 路，投放示例为 `[145, 90, 90]` | `release.angles_deg` 须按固件提供全部 3 或 6 路。拆桨、卸载后逐路核验机械限位和动作方向 |

**延时无法判断机构卡滞。** 平台应在无人机已落地且锁桨后再执行校位。若机构必须保证到位才能投放，后续应将推杆到位信号接入投放条件。当前版本只假定经过设定时间后已完成校位。

## 环境

基准为 Ubuntu 20.04、ROS 1 Noetic、Python 3.8。独立底座 `uav_base_ws` 的 Git 版本为 `cbce150280b67088e0e081de72e38b52d4ef83b5`。本项目以 Catkin 叠加方式加载底座，不重复编译或复制 Livox、FAST-LIO、MAVROS 配置和飞控控制器。Linux 源码包只含本项目源码、文档和印刷件，底座、设备配置与 PX4 源码需另备。

1. 按底座 README 安装相应依赖。仿真可先在底座执行 `bash build.sh sim`。实机按底座要求标定 Livox 和飞控 IMU，执行 `bash build.sh full`。如底座不在 `~/uav_base_ws`，设置 `export UAV_BASE_WS=/实际路径/uav_base_ws`。
2. 在目标机检出经过验证的 Git 版本到 `~/uav_inlet_ws`。有远端时可用 `git clone <仓库地址> ~/uav_inlet_ws`，随后进入目录执行 `git checkout --detach <已验证的提交号>`。离线部署也可将[源码包](validation.md#打包和校验)解到空目录。每台机器独立构建，`build/`、`devel/`、`install/` 包含本机路径，不跨机器复用。
3. 在已配置 ROS 软件源的机器上安装依赖。Ubuntu 20.04 的 rosdep 对 `python3-pyzbar` 没有发行版规则，使用 pip 安装 Python 绑定，再由 apt 提供 ZBar 运行库。

```bash
source /opt/ros/noetic/setup.bash
source "${UAV_BASE_WS:-$HOME/uav_base_ws}/devel/setup.bash" --extend
cd ~/uav_inlet_ws
sudo apt install python3-pip python3-opencv python3-numpy python3-yaml libzbar0 \
  ros-noetic-cv-bridge ros-noetic-message-filters ros-noetic-tf2-ros \
  ros-noetic-mavros-msgs ros-noetic-rosserial-python
python3 -m pip install --user -r requirements-focal.txt
bash build.sh
source devel/setup.bash
bash tests/run_offline.sh
```

仿真和虚拟串口测试还需 `util-linux`、`iproute2`、`python3-serial`，以及允许普通用户创建用户、网络和进程命名空间的 Linux 内核。启动 SITL 还需已编译 Gazebo Classic 插件的 PX4 和底座仿真包。通过 `PX4_ROOT` 设置 PX4 目录。若仅部署飞行任务，不需要在机载端启动仿真。可用 `bash build.sh install` 验证安装目录。根目录脚本使用 devel，安装后的程序可按文末的 rosrun 方式运行。

### Linux 工作区与仿真

WSL2 和原生 Ubuntu 使用相同的 Git 工作区布局。直接在 Linux 终端打开 `~/uav_inlet_ws`。开发机完成构建后，可用下面的命令查看改动和执行一次完整仿真。

```bash
cd ~/uav_inlet_ws
git status --short --branch
bash start_sim.sh --headless
```

切换底座版本或目录后重新构建。仿真配置见 [simulation.yaml](../src/inlet_bringup/config/simulation.yaml)。启动器在 `logs/sitl_*/` 中生成本轮飞行器、相机和世界文件。构建与运行互斥，请在仿真结束后再编译。

Gazebo 仿真需要 `ros-noetic-gazebo-ros`、`ros-noetic-gazebo-plugins`、可用的 WSLg 或 X/GLX 显示。`--view` 还需要 `ros-noetic-rqt-image-view`。若 `DISPLAY` 为空或 `xdpyinfo` 不可用，先恢复图形环境。无窗口模式仍由 Gazebo 的相机渲染图像。首次启动前确认 PX4 的 `iris_downward_depth_camera`、`depth_camera` 和 `iris_vision` 模型存在。启动器校验 RGB 和 CameraInfo 发布者及第一组同步观测，失败时查本轮 `platform.log`。相机 K、D 与发布者会记录到 `camera.json`。通过共享启动器提供的看图参数观察私有网络内的图像。

## 码板与相机

[安装图和印刷件](../output/pdf/inlet_markers_A4.pdf) 对应 [board.yaml](../src/inlet_vision/config/board.yaml)。四张码使用相同的短站号和方向后缀，FI01-U、FI01-D、FI01-L、FI01-R。板坐标的 +X 指 U，+Y 指 L，+Z 向上。U/D、L/R 的半间距分别由 `radius_ud_m`、`radius_lr_m` 给出。量取码体中心到进料口中心的距离。码体边长 `symbol_size_m` 不含四周静区。每边保留 4 个模块空白，见 [DENSO WAVE 静区要求](https://www.qrcode.com/en/howto/code.html)。

修改板面参数后，在仓库根目录重新制码并验证印刷件。制码和印刷检查的依赖只需装在开发机。生成器默认查找文泉驿正黑，也可指定 `--font /路径/字体.ttf`。PDF 页按裁后边长不超过 180 mm 设计，更大的方贴请按 SVG 标注尺寸排版到大纸。

```bash
sudo apt install python3-pyqrcode python3-reportlab fonts-wqy-zenhei poppler-utils
python3 tools/make_markers.py
python3 tests/check_print.py
```

FI01 是保留的实机示例。检查通过后，把 `board.yaml`、`src/inlet_vision/markers/` 和 `output/pdf/inlet_markers_A4.pdf` 一起提交。若站号也有变更，同时更新 `mission.yaml`。

Gazebo 仿真单独使用 [FI675 码板](../src/inlet_bringup/config/board.yaml)、[近孔纹理](../src/inlet_bringup/models/inlet_labels/materials/textures) 和[三点航线](../src/inlet_bringup/config/waypoints.yaml)。`check_view.py --sim` 和 `check_photo.py --sim` 会读取这些仿真参数。实物使用 FI675 时，需要为实拍检查与传感器启动指定对应的码板，并在现场任务配置里匹配站号。先复核相机、机库标高与推杆有效范围。

**实测安装。** 相机固定朝下，二维码在同一水平面。相机标定分辨率、对焦和采集模式应与运行时一致。用底座 `uav_cam` 支持的 ROS 相机 YAML 文件，包含宽高、K、D、R、P。此节点处理原始、未预先去畸变的图像，支持 `plumb_bob` 和 `rational_polynomial`。鱼眼等其他模型需要先提供对应的正确整流与标定链路。

- 平移单位米，`base_link` 是前 X、左 Y、上 Z。传给 `uav_cam` 的 `mount_xyz_q` 表示 `base_link → camera_link`，顺序为 `x y z qx qy qz qw`。后面的光学转换由模板发布。机身水平、图像上边朝机头、光心位于机体原点前方 108 mm、下方 10 mm 的**仿真示例**为 `0.108 0 -0.010 0 0.70710678 0 0.70710678`。不要把光学帧的旋转再乘一次。
- `approach.outlet_xy_m` 表示机体原点到舵机投放口的前、左分量。例如口在前方 50 mm、右方 20 mm 时填 `[0.05, -0.02]`。相机平移单独由 TF 处理，不在这里重复补偿。
- `align_yaw: true` 时机头对准 U，再加 `yaw_offset_deg`，逆时针为正。若推杆机构允许保留末点机头朝向，可改为 false。若相机装在活动云台上，必须提供图像时刻的实际 TF。
- `map` 是 MAVROS 融合定位坐标，非相机坐标。末点的 `z` 是该坐标系内的位置。检查时所说的高度是 `base_link` 高于码板平面的垂直距离。平台抬高时需相应提高末点。

### 检查视场

```bash
python3 tools/check_view.py --sim
# 实机须先按实测填写这两个变量。MOUNT 为空格分开的七个数。
CAL="$HOME/uav_inlet_ws/config/local/camera.yaml"
read -r -a mount_parts <<< "$MOUNT"
python3 tools/check_view.py --calibration "$CAL" --mount "${mount_parts[@]}" \
  --config config/local/mission.yaml --height 1.0 --offset 0.15 --yaw 12
```

上例末点高度、初始偏差和 U 相对机头的角度均为示例。工具对机体水平时的 16 个水平偏移方向做投影检查。码过小需降低末点高度或增大码体。低空视场容不下标记时应提高交接高度、缩小布置半径或增大相机视场。收拢间距前复核开口及白边。不要通过放宽识码质量来掩盖标定问题。实拍还要检查光照、运动模糊、振动、曝光、反光和机架遮挡。

### 用实拍照片验证

机身固定在水平支架上，机头方向已知，放置好所有标记。保存相机的原始图像，避免裁切、缩放、美颜、旋转或镜像处理。下列工具只读取本地文件，不启动 ROS，不访问相机设备或串口。用上一步的 `CAL` 和 `mount_parts`。

```bash
# 先用模拟码板熟悉输出
python3 tools/check_photo.py --sim --output tmp/preview.png
# 用实拍图核对偏移
python3 tools/check_photo.py --photo config/local/raw.png \
  --calibration "$CAL" --mount "${mount_parts[@]}" \
  --config config/local/mission.yaml --output tmp/bench.png
```

输出中红十字为进料口中心，绿色箭头指向 U。读数给出进料口相对机体原点以及**相对当前投放口投影**的水平偏移。前、左为正，后、右为负。把整块板向前移动 100 mm，前向读数应相应增大。再向右移动，左向读数应减小。把 U 向机头左侧转动，角度应增大。若数值、大小或正负号有误，先检查坐标系、贴码顺序、打印比例和标定。该工具针对水平静态姿态，飞行中则由识别节点使用图像时刻的实际位姿。

### 联合定位原理

识别器用 ZBar 在同一画面提取多个二维码。编号严格匹配，复读只使用同一帧。忽略无关码，重复编号、边长过小、被裁切或几何不一致的已知码会使该帧无效。默认最少三码，要求全部可见时把两份配置的 `min_codes` 都改为 4。单码不能触发下降。缺一路时使用剩下三路的真实坐标。

[几何实现](../src/inlet_vision/src/inlet_vision/geometry.py) 先将光学坐标下的四角像素去畸变，再用采集时刻的机体姿态与安装外参把射线旋转到 map。相机轴向遵循 [OpenCV 相机投影约定](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)。对水平面，将每条射线的水平分量除以向下分量后，归一化平面与实际码板之间只剩平移、旋转和统一比例。先用码心与方向编号估计对应关系，再用全部 12 或 16 个角点最小二乘求中心、高度和航向。以最大角点误差及均方根重投影误差复核。平台有显著坡度、外参错误或测量比例有误时，不能用这些误差阈值代替实测检查。

## 机体配置和启动顺序

在新项目内将实机文件放入本地目录，和仿真样例分开保存。先核对机体的电子围栏和接管方式。

```bash
cd ~/uav_inlet_ws
mkdir -p config/local
cp -n src/inlet_mission/config/{mission,waypoints}.yaml config/local/
```

1. 在 `config/local/waypoints.yaml` 填写场地航点，最后一个点落在码板上方。实机模板的五点会执行一米见方的水平航线，必须先审核。若使用 `takeoff`，相对量由底座的 `relative_*` 配置决定。视觉速度始终为 map 坐标。
2. 在 `config/local/mission.yaml` 填写投放口偏移、相机允许的高度范围、航向、控制速度、容差及站号。用推杆收拢能力扣除余量后设置 `release.capture_radius_m`。按实际起落架和进料口平面高差设置 `landed_max_height_m`。实测最慢校位时间并留余量，设置 `post_disarm_delay_s`。当前没有推杆反馈，卡滞不能靠计时发现。
3. 使用底座 `uav_servo/firmware` 下匹配 3 路或 6 路的固件。先拆桨、断开负载，核对固件上电 90° 姿态、机械限位、供电、串口和通道顺序。可用底座 `servo_test_3ch.py` 或 `servo_test_6ch.py` 单独台架检查，退出测试工具后才能运行任务。将所有通道的实际投放角写入 `angles_deg`，未动作通道也必须明确指定。
4. 确认飞控降落和自动上锁配置，检查 `/mavros/extended_state` 确实报告着陆状态。参阅 [PX4 多旋翼降落模式](https://docs.px4.io/main/en/flight_modes_mc/land) 和 [MAVLink 着陆状态](https://mavlink.io/en/messages/common.html#MAV_LANDED_STATE)。本程序不写入飞控参数，不主动解锁实机，也不强制上锁。飞手保留模式开关和接管能力，核实 [Offboard 失联行为](https://docs.px4.io/main/en/flight_modes/offboard)。
5. 先启动实机平台与相机，保持拆桨和未解锁，检查标定、目标方向、数据新鲜度以及手动接管。确认所有条件后才在本地配置中将 `physical_verified` 设为 true。

**终端 A** 启动底座与唯一的控制器。使用已有、已标定的机体目录。

```bash
cd "${UAV_BASE_WS:-$HOME/uav_base_ws}"
bash start_physical.sh --vehicle config/vehicles/uav_01
```

**终端 B** 加载新工作空间。下例使用测得的相机安装参数和明确指定的舵机端口。先用 `servo:=false` 只检查图像与定位。实际运行时启动串口桥，避免重复启动同一串口。如果已有相机、TF 和串口桥，只需 `roslaunch inlet_bringup vision.launch`。

```bash
cd ~/uav_inlet_ws
source devel/setup.bash
# MOUNT、SERVO_PORT、CAM_WIDTH 和 CAM_HEIGHT 须先按实测外参、实际串口、标定宽高设置
roslaunch inlet_bringup physical_sensors.launch \
  calibration_file:="$PWD/config/local/camera.yaml" mount_xyz_q:="${MOUNT:?missing mount}" \
  device_id:=0 width:="${CAM_WIDTH:?set calibrated width}" height:="${CAM_HEIGHT:?set calibrated height}" fps:=30 \
  servo:=true port:="${SERVO_PORT:?missing servo device}" baud:=57600
```

**终端 C** 先检查观测。将平台相对无人机沿前、后、左、右移动已知距离，验证中心、方向、尺度以及遮挡后的拒绝行为。

```bash
cd ~/uav_inlet_ws
source devel/setup.bash
rostopic echo -n 1 /inlet/observation
rostopic echo -n 1 /mavros/extended_state
rostopic echo -n 1 /mavros/state
rosrun rqt_image_view rqt_image_view /inlet/debug_image   # 可选
```

**以下命令会执行真实航线和投放。** 仅在飞手、场地和硬件核验完成后运行。三个终端使用同一实机 ROS Master，不能使用仿真专用端口 11321。飞手按底座流程解锁并切入 OFFBOARD，任务会在配置时限内等待 HOVER。

```bash
bash start_mission.sh --physical "$PWD/config/local/waypoints.yaml" "$PWD/config/local/mission.yaml"
```

安装空间等价入口为 `rosrun inlet_mission inlet_task.py --physical --waypoints /绝对路径/waypoints.yaml --config /绝对路径/mission.yaml`。先加载对应的 `install/setup.bash`。二者只选一个。

## 观察与处置

| 接口 | 用途 |
|---|---|
| `/usb_cam/image_raw`、`/usb_cam/camera_info` | 同帧同时间戳，标定与分辨率必须一致 |
| `/mavros/local_position/pose`、`velocity_local` | 位置姿态、稳定速度，图像时间用前后位姿插值，间隔最长 0.12 秒 |
| `/inlet/observation` | `inlet_vision/InletObservation`，含 map 中心、航向弧度、误差、有效位、拒绝原因。掩码 U=1、D=2、L=4、R=8 |
| `/inlet/debug_image` | 有订阅者时输出状态栏、四码标注、相机主点与进料口圈。图像及标定不可用时查看节点日志 |
| `/inlet/phase` | WAIT → ROUTE → VISUAL → PAUSING → RESUMING → TRACK → LANDING → DELAY → ACK → COMPLETE。失败为 FAILED |
| `/uav_ctrl/state`、`ready`、`arrived` | 结合四种带时间戳回执判断当前权限和稳定状态 |
| `/mavros/state`、`/mavros/extended_state` | 飞控连接、解锁状态、着陆检测 |
| `/uav_servo/command`、`/uav_servo/ack` | 实机舵机全通道命令与 ID 回执。仿真仅用 `/inlet_sim/servo/*` |

任务退出码 0 代表本轮收到写入回执。失败或 Ctrl+C 不保证无人机已落地，更不代表已上锁。降落请求超时不能撤回已发出的调用。飞手应确认模式、位置和地面安全，必要时立即接管。不要在飞行中关闭底座。确认已上锁、处置完毕后，按模板先执行 `rosnode kill /uav_ctrl_node` 再结束平台。每轮飞行使用新的控制器会话。舵机回执超时先人工核实机构和物料，避免重复投放。
