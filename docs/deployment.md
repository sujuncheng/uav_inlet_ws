# 安装、标定与机载部署

## 首次准备本机文件

```bash
cd ~/uav_inlet_ws
bash init_local_config.sh            # 创建目录，只补齐缺失的文件
bash init_local_config.sh --show     # 查看实际路径，不修改文件
```

参见[本地配置清单](../README.md#初始化本地参数)。每份文件独立按显式路径、本地副本、对应包内模板的顺序查找。无效文件会报错，未填写的相机参数不会自动套用仿真值。本地目录不会随 Git 传输。新机器上先恢复该机已验证的文件，再用初始化脚本补缺。底座的 `config/vehicles/` 仍由 `uav_base_ws` 管理。

**实机和仿真均使用 FI675。** 实机码板与航线由 `config/local/board.yaml`、`config/local/waypoints.yaml` 管理，Gazebo 对应文件位于 `config/local/sim/`。两者共用 `config/local/mission.yaml`。旧工作区升级时，检查任务和两份码板的 `station` 都为 `FI675`，再核对下表。初始化脚本只补缺，不覆盖现场配置。

| 使用场景 | 机体至码面取景高度 | 相机沿机头方向前置量 | 示例末点 (X, Y, Z)，单位 m |
|---|---:|---:|---|
| 实机模板 | 约 1.50 m | 0.090 m | (1.41, 2, 1.90) |
| Gazebo | 约 1.50 m | 0.108 m | (1.892, 2, 1.90) |

两个模板都假设码面约在地图 Z=0.40 m，末点航向沿 +X。实机请按场地重新计算。若航向不同，将镜头水平前置量旋转到地图坐标后，从孔心 XY 减去它。此补偿只用于取景，锁定后的目标由实测码板和投放口偏移决定。

**从十字版升级**前，把 `config/local` 备份到 Git 工作区外。更新两个 `board.yaml`，对照模板核验 `simulation.yaml` 和两套航点。带有旧半径参数的码板无法描述四角，程序会拒绝启动。保留底座标定、现场航点及投放开关，按下文核对每项。

## 指定底座机体档案

`config/local/sensors.yaml` 只保留一个字段。以已经在底座建档的 MID360 机体为例。

```yaml
vehicle: config/vehicles/uav_360
```

`vehicle` 可用绝对路径或相对 `UAV_BASE_WS`（默认 `~/uav_base_ws`）的路径。`--vehicle` 可覆盖本次选择。启动器把同一机体交给底座平台、相机、可选舵机和任务。留空只可用底座包内默认相机做未标定扫码，或离线解码照片。

底座的 `config/vehicles/<机体>/camera/` 定义了下列文件。

| 文件 | 用途 |
|---|---|
| `camera.yaml` | 设备、分辨率、格式、曝光、采集与发布频率、话题、TF 帧名和标定文件路径 |
| `intrinsics.yaml` | 底座标定脚本生成的内参、畸变和误差记录 |
| `extrinsics.yaml` | 实测 `mount_xyz_q`。末四项是单位四元数，不能全为零 |

按底座的 `src/uav_cam/README.md` 完成相机标定。程序遵循底座 `calibration_file` 和 `extrinsics_file` 的路径规则，`auto` 指向同目录的对应文件。只在底座维护，标定后重启相机相关进程。实机定位需要启用 `publish_tf` 并使用 `base_frame: base_link`。分辨率不匹配、缺内参或下视安装位姿无效时，先修正所选档案。

### 从旧版迁移

先备份两边的机体和本地配置。初始化不会改写已有文件，旧舵机字段会导致预检失败。

1. 把 `sensors.yaml` 精简为上面的 `vehicle`。删除原有 `servo`、`port`、`baud` 和采集参数，旧的 inlet `camera.yaml` 不参与读取。
2. 从 `mission.yaml` 删除 `approach.outlet_xy_m`、`release.angles_deg`、`release.ack_timeout_s`。保留并明确填写顶层 `release_enabled`、`physical_verified`、航线、视觉约束和推杆延时。
3. 若启用投放，按[投放配置](#选择是否投放)填写底座的 `servo/servo.yaml`。舵机通道和角度按实测重新核对。若关闭投放，则可以不建舵机档案。
4. 在两个工作空间分别更新并编译。实机和台架均可先在 inlet 中用 `--check` 检查文件。检查不启动 ROS Master、不打开设备，无法确认设备在线或机构到位。

## 现场待测参数

下表按 FI675 机库和实机码贴填写。请复核本机安装数据和机构行程，完成核验前保持 `physical_verified: false`。仿真的镜头和航线见[仿真航线与高台](../README.md#仿真航线与高台)。

| 要测什么 | 当前示例 | 填写位置与核验方法 |
|---|---|---|
| 台面四角有效贴码空间、推杆扫过区域 | 四张 174 mm 方贴，整板包络 634 × 634 mm | `board.yaml` 中的 `symbol_size_m` 和四组 `centers_m`。复测打印比例、码心以及推杆行程 |
| 原始图像分辨率、内参与畸变、光心位置和方向 | 1920 × 1080，光心在机体原点前方 90 mm、下方 110 mm | 底座机体的 `camera/` 目录，实拍核对方向 |
| 机体原点到舵机出口的水平偏移、期望进场航向 | 前 0、左 0，机头朝平台正前方 | 底座 `servo/servo.yaml` 的 `position_flu_m` 以米为单位，inlet 的 `approach.yaw_offset_deg` 以度为单位 |
| 末点高度、可用视场、接触后机体原点到码平面的高度 | 取景 1.50 m，交接 0.62 m，脚平面至参考点约 0.18 m | `waypoints.yaml`、`approach.handoff_height_m` 和 `release.landed_max_height_m`。另核对 OFFBOARD 模式的 `disarm_height_m` |
| 推杆能可靠收拢的最小半径、从飞控上锁到推杆完全停稳的最长时间 | 0.15 m，至少 5 s | `release.capture_radius_m` 和 `post_disarm_delay_s`。从不同初始位置多次计时，减小可接受半径、给最慢时间留余量 |
| 固件通道数、供电、串口、初始和投放角度 | 3 路，投放示例为 `[145, 90, 90]` | 底座 `idle_deg` 须按固件提供全部 3 或 6 路，`channel` 选择投放通道。拆桨、卸载后逐路核验机械限位和动作方向 |

**延时无法判断机构卡滞。** 平台应在无人机已落地且锁桨后再执行校位。若机构必须保证到位才能投放，后续应将推杆到位信号接入投放条件。当前版本只假定经过设定时间后已完成校位。

## 环境

基准为 Ubuntu 20.04、ROS 1 Noetic、Python 3.8。底座须提供 `uav_ctrl/cmd_pose_ref` 连续位置订阅，实机还需要 `uav_cam.configuration.read_intrinsics` 和 `raw_only`。启用投放时需要底座 `uav_servo.configuration`，仿真用到 `src/uav_servo/config/simulation.yaml`。若出现“base 缺少 /uav_ctrl/cmd_pose_ref”，应确认已经落地锁桨，再更新、编译并重启底座控制器。旧二进制仅重启 inlet 无法使用新接口。本项目以 Catkin 叠加方式加载底座，不重复编译或复制 Livox、FAST-LIO、MAVROS 配置和飞控控制器。Linux 源码包只含本项目源码、文档和印刷件，底座、设备配置与 PX4 源码需另备。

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

仿真和虚拟串口测试还需 `util-linux`、`iproute2`、`python3-serial`，以及允许普通用户创建用户、网络和进程命名空间的 Linux 内核。启动 SITL 还需已编译 Gazebo Classic 插件的 PX4 和底座仿真包。通过 `PX4_ROOT` 设置 PX4 目录。若仅部署飞行任务，不需要在机载端启动仿真。可用 `bash build.sh install` 验证安装目录。根目录的实时启动入口自动加载 `devel/setup.bash`。

### Linux 工作区与仿真

WSL2 和原生 Ubuntu 使用相同的 Git 工作区布局。直接在 Linux 终端打开 `~/uav_inlet_ws`。开发机完成构建后，可用下面的命令查看改动和执行一次完整仿真。

```bash
cd ~/uav_inlet_ws
git status --short --branch
bash start_sim.sh --headless
```

切换底座版本或目录后重新构建。仿真场景读取 `config/local/simulation.yaml`，缺少时使用[包内模板](../src/inlet_bringup/config/simulation.yaml)。启动器在 `logs/sitl_*/` 中生成本轮飞行器、相机和世界文件。构建与运行互斥，请在仿真结束后再编译。

Gazebo 仿真需要 `ros-noetic-gazebo-ros`、`ros-noetic-gazebo-plugins`、可用的 WSLg 或 X/GLX 显示。`--view` 还需要 `ros-noetic-rqt-image-view`。若 `DISPLAY` 为空或 `xdpyinfo` 不可用，先恢复图形环境。无窗口模式仍由 Gazebo 的相机渲染图像。首次启动前确认 PX4 的 `iris_downward_depth_camera`、`depth_camera` 和 `iris_vision` 模型存在。启动器校验 RGB 和 CameraInfo 发布者及第一组同步观测，失败时查本轮 `platform.log`。相机 K、D 与发布者会记录到 `camera.json`。通过共享启动器提供的看图参数观察私有网络内的图像。

## 单独测试视觉

在 inlet 根目录运行下列命令之一。实时模式启动底座 `/uav_cam_node` 和 `/inlet_preview`。不依赖 map 位姿，不启动雷达、MAVROS、控制器或舵机，也不发布任务用的 `/inlet/observation`。

```bash
cd ~/uav_inlet_ws
bash start_vision.sh --check
bash start_vision.sh
bash start_vision.sh --device 0 --size 1280 720
bash start_vision.sh --level --headless --frames 60 --save
bash start_vision.sh --headless --photo docs/images/low_raw.png
```

- 默认只解码并统计识码率。此时底座相机使用 `raw_only:=true`，不附加标定和 TF，`CameraInfo.K[0] = 0` 正常。支持临时指定 `--size` 和 `--device`。
- 固定在水平台架上后加 `--level`，使用该机体的相机内外参估算相对机体原点的偏移、高度和方向。设备和分辨率须与标定一致。该估算假定机身水平，无法替代飞行时的同步位姿。
- 窗口按 S 保存原图和标注图到 `tmp/`，按 Q 或 Esc 退出。无桌面时自动进入终端模式。用 `--frames N` 限制帧数，用 `--save` 保存最后一帧。加 `--photo` 直接处理照片，不启动 ROS 或相机。
- 可另开终端查看下列话题。原图话题采用底座机体的 `image_topic`，默认值为 `/usb_cam/image_raw`。预览只处理最新一帧。实机任务启动前请退出预览以释放相机。

```bash
source devel/setup.bash
rosrun rqt_image_view rqt_image_view /inlet/debug_image
rostopic hz /usb_cam/image_raw
```

## 码板与相机

[安装图和印刷件](../output/pdf/inlet_markers_A4.pdf) 对应 [board.yaml](../src/inlet_vision/config/board.yaml)。俯视时把检修门放在下方，平台 +X 朝前、+Y 向左、+Z 向上。U 在前左、R 在前右、L 在后左、D 在后右，四张码顶边一律朝前。航向取平台 +X，沿孔心指向 U、R 中点。各码心按 `centers_m` 中的 `[前, 左]` 定位，默认前后和左右各 ±230 mm，行列间距各 460 mm。`symbol_size_m` 是黑白码体边长 126 mm。每边保留 4 模块静区，即 24 mm，整张 174 mm，详见 [DENSO WAVE 静区要求](https://www.qrcode.com/en/howto/code.html)。不要保留旧码或把 174 mm 填入 `symbol_size_m`。

修改板面参数后，在仓库根目录重新制码并验证印刷件。制码和印刷检查的依赖只需装在开发机。生成器默认查找文泉驿正黑，也可指定 `--font /路径/字体.ttf`。PDF 页按裁后边长不超过 180 mm 设计，更大的方贴请按 SVG 标注尺寸排版到大纸。

```bash
sudo apt install python3-pyqrcode python3-reportlab fonts-wqy-zenhei poppler-utils
python3 tools/make_markers.py
python3 tests/check_print.py
```

制码和印刷检查默认使用 `config/local/board.yaml`，缺少时使用包内 FI675 实机模板。打印时按 A4 原尺寸输出，测量页脚 50 mm 标尺。本机码板配置不会随 Git 提交。使用自定义码板时，可用 `--markers` 和 `--pdf` 把生成物写到单独目录，保留仓库原有印刷件。

Gazebo 仿真单独使用 [FI675 码板](../src/inlet_bringup/config/board.yaml)、[四角纹理](../src/inlet_bringup/models/inlet_labels/materials/textures) 和[三点航线](../src/inlet_bringup/config/waypoints.yaml)。`check_view.py --sim` 和 `check_photo.py --sim` 会读取这些仿真参数。实拍检查与传感器启动默认读取实机码板。`start_vision.sh --fi675` 额外核对站号，默认使用实机几何。

**实测安装。** 相机固定朝下，二维码在同一水平面。相机标定分辨率、对焦和采集模式应与运行时一致。用底座 `uav_cam` 支持的 ROS 相机 YAML 文件，包含宽高、K、D、R、P。此节点处理原始、未预先去畸变的图像，支持 `plumb_bob` 和 `rational_polynomial`。鱼眼等其他模型需要先提供对应的正确整流与标定链路。

- 平移单位米，`base_link` 是前 X、左 Y、上 Z。传给 `uav_cam` 的 `mount_xyz_q` 表示 `base_link → camera_link`，顺序为 `x y z qx qy qz qw`。后面的光学转换由底座相机节点发布。机身水平、图像上边朝机头、光心位于机体原点前方 108 mm、下方 10 mm 的**仿真示例**为 `0.108 0 -0.010 0 0.70710678 0 0.70710678`。不要把光学帧的旋转再乘一次。
- 启用投放时，水平对准采用底座 `position_flu_m` 的前、左分量。例如出口在原点前方 50 mm、右方 20 mm、下方 120 mm，填 `[0.05, -0.02, -0.12]`。第三项不改变着陆交接高度。相机平移单独由 TF 处理。关闭投放时按机体原点对准。
- `align_yaw: true` 时机头对准平台 +X，再加 `yaw_offset_deg`，逆时针为正。若推杆机构允许保留末点机头朝向，可改为 false。若相机装在活动云台上，必须提供图像时刻的实际 TF。
- `map` 是 MAVROS 融合定位坐标，非相机坐标。末点的 `z` 是该坐标系内的位置。检查时所说的高度是 `base_link` 高于码板平面的垂直距离。平台抬高时需相应提高末点。

### 检查视场

```bash
python3 tools/check_view.py --sim
# 实机先在 sensors.yaml 选好底座机体。以下高度、偏移与角度是示例。
python3 tools/check_view.py --height 1.50 --offset 0.15 --yaw 12
```

上例的高度指飞控参考点到码面的竖直距离，角度指平台前向相对机头的偏航角。工具对机体水平时的 16 个偏移方向做投影检查。仿真使用末点相对孔心的水平偏移，实机示例假定末点镜头朝向孔心。先检查粗调时至少两码可见，再检查居中后四张码和白边完整。码贴超出视野时先核对取景点、相机安装和航向。提高取景高度前须核对场地净空、围栏、`approach.max_height_m` 与码边像素。锁定后的下降阶段允许码贴移出视场。

以 1080p 示例焦距约 1182 px、飞控距码面 1.50 m、相机下移 0.11 m 为例，光轴垂直且忽略畸变时，126 mm 码体的投影边长约为 1182 × 0.126 / 1.39 ≈ 107 px，同高度 50 mm 码体约为 43 px。该估算只回答码边占多少像素，实际还要验证快门、对焦和运动模糊。

### 用实拍照片验证

机身固定在水平支架上，机头方向已知，放置好所有标记。保存相机的原始图像，避免裁切、缩放、美颜、旋转或镜像处理。下列工具只读取本地文件，不启动 ROS，不访问相机设备或串口。两项检查共用 `sensors.yaml` 的机体档案，可用 `--vehicle`、`--board`、`--config` 切换。仅离线对照允许同时指定 `--calibration` 和 `--mount`，这对参数与 `--vehicle` 互斥。

```bash
# 先用模拟码板熟悉输出
python3 tools/check_photo.py --sim --output tmp/preview.png
# 用实拍图核对偏移
python3 tools/check_photo.py --photo config/local/raw.png --output tmp/bench.png
```

输出中红十字为进料口中心，绿色箭头指向平台正前方。读数给出进料口相对机体原点以及**相对当前投放口投影**的水平偏移。前、左为正，后、右为负。把整块板向前移动 100 mm，前向读数应相应增大。再向右移动，左向读数应减小。把平台前向转向机头左侧，角度应增大。若数值、大小或正负号有误，先检查坐标系、贴码顺序、打印比例和标定。该工具针对水平静态姿态，飞行中则由识别节点使用图像时刻的实际位姿。

### 联合定位原理

识别器用 ZBar 在同一画面提取多个二维码。编号严格匹配，复读只使用同一帧。忽略无关码，重复编号、边长过小、被裁切或几何不一致的已知码会使该帧无效。在 `VISUAL` 和 `COARSE` 中，原图完全没读出目标码也会放大同一帧重试一次。部分解码时，大码缩小重采样，小码放大重采样。一次只选一组完整的解码结果。两张同站号的不同码就能估计粗调方向。三码也只用于粗调。**锁定必须使用同帧识别出的 UDLR 四码**。`board.yaml` 中的 `min_codes` 用于普通识别输出，不会放宽锁定要求。

[几何实现](../src/inlet_vision/src/inlet_vision/geometry.py) 先将光学坐标下的四角像素去畸变，再用采集时刻的机体姿态与安装外参把射线旋转到 map。相机轴向遵循 [OpenCV 相机投影约定](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)。对水平面，将每条射线的水平分量除以向下分量后，归一化平面与实际码板之间只剩平移、旋转和统一比例。先用码心与方向编号估计对应关系，再按实际观测到的码数，用 8、12 或 16 个角点做最小二乘拟合，求出中心、高度和航向。两码的 8 角点估计只用于水平居中。以最大角点误差及均方根重投影误差复核。平台有显著坡度、外参错误或测量比例有误时，不能用这些误差阈值代替实测检查。

### 固定目标与导航下降

本方案适用于固定、水平的平台。最后一个航点确认稳定后，`VISUAL` 才开始采样。

**两码或三码先居中。** 两帧同站号、几何一致的粗定位结果可触发 `COARSE`。相邻码和相对码均可。程序通过实际码心和角点求出码板中心与方位，用图像时刻的机体位置和相机光轴在码面上的交点计算水平修正。上限同时受 `max_xy_mps` 和 `coarse_max_xy_mps` 约束。这个阶段垂直速度、偏航角速度均为零。少于两码、相互矛盾或观测过期，就停止粗调并等待新观测，不做盲搜。先看到完整四码时直接跳过该阶段。

水平台架使用 `bash start_vision.sh --level` 检查。两码或三码时的 `FRAMING` 给出让镜头居中的水平位移估计，`F` 表示前，`L` 表示左，单位 mm。四码图像的 `LEVEL` 给出进料口相对机体的几何估计。无标定的纯解码模式不计算位移。

**四码锁定。** 合格的四码帧至少 5 帧、跨度至少 0.65 秒，逐对检查中心三维距离和平台航向差。每帧采集到接收的时延、有效采样之间的采集时间差和接收时间差分别受 `observation_max_age_s` 限制，默认 0.35 秒。少量缺码不加入平均，也不刷新有效时间。中心取均值，航向取圆周均值。每轮只打印一次 `LOCK map=(x, y, z) heading=... frames=...`。这里的 z 是局部地图中码平面的高度，可能与尺量台高不同。

锁定后不再接收图像作为控制依据。进入 `TRACK` 时，`inlet_detector` 正常退出，原图仍由相机发布。任务按最新 `/mavros/local_position/pose` 和速度反馈计算指令。目标机头为平台前向加 `yaw_offset_deg`，关闭 `align_yaw` 则保持末点航向。目标机体 XY 为锁定中心减去按目标航向旋转的投放口偏移。相机安装偏移由视觉节点处理，不要重复计入舵机的 `position_flu_m`。下降高度按当前机体 z 减锁定码面 z 计算。不要把码面 z 当作飞行航点。

升级前备份 `config/local/mission.yaml`。原有 `xy_tolerance_m` 和 `final_xy_tolerance_m` 仍然生效，若沿用 0.055 和 0.030 两个旧值仍有可能长时间等待。对照下表修改这两个字段。旧文件中 `approach.min_codes` 和 `approach.review_frames` 仅作兼容读取，不再参与飞行控制。下表中的新参数省略时采用模板默认值，可放在 `approach` 下。无需重建本地配置。

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `xy_tolerance_m` | 0.080 | 开始或恢复下降的水平误差上限，单位 m |
| `pause_xy_m` | 0.110 | 已经下降时超过此值才因水平偏差暂停，须大于开始容差、小于引导半径 |
| `final_xy_tolerance_m` | 0.070 | 进入末段的水平误差上限，不能超过开始容差或推杆收拢半径 |
| `track_max_speed_mps` | 0.12 | 开始、恢复下降和进入末段前的实测三维速度上限。锁定前仍使用 `max_speed_mps` |
| `track_stable_time_s` | 0.35 | 锁定后的最小稳定时长，还需达到独立位姿数量 `stable_frames` |
| `track_timeout_s` | 40 | 锁定到末段交接的独立期限。锁定前仍由 `timeout_s` 限制 |
| `coarse_max_xy_mps` | 0.06 | 视场居中时的水平速度上限，单位 m/s |
| `coarse_timeout_s` | 10 | 两帧粗定位一致后仍未完成四码锁定的等待上限，单位秒 |
| `max_pose_step_m` | 0.10 | 控制权交接、粗调和跟踪时相邻两条机体位置的最大三维位移，单位 m |
| `max_yaw_step_deg` | 12 | 控制权交接、粗调和跟踪时相邻两条机体航向的最大变化，按最短转角计算 |

**位置控制。** 普通航点使用 `cmd_pose` 和到点回执，取景粗调和可选的 OFFBOARD 末段使用 `cmd_vel`。四码锁定后，任务先请求暂停、确认并恢复，再通过 `/uav_ctrl/cmd_pose_ref` 每秒约 20 次输出 map 位置参考。底座确认 `POSE_REF` 后才推进轨迹。连续位置指令默认断流 0.30 秒会使底座回到当前位置悬停。出现权限丢失或飞手接管时，任务终止本轮引导。

**观察日志。** 动作变化及跟踪期间约每秒打印误差、相对高度、航向偏差和实测三维速度。位置参考阶段另有地图参考高度 `ref_z` 和连续计数。进入 `TOUCHDOWN` 后显示飞控着陆状态 `ground`，2 表示在空中，1 表示已触地。`xy`、`yaw`、`speed` 分别指水平误差、偏航和速度未达标，`position reference` 表示水平参考点仍在推进。`stabilizing` 表示累计时长和位姿数量。

- `ALIGN` 保持切换时测得的 Z，同时向锁定目标平移和转向。水平参考推进上限 0.20 m/s，航向参考变化上限 15°/s。首次下降要求航向偏差不超过 5°。控制循环重复读到同一位姿不会增加计数。
- `DESCEND` 固定 XY，Z 参考按最多 0.14 m/s 降低，最多领先实测位置 0.15 m。位置参考速度不等于实测速度。首次下降起不指定偏航角，偏航角速度为零。水平误差超过 11 cm 时以当前高度刹停，回到 8 cm 内且稳定后恢复，全程不再调头。
- `SETTLE` 参考高度已到达锁定码面上方 0.62 m，实际相对高度须在最小引导高度 0.48 m 和交接高度加 0.05 m 之间。确认实测水平误差、低速和独立位姿稳定后才进入所选降落方式的末段。已在交接高度以下开始时不要求重新爬升，仍须完成首次对准。
- `HOLD` 暂停推进，使用最近的实测位置。位姿或速度过期 0.25 秒、倾角或引导范围异常时进入此状态。导航过期 0.5 秒、位姿突跳或超时会终止引导。发生单次航向突跳仍按定位异常处理。位置引导超时不强制 LAND，需飞手确认实际状态。

**适用条件。** 只适用于固定平台和短时间内稳定的地图坐标。锁定后无法用图像发现平台移动、定位慢漂或初始标定偏差。下降后不再补偿航向漂移，需实测着地姿态是否在推杆可收拢范围内。核验前保持 `release_enabled: false`。

## 选择降落方式

`config/local/mission.yaml` 顶层的 `autoland` 默认为 `true`。两种方式共用航线、四码锁定、位置对准和 `SETTLE` 检查。`release_enabled` 独立控制投放。

- **`true`** 沿用 `/uav_ctrl/land`，由 PX4 AUTO.LAND 完成末段并上锁。任务等待降落受理、底座 `LANDED`、飞控 `ON_GROUND` 和 `armed=false`。
- **`false`** 适用于希望避开主动切入 AUTO.LAND 的机型。任务保持 OFFBOARD，通过底座暂停、恢复后切换到 `VEL_CTRL`。进入 `TOUCHDOWN`，低速修正水平偏差，垂直速度按 `approach.touchdown_speed_mps` 向下，偏航角速度为零。若水平偏差超过 `pause_xy_m` 则暂停降高。超时、失去控制权或定位异常会中止，飞手需核对状态。此设置不会关闭底座和飞控自身的保护。

旧飞控配置示例如下。修改原有键，保留其余参数。关闭自动降落时必须显式给出高度上限。

```yaml
autoland: false
disarm_height_m: 0.21
```

**高度基准。** 当前 `base_link` 地图 Z 减去本轮锁定码面的地图 Z。按实测机脚接触平面至飞控约 18 cm，先预留 3 cm 估计误差，得到 21 cm 上限。码面若与机脚接触平面有高差，要按静置时实测值调整。不能直接填相机安装高度、脚底净空或机库高度。上限须大于 0、至多 0.35 m 且不超过 `release.landed_max_height_m`。

**上锁条件。** 高度达到阈值时若仍为 `IN_AIR`，继续受控下降。只有开始向下发送速度指令后收到新鲜的 `ON_GROUND`，相对高度在 0 至上限之间，位置、速度、倾角和控制权等也通过复核，才通过 `/mavros/cmd/arming` 请求一次 `value=false`。7 cm 水平容差用于进入末段。已触地后不再要求回到空中对准精度，仍核验推杆收拢范围、三维速度 ≤0.12 m/s、倾角 ≤10° 等条件。不发送强制停桨或飞行终止指令。上锁请求不重发，未确认成功或出现非预期上锁时禁止投放。仅本轮请求成功才接受底座 `DISARMED`，还须收到新的飞控和地面确认，才进入等待或完成。

**验证旧固件。** 先用 `release_enabled: false` 核验，检查 `/mavros/extended_state`、上锁服务、实际着地高度和控制器状态。应确认旧固件在 OFFBOARD 速度控制下能判定触地。示例末段速度 0.30 m/s 仅用于末段，和位置引导的 0.14 m/s 分开。本次 [PX4 仿真版本的检测逻辑](https://github.com/PX4/PX4-Autopilot/blob/8e658a6e2d9a48dd5ad67053b5bd0dae894dd919/src/modules/land_detector/MulticopterLandDetector.cpp#L222-L239) 会检查下降速度指令。不要假设所有旧固件或机体参数相同。对照 [PX4 着陆检测](https://docs.px4.io/main/en/advanced_config/land_detector) 与 [MAVLink 上锁命令](https://mavlink.io/en/messages/common.html#MAV_CMD_COMPONENT_ARM_DISARM) 核验。未收到触地信号时，程序不会仅凭高度停桨。

关闭 `autoland` 时，航点超时也不会由本任务请求 LAND。若飞控仍解锁，保留通信并按现场接管方案处置。启用投放的两种降落方式都保留锁桨后等待、状态复核和仅发一次的舵机命令。

## 选择是否投放

`config/local/mission.yaml` 顶层的 `release_enabled` 同时控制舵机启动和投放。必须显式填写布尔值。

| 配置 | 实机启动 | 正常着地上锁后 |
|---|---|---|
| `false` | 不读取舵机档案，不启动串口桥，不注册舵机命令或 ACK，按机体原点对准 | 直接完成 |
| `true` | 从所选机体读取舵机档案，启动串口桥，等待唯一的命令接收端和回执发布端 | 等待推杆，发送一次命令，等待同 ID 的 ACK |

**关闭投放仍会真实飞行。** 两种模式都要核验相机、定位、航线、控制权和落地上锁。`release` 中的收拢半径、反弹和着地高度限制仍参与落地检查。平台自行控制推杆，inlet 仅计时。

实机只读取底座的 `config/vehicles/<机体>/servo/servo.yaml`。旧机体缺少该目录时，在底座运行一次 `python3 scripts/vehicle.py init-servo config/vehicles/uav_360`。按实测填写后用 `python3 scripts/vehicle.py servo config/vehicles/uav_360` 验证。新建档案中的空偏移和通道 -1 会被拒绝。

| 底座字段 | 用途 |
|---|---|
| `port`、`baud` | 舵机板串口和波特率，不能与飞控共用 |
| `position_flu_m` | 投放口相对机体原点的实测前、左、上三轴偏移，单位 m |
| `idle_deg`、`channel`、`open_deg` | 一次写入全部 3 或 6 路。复制待机角数组，只把从 0 起算的投放通道替换为打开角 |
| `closed_deg` | 底座档案的关闭角，必须与打开角不同。本任务不会自动发送关闭或复位命令 |
| `ack_timeout_s` | 等待板端 ID 回执的时限。超时不重发，回执只证明固件写入 |

仿真开启投放时只读底座的 `src/uav_servo/config/simulation.yaml`，端口必须为 `simulated`。本轮副本在 `logs/sitl_*/servo.yaml`，不会读取机体实测串口。

## 机体配置和启动顺序

在新项目内将实机文件放入本地目录，和仿真样例分开保存。先核对机体的电子围栏和接管方式。

```bash
cd ~/uav_inlet_ws
bash init_local_config.sh --show
```

1. 在 `config/local/waypoints.yaml` 填写场地航点，让末点镜头朝向孔心。实机示例假设孔心 (1.5, 2)，飞控参考点在该点后方 0.09 m。用实测的码面 map Z 加约 1.50 m 算取景高度，按实际地图原点、围栏和净空核对全程。若使用 `takeoff`，相对量由底座的 `relative_*` 决定。视觉速度始终为 map 坐标。
2. 在 `config/local/mission.yaml` 填写相机允许的高度范围、航向、控制速度、容差及站号。用推杆收拢能力扣除余量后设置 `release.capture_radius_m`。按实际起落架和进料口平面高差设置 `landed_max_height_m`。实测最慢校位时间并留余量，设置 `post_disarm_delay_s`。当前没有推杆反馈，卡滞不能靠计时发现。
3. 启用投放时，使用底座 `uav_servo/firmware` 下匹配 3 路或 6 路的固件。先拆桨、断开负载，核对固件上电 90° 姿态、机械限位、供电、串口和通道顺序。可用底座 `servo_test_3ch.py` 或 `servo_test_6ch.py` 单独台架检查，退出测试工具后才能运行任务。在底座舵机档案填写所有待机角和投放通道。
4. 确认飞控降落和自动上锁配置，检查 `/mavros/extended_state` 确实报告着陆状态。参阅 [PX4 多旋翼降落模式](https://docs.px4.io/main/en/flight_modes_mc/land) 和 [MAVLink 着陆状态](https://mavlink.io/en/messages/common.html#MAV_LANDED_STATE)。inlet 不主动解锁实机，也不强制上锁。飞手保留模式开关和接管能力，核实 [Offboard 失联行为](https://docs.px4.io/main/en/flight_modes/offboard)。
5. 拆桨、卸载后先用视觉测试和底座工具核实相机、定位、控制器及机构。退出这些独立测试进程。只有完成实机核验后，才在本地配置将 `physical_verified` 设为 true。

### 一键启动实机

从 inlet 目录启动。不要先单独运行底座、相机或舵机脚本。

```bash
cd ~/uav_inlet_ws
bash start_physical.sh --check
bash start_physical.sh
```

可加 `--vehicle config/vehicles/uav_360` 临时指定机体，`--rviz` 显示底座定位。也可用 `--config`、`--waypoints`、`--board`、`--sensors` 覆盖入口配置文件。配置修改后需重启本轮程序。

1. 本地预检机体、相机标定、码板、任务、航线和可选舵机档案。入口会检查相机、任务和 ROS 节点占用。
2. 调用底座的 `start_physical.sh --vehicle ...`，由底座启动 MAVROS、Livox、FAST-LIO、定位桥和唯一的控制器。注册控制接口后启动相机、飞行识别及可选串口桥。
3. 任务进入 `WAIT`。保持上锁，等到 **`[inlet] 系统就绪，等待遥控器解锁并切入 OFFBOARD`**。此时已收到新鲜的飞控、地面状态、map 位姿、速度、相机观测和控制器消息。起点无需看见二维码。设备持续就绪且飞控处于地面上锁状态时，等待飞手的时间不消耗启动超时。若首次就绪前已解锁，任务拒绝接管。
4. 飞手确认可以执行任务后用遥控器解锁并切入 OFFBOARD。待控制器进入 `HOVER`、`ready=true` 且连接和实时数据满足要求后才发布首个航点。`sim_auto_start` 只影响仿真。
5. 每次运行对应一轮任务。上锁完成或任务中止时，入口先结束本轮任务与传感器，再请求底座核实飞控状态。底座在确认最新上锁状态后才依次停止控制器、定位和通信。确认所有程序退出后，下一轮从 inlet 重新执行同一条命令。

## 观察与处置

| 接口 | 用途 |
|---|---|
| `/usb_cam/image_raw`、`/usb_cam/camera_info` | 同帧同时间戳，标定与分辨率必须一致 |
| `/mavros/local_position/pose`、`velocity_local` | 位置姿态、稳定速度，图像时间用前后位姿插值，间隔最长 0.12 秒 |
| `/inlet/observation` | 进入 `TRACK` 后停止发布。`inlet_vision/InletObservation`，`framing_valid` 和 `framing_xy` 仅用于居中。`valid` 单独指示普通定位结果可用。两码时可以前者为真、后者为假。掩码 U=1、D=2、L=4、R=8 |
| `/inlet/debug_image` | 进入 `TRACK` 后画面停止更新，可切到 `/usb_cam/image_raw` 观察下降。锁定前有订阅者时输出状态栏、已读码、相机主点与进料口圈。画面内橙色问号表示推测的缺码位置，不计入实测码数。图像及标定不可用时查看节点日志 |
| `/inlet/phase` | WAIT → ROUTE → VISUAL → 可选 COARSE → TRACK → 仅备用方式有 TOUCHDOWN → LANDING → 可选 DELAY、ACK → COMPLETE。控制接口切换时会经过 PAUSING、RESUMING |
| `/uav_ctrl/cmd_vel`、`/mavros/cmd/arming` | 速度用于水平取景与 OFFBOARD 末段。上锁服务仅在备用方式的触地联锁通过后调用 |
| `/uav_ctrl/cmd_pose_ref` | `geometry_msgs/PoseStamped`，连续地图位置参考。该接口的全零四元数表示不指定航向。普通航点 `cmd_pose` 保留原有全零四元数约定 |
| `/uav_ctrl/state`、`ready`、`arrived` | 结合四种带时间戳回执判断当前权限和稳定状态 |
| `/mavros/state`、`/mavros/extended_state` | 飞控连接、解锁状态、着陆检测 |
| `/uav_servo/command`、`/uav_servo/ack` | 实机舵机全通道命令与 ID 回执。仿真仅用 `/inlet_sim/servo/*` |

任务退出码 0 表示本轮已确认正常着地上锁。启用投放时还表示收到了写入回执。失败或 Ctrl+C 不保证无人机已落地，更不代表已上锁。降落请求超时不能撤回已发出的调用。飞手应确认模式、位置和地面安全，必要时立即接管。不要在飞行中关闭底座。若底座提示保留通信，确认飞控连接正常、已上锁并处置完毕后，在原终端再次按 Ctrl+C 请求检查。每轮飞行使用新的控制器会话。舵机回执超时先人工核实机构和物料，避免重复投放。
