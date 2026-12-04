## 六足 climb 的 C++ 实现

六足 climb 默认使用 `runner_node_cpp`，控制循环、分段初始化、专家和运动学均在
C++ 内完成，矩阵计算使用 Eigen。Python 实现保留用于对照；`quad_climb` 和 `complex`
默认仍使用 Python。两种实现使用相同的话题、服务、YAML 配置和仿真初态文件。

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release -j2
source devel/setup.zsh
roslaunch hex_runner runner.launch mode:=climb
# 切回 Python；real.launch 和 sim.launch 也支持这个参数。
roslaunch hex_runner runner.launch mode:=climb implementation:=python
```

仿真相机窗口使用 Qt 版 `rqt_image_view`，由 `sim.launch` 的 `show_camera` 参数控制：complex 默认打开，其他模式默认关闭。
机器人模型统一由 `config/<模式>.yaml` 中的 `robot_urdf` 选择。runner 将路径写入自动生成的
`to_sim_info.yaml`，Isaac Gym 从该文件读取同一模型；后端 YAML 不再重复配置 `asset.robot_urdf`。
切换普通版、彩色版或四足模型后，重新启动 runner/仿真；不要手改 `to_sim_info.yaml`。
例如 `roslaunch hex_runner sim.launch mode:=complex show_camera:=false` 关闭相机窗口。
`headless:=true` 始终不打开窗口；相机本身是否渲染和发布由后端 YAML 的 `follow_camera.enabled` 控制。

在 `config/climb.yaml` 中选择工况，修改后重启 runner：

```yaml
operating_mode: suspended  # 默认；切换为 ground 使用地面受力判定
```

| 行为 | suspended | ground |
| --- | --- | --- |
| LIFT 前馈 | 零 | 零 |
| MOVE_TARGET / WAIT_ATTACH 前馈 | 零 | 根据预设初始支撑组计算 |
| 正常运动前馈 | 零 | 根据当前支撑组计算 |
| 落地判定 | 测量足端高度 | 连续压力及低法向速度 |

前馈交接和支撑组切换共用 `expert_parameters.torque_blend_time`；零力矩和失能立即执行。
初始化插值每个控制 tick 发布，不等待新电机样本；正常运动保留新电机样本门控。
`joint_position_gain` 在共用配置中显式设置为当前值 40，两个实现使用同一增益。
诊断中通过 `implementation`、`operating_mode` 确认实际运行版本和工况。

新增构建依赖为 Eigen、TinyXML2、yaml-cpp、JsonCpp、roscpp 和 roslib，可通过工作空间的
`rosdep install --from-paths src --ignore-src -r -y` 安装声明的依赖。模型及算法库导出头文件
和 catkin 库，无 Python 绑定依赖；C++ runner 仅支持六足 climb，其他模式显式选择 C++ 会报错。

本机验证（假设备测试使用独立 localhost Master，不连接硬件）：

```bash
python3 -m unittest discover -s src/hex_runner/tests -p test_cpp_migration.py -v
catkin_make run_tests_hex_runner_gtest_test_hex_runner_core -j2
python3 src/hex_runner/scripts/test_initialization_ros.py --implementation cpp --backend fake --report /tmp/cpp_init.json
python3 src/hex_runner/scripts/test_ros_integration.py --implementation cpp --backend fake --motion-seconds 5 --report /tmp/cpp_ros.json
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 src/hex_runner/scripts/benchmark_cpp.py --bag data/bag/2026-11-20-11-17-57.bag --mode suspended --report /tmp/cpp_benchmark.json
```

性能工具只离线读取输入并比较 Python/C++，不发布控制命令；报告专家计算耗时，不包含网络延迟。
在 Orin 上重新编译并运行相同命令即可获取目标机数据。`hex_cpp_probe` 随启用测试的构建生成，
供数值对照使用，不属于运行时节点。

磁吸接口：`attached_*` 为归一化浮点读数，`enabled_*` 为实际通电状态。runner 原样传递读数，
两个 expert 使用本模式 YAML 的 `expert_parameters.magnetic_attach_above`（默认 0.85）和
`magnetic_release_below`（默认 0.05）作六腿统一判断；中间区不确认吸附或释放，不影响 valid。

## 仿真双窗口录像

`sim.launch` 在非 headless 且打开相机窗口时，默认启动 `hex_window_recorder` 待命，
不会自动录像。先调整 Isaac Gym viewer 的视角以及两个窗口的大小、位置，再调用服务：

```bash
roslaunch hex_runner sim.launch mode:=complex
# 在另一个已 source 工作区的终端中操作：
rosservice call /hex/video_recording/set "data: true"
rosservice call /hex/video_recording/set "data: false"
```

服务类型是 `std_srvs/SetBool`：true 同时开始两路，false 停止并等待 MP4 保存完成。
响应的 `success` 和 `message` 给出结果及文件路径；开始后重复 true 不会另开文件，
停止后重复 false 会返回最近的保存路径。每次重新开始会创建新目录：

```text
${data_root}/videos/日期时间_唯一标识/
  viewer.mp4
  follow_camera.mp4
  viewer.ffmpeg.log
  follow_camera.ffmpeg.log
```

`data_root` 沿用现有参数，默认是工作区的 `data`。可以用
`recording_dir:=/绝对路径` 覆盖整个录像根目录，或用 `recording_fps:=30` 调整目标采集帧率
（当前 `sim.launch` 默认 50，单独 rosrun 默认 25）。编码线程默认自动选择，
可用 `recording_threads:=8` 指定每路编码线程数；单独 rosrun 使用 `_encoding_threads:=8`。
`record_windows:=false` 关闭录像节点；`headless:=true` 不启动它。
其他模式需先启用后端相机，再用 `show_camera:=true` 打开第二个窗口。

两路视频可以独立设置输出分辨率，不必等于窗口或显示器分辨率：

```bash
roslaunch hex_runner sim.launch mode:=complex recording_fps:=30 \
  viewer_video_size:=1920x1080 camera_video_size:=1280x960
```

也可直接修改 `sim.launch` 中这两个 arg 的默认值。默认留空，或设为 `source` 时保持
窗口原始尺寸；显式尺寸需为正偶数的 `宽x高`。输出按比例缩放，居中补黑边，不裁掉画面。
单独运行录像节点时使用 `_viewer_video_size:=1920x1080 _camera_video_size:=1280x960`。
这些参数在录像节点启动时读取，修改后需重启录像节点。

该设置只改变保存视频的尺寸，不移动或缩放实际窗口，也不改变仿真相机的分辨率。
缩小输出可降低颜色转换与编码负载，但 X11 仍先采集整个窗口；若桌面采集本身较慢，
还需手动缩小实际窗口，才能同时减少采集成本。

录像需要 **X11 桌面、可用的 DISPLAY、x11-utils，以及支持 x11grab 和 libx264 的 FFmpeg**。
兼容 Ubuntu 20.04 自带的 FFmpeg 4.2，无需为了 `window_id` 升级。
支持 `window_id` 时直接采集窗口；不支持时自动按开始录制时两个窗口在桌面上的
坐标和大小分别采集区域。服务开始响应和日志中会显示 `capture=window` 或 `capture=region`。
可先检查能力：

```bash
sudo apt install ffmpeg x11-utils
ffmpeg -hide_banner -h demuxer=x11grab  # 无 window_id 也可录制，自动使用固定区域
ffmpeg -hide_banner -encoders          # 输出需包含 libx264
xwininfo -root                        # 确认可访问当前桌面
```

录制的是两个窗口的内容区，包括 rqt 工具栏；不包含桌面窗口边框。使用 H.264 编码、
无音频、隐藏鼠标；奇数尺寸仅补黑边到偶数像素。按现实时间录制，与 `/clock` 无关，
两路共同开始/停止，但不保证逐帧同步。录制期间保持窗口可见、不被遮挡且位置、尺寸固定。
固定区域方式不跟随窗口，也不检查窗口移动或缩放；区域内出现的其他窗口会被录进去。
按窗口 ID 方式中，最小化、关闭或缩小窗口可能导致 FFmpeg 退出。

目标 FPS 不保证实际采集速率。输出保留实际采集时间间隔，采用可变帧率，不靠重复帧补齐
设定的 FPS。高分辨率双路录制需同时承担两路桌面采集、颜色转换和编码；例如
4984×2826 与 2304×4022 的两个窗口，以 50 FPS 采集约需处理 11.7 亿像素/秒。
若仍有卡顿，可先设 `recording_fps:=30`，或缩小窗口以减少采集像素数。
每路日志会记录分辨率、目标 FPS、编码线程设置、实际编码器参数和最后的
`last_progress`（frame/fps/speed/dup_frames/drop_frames），用于区分目标帧率与实际处理速度。

录像节点独立运行，只按桌面窗口标题匹配 Isaac Gym viewer 和 rqt，不查询目标程序的
ROS 节点或 PID。目标窗口可由其他程序独立启动，但必须先打开；录像节点本身不创建它们。
匹配失败或有歧义时会拒绝开始。也可以用显式窗口 ID 录制任意两个窗口，与标题无关。
先运行 `xwininfo` 并点击对应窗口，取得其 Window id，
在开始录制前指定（十六进制 ID 应使用字符串）：

```bash
rosparam set /hex_window_recorder/viewer_window_id '"0x123456"'
rosparam set /hex_window_recorder/camera_window_id '"0x234567"'
```

也可在启动时通过 launch 参数指定：

```bash
roslaunch hex_runner sim.launch mode:=complex \
  viewer_window_id:=0x123456 camera_window_id:=0x234567
```

若想直接写在 `sim.launch` 中，可修改其中两个参数的默认值：

```xml
<arg name="viewer_window_id" default="0x123456"/>
<arg name="camera_window_id" default="0x234567"/>
```

留空时自动按标题匹配。窗口关闭重建后 ID 可能改变，需重新获取；ID 适合指定已打开的窗口，
不适合作为每次启动新窗口时的固定标识。已有录像节点运行时，也可继续用上面的 `rosparam set`
在开始录制前更新 ID，无需重启节点。

启动成功要求两路都已输出视频帧。任一路异常退出时会结束另一路，保留文件与日志并报错。
停止时正常封装 MP4；超时会升级信号清理进程并返回失败，视频可能不完整。
正常退出 roslaunch 也会尝试保存；SIGKILL、断电等强制中断不保证文件完整。
录像错误不停止仿真或控制节点，现有 complex H5 记录独立运行。

自动测试不需要桌面或 Isaac Gym：

```bash
python3 -m unittest discover -s src/hex_runner/tests -p test_window_recording.py -v
```

已安装 FFmpeg/ffprobe 时还会用生成的测试图像验证真实 MP4 编码、奇数尺寸补边和保存，
否则跳过该项。实际窗口采集仍需在桌面中手动验收。

## complex H5 记录

complex 仿真和实物共用记录功能，默认启用；可在 YAML 中设置
`recording: {enabled: false}` 关闭。其他专家不会创建记录文件。
依赖 `python3-h5py`（可通过 `rosdep install --from-paths src --ignore-src -y` 安装项目依赖）。
从节点启动到退出，一次运行生成一份 `${data_root}/h5_log/complex_时间_唯一标识.h5`；
`data_root` 默认是工作区的 `data`，也可使用 launch 的 `data_root` 参数指定。
reset 不分文件，暂停、失能和故障仍继续记录。

`feedback/{pose,motor,servo,magnetic}` 按消息到达保存源 ROS 时间戳 `stamp_ns`、
主机单调接收时间 `received_ns`、有效标记和原始反馈。
pose 保存世界系位置和 xyzw 四元数；motor 保存位置、传感器速度和力矩；
servo 保存角度；magnetic 保存吸附比例和使能。不会差分推算机身速度。
反馈未到达时对应数据集为空；无效数据仍保存，但 `valid=false`，不可当成有效测量。

`runner` 按控制周期保存状态、初始化阶段、reset/compute 计数、失能/吸附关闭标记和故障原因；
`planning` 保存规划落脚点 `landing_leg` / `landing_world`、支撑标记 `stance`、
六腿 `trajectory_index` / `trajectory_id`、`body_trajectory_id` 和摆动规划失败信息。
`stance=true` 为支撑腿，false 为摆动腿。规划信息与传感器测量分组保存。

`trajectories/feet` 与 `trajectories/body` 为轨迹版本表，含 `id, offset, length, received_ns`，
feet 表额外含 `leg`。用 offset 和 length 从 `feet_points` / `body_points` 切片重建整条轨迹；
长度为零表示轨迹清空。相同轨迹不重复保存，单腿内容变化独立产生新版本。
feet_points 为各腿基坐标系 B 下的 `(N,3)` 点，body_points 为世界系下的 `(N,4,4)` 机身位姿。
轨迹采样间隔见文件属性 `trajectory_dt`；腿顺序、配置、单位和坐标系也在属性中。

H5 单独线程分块追加，每秒 flush，正常退出会排空队列并关闭。
文件属性 `normal_close=true, incomplete=false` 表示正常完成；强制结束进程可能丢失最近尚未刷新的数据，
不保证文件可恢复。队列溢出、路径不可写或写盘失败会打印红色错误并停止记录，控制继续运行；
能继续写入文件时保存错误和 `incomplete=true`。记录线程不执行机器人控制。

## 感知输入

climb 固定配置 `pose_source: gravity`，订阅 `/hex/perception/gravity`：
`std_msgs/Float64MultiArray.data = [gx, gy, gz]`，表示机身坐标系指向物理下方的单位向量。
runner 校验长度、有限性与非零性，并归一化；不构造 SE3 或虚构平移。
expert 将单位方向乘以 9.81 m/s² 计算重力补偿。

complex 固定配置 `pose_source: se3`，订阅 `/hex/perception/pose`：
`geometry_msgs/PoseStamped`，frame_id=`world`，描述机身在世界中的完整位姿。
位置单位 m，姿态为单位四元数 xyzw。complex 不依赖重力 topic。
旧 `pose_source: imu` 与 `/hex/perception/imu` 接口已移除。

两种模式均要求电机、舵机、磁吸及本模式感知反馈有效且新鲜。
无效方向或超时沿用现有状态机：未初始化时等待，初始化后进入 FAULT 并保持上次输出；
不自动失能或释放磁铁。无 Header 的重力消息采用主机接收时间计算新鲜度，
发布端只发布新的有效四元数结果，不周期重发旧结果。

## 启动

IMU 独立启动（不启动执行器）：

```bash
roslaunch perception imu.launch
```

串口、频率、IMU 到机身旋转矩阵配置见 `perception/config/imu.yaml`。
设备波特率由用户设置，必须与 YAML 一致；默认 115200、100 Hz。
接入实机总 launch 时，设置已有的 `perception_launch` 参数为 `perception/launch/imu.launch` 的绝对路径。
自定义配置可单独启动 IMU，再启动 runner；避免同时运行两个串口读取节点。

仿真仍使用 `roslaunch hex_runner sim.launch mode:=climb`，模拟后端发布相同的重力方向接口。
`initial_state.pose` 仍用于定义仿真初态，不是 climb 的运行时输入。

假设备集成回归（均启动隔离的 ROS master，不访问真实执行器）：

```bash
python3 src/hex_runner/scripts/test_ros_integration.py --backend fake --mode climb
python3 src/hex_runner/scripts/test_ros_integration.py --backend fake --mode complex
```

## 排查 climb 摆腿不落地

climb 诊断提供 leg_names、swing_reached、contact_count、estimated_contact_force、
normal_foot_velocity、foot_target_leg、foot_measured_leg、workspace_ok、clearance_ok。
这些数组按 leg_names 对应；位置和法向速度均在各腿局部系，单位 m、m/s，力单位 N。
正常接触需连续受压且法向运动接近停止；仅看到负等效力不能认定脚已接触地面。
抬腿到位以实测位置确认；下降阶段保持横向落脚目标，防止高速横向推进导致吸附后反向拖动。
通过模拟后端的 contact_force_norm 和 adhesion_force 可进一步区分真实接触、磁吸确认与专家误判。
这些仿真物理量只作诊断，不作为实物专家的额外输入。

横向闭环回归可指定物理速度（测试脚本会转换成 runner 的原始轴值）：

```bash
python3 src/hex_runner/scripts/test_ros_integration.py --backend isaac --mode climb --device cpu \
  --climb-velocity 0 0.4 0 --motion-seconds 30 --min-gait-switches 4
```

实际可用速度还受跟踪增益、关节限位、摩擦和吸附状态影响；一次平面仿真不能替代实物速度标定。

## 初始化与仿真初态文件

目标计算方法和物理过渡独立配置。`method` 选择 Expert 如何计算最终初态，省略时统一为
`set_init`；`staged` 选择 runner 是否执行过渡，省略时统一为 `false`，不由专家类型或方法名推导。
仓库 climb YAML 显式开启过渡；complex YAML 使用 SE3 目标并关闭过渡；四足暂不支持开启过渡，
配置为 `staged: true` 时会在加载阶段报错。

设置 `staged: true` 时，收到 `/hex/runner/reset` 后才执行：
循环发送模式 0、关闭全部磁吸 → 等待新鲜完整反馈并确认全部释放 → 模式 1 插值到
程序内六脚抬起参考位 → 模式 1 插值到配置目标并调用现有专家前馈 →
按 `magnetic_hz` 循环设置配置磁吸 → 确认开启腿吸附、关闭腿释放后进入 READY。
没有完整反馈也允许提交此 reset，等待阶段仅发送模式 0 和磁吸关闭命令，不发送舵机目标。
首次反馈等待及吸附等待持续到满足条件；运动期间反馈失效则进入 FAULT。
初始化中拒绝运动指令，失能或释放磁吸可中断；恢复需重新 reset。

```yaml
initialization:
  method: set_init  # complex 也可以选择 set_init_by_se3
  staged: true     # false 直接应用最终目标；true 执行过渡
```

complex 的 `set_init` 和 `set_init_by_se3` 都可独立设置 staged。
`prepare_initialization()` 每次 reset 只准备一次目标，过渡结束由 `finish_initialization()`
提交缓存的最终状态并保留前馈，不会再次选点或求解。`staged: false` 时直接应用准备结果并进入 READY。

complex 选择 `set_init` 时，在现有机身 pose/waypoint_index、分组和 IK 分支之外，
手动目标复用 climb 的 `initial_state.mode: joints` 加 `q`，或 `mode: feet` 加 `frame: leg`、`feet`。
每腿字段按 lb/lf/lm/rb/rf/rm 命名；关节目标指定 thigh/knee/ankle，foot 角由专家计算。
示例（其他 initial_state 字段仍需提供）：

```yaml
initial_state:
  mode: feet
  frame: leg
  feet:
    lb: {x: 0.18, y: 0.08, z: -0.08}
    lf: {x: 0.18, y: -0.08, z: -0.08}
    lm: {x: 0.19, y: 0, z: -0.02}
    rb: {x: 0.18, y: -0.08, z: -0.02}
    rf: {x: 0.18, y: 0.08, z: -0.02}
    rm: {x: 0.19, y: 0, z: -0.08}
```

抬脚参考位内设于程序：四角腿局部坐标 x=0.18、y=±0.08、z=0.04 m，中腿为
(0.19,0,0.04) m。按当前 IK 分支求解，不从 YAML 读取。
插值为五次平滑曲线，速度及到位阈值由 `StagedInitialization` 的常量配置。
进入插值后按 `control_dt` 每个控制 tick 推进并发布电机、舵机目标，不等待新电机样本；
每段结束需实测电机和舵机误差连续 10 个控制 tick 满足到位阈值。
零力矩命令发出后仍先等待新电机样本；反馈有效性及超时检查继续生效。
地面模式的第二段按专家配置的初始步态和吸附目标计算前馈，悬空模式输出零前馈；实际磁吸命令仍保持关闭，
到达目标后才开启。无支撑目标时 climb 的现有前馈可能为零，不额外新增补偿算法。
诊断包含 initialization_stage、initialization_waiting_reason、initialization_waiting_legs、
initialization_motor_error 和 initialization_servo_error；reset_count 在成功完成时才增加。
四足保留直接初始化，complex 的 SetInitBySE3 函数内部逻辑不变。所有目标控制使用模式 1，
ROS 电机模式 2 已删除；模式 0 为零力矩，模式 -1 为失能。

runner 只解析 YAML 参数，直接创建 `ExpertComplex(...)` 或 `ExpertClimb(...)`。
Expert 在创建时完成模型加载和初态计算；complex 还加载唯一一套 voxel 与参考路径。
Adapter 不单独保存路径或环境，规划和完成判断使用 Expert 内部状态。
complex 的 `expert_parameters.env_voxel_scale` 会传给 `HexState`，必须与环境缓存的构建分辨率一致；
默认 0.01 m，当前船体缓存使用 1.0 m。该数值不放入只用于解析文件路径的 `resources`。
complex 继续保持配置的 IK 分支，按环境可行性和表面法向生成初始支撑落脚点与 foot 角度。
climb 的 joints/feet 配置由对应 Expert 求解。

runner 创建 Expert 后写入 `config/to_sim_info.yaml`，其中包括机身位姿、六腿关节角、
磁吸状态、电机/舵机使能和世界坐标参考路径。可用 `to_sim_info:=/path/to/file.yaml` 覆盖。
这是运行生成的普通 YAML，不需要手工填写；没有启动标识、版本、轮询或文件校验协议。

```bash
# 一条命令：先创建 Expert 并写文件，再启动仿真。
roslaunch hex_runner sim.launch mode:=complex headless:=true

# 也可以分开启动：先 runner，确认 HEX_RUNNER_INITIALIZED 后再启动 backend。
roslaunch hex_runner runner.launch mode:=complex
roslaunch hex_isaacgym backend.launch \
  config:=$PWD/src/hex_isaacgym/config/complex_surface4.yaml
```

`sim.launch` 的启动脚本转发 runner 输出，收到 `HEX_RUNNER_INITIALIZED` 后才启动 sim；
runner 初始化失败则不创建仿真。不靠旧文件是否存在判断就绪，也不轮询文件。
两个模式使用同样的文件接口。`data_root` 只交给 runner/Expert；sim 不读取 voxel 或原始轨迹文件。
sim 从该文件获取路径绘制数据，原 `/hex/reference_path` topic 已删除。

收到 reset 前，runner 不发送执行器命令。runner reset 复用 Expert 的模型和缓存，
SetInitBySE3/四足直接初始化后写文件并发送一次电机（option=1）与舵机目标；READY 阶段全部 foot 舵机使能，RUNNING 后恢复步态使能规则。
分段初始化的插值和等待吸附阶段每个控制 tick 发布电机、舵机目标（电机 option=1）。
直接 reset 成功、每次专家成功 compute 或 disable_actuators 时也各发送一次。
空闲、暂停、完成、故障及正常运动中没有新电机反馈的 tick 不重复发送缓存目标；磁吸继续按 magnetic_hz 发布。
sim 物理 reset 重新读取文件并恢复初态和绘制路径。两种 reset 独立，不因文件修改自动重置物理机器人。
操作时先暂停控制，再完成需要的 runner 初始化文件更新，最后触发 sim reset；不要同时重写和读取该文件。
单独启动 sim 时，文件不存在或无法读取会直接报错退出。

## complex 初始位姿

可以用 `initial_state.waypoint_index: 0` 选择 `resources.se3_path` 中的原始路标点，
索引从 0 开始，同时取得位置和朝向，不受 dense 加密点数量影响。
runner 只传递索引；ExpertComplex 在轨迹加载后解析它。reset 使用相同选择，
仿真初态导出使用专家成功初始化的实际位姿。参考路径不会被裁剪。

```yaml
initial_state:
  waypoint_index: 0
  # 其余 groups、stance_group、ik_branch、magnetic、servo_enabled 保持原配置
```

也可以继续手写位姿，`pose` 与 `waypoint_index` 必须且只能提供一个：

```yaml
initial_state:
  pose:
    position: {x: 2.3104510167678747, y: 4.4763037345614, z: 0.18266166870934133}
    orientation: {x: 0.00008323880732471449, y: 0.10452843012500451, z: 0.9945215800370322, w: 0.0007919643604078812}
  # 其余初态字段保持原配置
```

`waypoint_index` 仅用于 complex，必须为非负整数；越界或所选位姿无法完成环境／IK
初始化时直接报错，不自动换点。climb 继续使用 `initial_state.pose`。

## 四足单腿循环攀爬

```bash
source devel/setup.bash
roslaunch hex_runner sim.launch mode:=quad_climb
# 仅运行控制入口：
roslaunch hex_runner runner.launch mode:=quad_climb
```

`config/quad_climb.yaml` 使用四足 URDF，编号固定为
`0=lf、1=lb、2=rf、3=rb`。通过 `initial_state.sequence: [0, 3, 1, 2]`
指定逐腿摆动顺序，从第一项开始循环；四足不再接受 `groups` 或 `stance_group`。
六足 climb、complex 仍使用原有分组配置。

初态四脚均为 stance、磁吸全开，足端高度为 `-stance_height`。
调用 `/hex/runner/reset` 后，向 `/hex/cmd_vel` 发送速度启动：
先等待四脚确认吸附，再释放首腿；释放确认后只有该腿摆动，其余三脚移动。
实测足端到达高点（距离不超过 5 mm）后开启磁吸并下降，下降时摆动腿的平面运动使用反向速度指令，与支撑腿相反。
摆动速度倍率为 2：抬腿回位、下降及摆动腿平面运动加速，支撑腿速度保持原值；抬腿和下降速度上限为 1.2 m/s。
连续受压且法向运动接近停止后确认触地，立即设为 stance，以实测触点重建目标，
四脚共同移动。四脚均确认吸附后再释放下一腿，触地同周期不会直接释放下一腿。
磁吸确认本身不会把空中脚设为 stance。

发送零速度保持目标和循环位置；恢复速度后继续，reset 从首腿重新开始。
诊断增加 `gait_phase`（WAIT_ATTACH、RELEASE、LIFT、DESCEND）、
`swing_leg_index`（启动等待时为 null；其后表示本次选中腿）、
`sequence`、`sequence_index`。`gait_switch_count` 表示实际开始单腿摆动的次数。

ROS 消息保留六腿字段，控制和反馈仅映射四条腿；中腿命令为零或关闭，
中腿无效反馈不阻止四足运行。仿真使用 `quad_plane.yaml`，实机驱动配置仍需单独适配。
舵机使能为 `~gaits`，支撑时被动、摆动时跟踪目标；重力补偿使用当前支撑腿，
保留限幅和平滑。`support_moment_residual_R` 为分配阶段、限幅前的机身系剩余力矩（N·m）。

```bash
python3 src/hex_runner/scripts/test_ros_integration.py --backend fake --mode quad_climb
# 五次开始摆动覆盖 0→3→1→2→0；CPU 运行速度可能低于实时。
python3 src/hex_runner/scripts/test_ros_integration.py --backend isaac --mode quad_climb \
  --device cpu --motion-seconds 180 --min-gait-switches 5
```

### 仿真分析记录（H5 v2）

新记录使用 `schema_version=2`，不兼容旧 H5。complex 模式仍通过原有
`recording.enabled` 开关记录；无需增加配置文件。完整采集需要同时运行更新后的
runner 和 Isaac Gym 后端，再 reset、start，结束后正常退出以排空记录队列。

新增数据：

- `planning/target_pose`、`target_valid`：本周期控制器即时目标机身位姿，
  使用 `follow_path_index` 索引当前 `body_trajectory_id`；不存在目标时无效。
- `planning/{support_normal_world,landing_normal_world}`：原落脚点在世界系中的法向，
  不随机器人转动。未建立落脚点的腿为 NaN。
- `planning/body_plan_id` 和 `planning_events`：每次真实摆动／支撑规划调用的事件，
  含唯一 id、机身规划编号、腿掩码、单调时钟起止时间、耗时、成功状态、失败原因、
  reset 计数及轨迹版本。耗时按整组规划调用计算，包含失败尝试，不是轨迹执行时长。
- `simulation`：源时间、接收时间、仿真时间和 reset 计数；每腿接触力、磁吸力世界系
  向量及磁吸力大小；运行时吸附上限、地形静／动摩擦系数和机器人摩擦系数。
  接触力对 suck/toe/empty 刚体求和；控制器原来的 toe 接触反馈保持原定义。
  向量均为作用在机器人上的力，机器人对环境的净作用力为两向量和的相反数。
- H5 属性 `reference_path`、`reference_path_sha256`：记录所用输入轨迹及内容标识。

`simulation` 经 `/hex/sim/diagnostics` 接入，只供记录，不作为控制反馈。
新增记录沿用异步、有界队列；写盘异常不阻塞控制。

重新采集后，在工作区执行：

```bash
source devel/setup.zsh
python3 src/tools/simulation_res_analysis.py
```

分析参数均位于该脚本顶部：输入路径、执行记录采样步长、IK 分支、前六点数量、时间范围、
吸附上限、摩擦系数，以及线宽、线型、颜色、字体、尺寸、DPI 等。
用 `h5_path` 指定文件；设为 `None` 时选择 `data/h5_log` 中最新 H5。
只接受完整关闭的 v2 记录，并核对必需字段、输入轨迹内容、腿顺序和力上限。
默认分析上限为 300 N、摩擦系数 0.6，必须与本次仿真一致。

路径比较从 `runner_config_file`（默认 `src/hex_runner/config/complex.yaml`）读取
`control_dt`，当前为 0.01 s。按整条轨迹的统一时间网格 `0, dt, 2dt, ...` 采样，
补上精确终点；最后一个间隔可以小于 dt。根据 JSON 中 `bezier_segments` 的累计时长
定位段，令 `u=(t-段开始时间)/段时长`，直接用控制点计算 SE(3) Bézier 位姿，
不使用 `dense_poses` 的时间或位姿进行采样或插值，也不进行速度重定时。
总时长为所有段时长之和；路径曲线横轴仍是 `progress=time_s/总时长`，固定为 0–1。
CSV 同时保存时间、归一化进度和采样序号，summary 保存控制周期、总时长与采样数。

分析结果按 H5 文件名缓存在 `src/tools/cache/<H5 文件名去扩展名>.pkl`，包括路径比较、
实际执行的绘图数组和汇总统计。每次运行先读取缓存；命中后直接使用当前绘图设置重绘，
不再读取 H5 内容、加载机器人/环境体素或重新计算指标。首次计算后先保存缓存，再生成图片，
方便反复调整颜色、字体、线型和布局。若缓存只包含一种分析，后续仅补算缺少的另一种。
缓存按文件名复用，不自动比较参数；更换轨迹、控制周期、时间范围、物理参数或计算公式时，
删除该 H5 对应的缓存文件即可重新计算。逐样本明细 CSV 在计算时生成。

输出分成两个目录（脚本顶部可通过独立全局路径变量修改）：

- `data/simulation_analysis/comparsion`：两条规划路径的逐腿体素指标 CSV、可行点数量统计、
  体素比较曲线与数量小提琴图，独立 `summary.json`。`mechanical_margin` 直接查体素缓存，
  不使用 H5 中的实际受力。
- `data/simulation_analysis/simulation_record`：执行力矩、受力、六分量跟踪、规划事件及统计 CSV，
  执行分析 PNG/PDF 和独立 `summary.json`。原始 `torque_Nm` 保留正负号，统计和小提琴图
  使用 `absolute_torque_Nm`；`motor_id` 为驱动节点实际 ID 1–18，H5 中 thigh/knee/ankle
  三列映射到对应电机，不直接当作电机编号。

小提琴宽度表示纵向数值的密度，仅叠加醒目的红色均值菱形和最小至最大范围线、端点横杠，
不显示中位数和四分位区间。方差水平标注在各自最大值横杠上方，重叠标签自动向上错开。
空样本标为 N/A，常量数据画短线。电机横轴只显示腿名和关节名，CSV 保留实际电机 ID。
电机图纵轴为绝对力矩 N·m；规划图纵轴为 ms，CSV `planning_statistics_ms.csv` 的方差单位
为 ms²，而汇总中的规划统计仍以 s、s² 为单位。可行点数量不截断到六个，分别展示每腿沿
Initial、Optimized 整条路径的分布；`selected_count` 仅作为 CSV 中的选点数量诊断。

跟踪图为同一个时间坐标上的双纵轴：左轴位置误差范数（m），右轴 SO(3) 总旋转角误差
（deg），轴标签及刻度与对应曲线同色，图例统一显示。图中不显示规划值、实际值或 Euler
分量误差；CSV 中仍保留六分量及原始位姿。RPY 采用固定轴 XYZ 约定
`R=Rz(yaw)*Ry(pitch)*Rx(roll)`，分段对齐等价欧拉角分支；Euler 分量差不是 SO(3) 总误差。

comparsion 全部六腿曲线，以及执行记录的 normal_force_N、tangential_force_N，采用紧凑
3×2 布局，去掉腿名标题和纵轴字符串，保留刻度并统一横轴说明；初始／优化曲线图例只出现一次。
`collision_margin_m` 为每腿四个碰撞球的平均球面净距，即 `mean(ESDF(球心)-半径)`，
球顺序为 thigh、knee、ankle、ankle_collision。路径比较中再对同一批选中候选取平均；
执行图使用真实关节角和同步后的真实机身位姿，逐球坐标及净距保存在
`simulation_record/collision_spheres.csv`，图表名为 `collision_margin_m.png/pdf`。
该平均值不代表所有球的最小净距。纵轴自动覆盖数据，保留负值和缺失数据断线，
绘制零净距线及 `epsilon_c=0.005 m` 参考线；body_clearance 同样绘制该参考线。
参考线只用于绘图，不改变可行性判定。
净空为身体表面采样点的最小 ESDF 值；不是连续网格之间的精确距离。
可行候选按路径优化器逐点代价选取最好的六个，各指标对同一组候选取平均。
`scoring_reference` 默认 `torch`，统一使用 Torch 优化器阈值比较两条路径；
切换为 `numpy` 使用 NumPy 优化器阈值。当前两者阈值不同，此设置仅影响离线分析实例。
执行误差比较即时机身目标，位置单位 m、姿态误差单位 deg；异步流按主机单调时间对齐，
暂停与 reset 分段，超过同步容差的数据不参与对应指标。

净法向作用力 `Fn` 沿支撑点世界法向，正号表示拉力，切向大小为 `Ft`。
最大承载模型采用 `A=300 N, mu=0.6`：吸附裕量为 `A-max(Fn,0)`，
摩擦裕量为 `mu*max(A-Fn,0)-Ft`，负值表示超过该模型的承载上限。
裕量仅评估有效支撑接触；其余样本为缺失值。


执行受力图 `simulation_record/force_envelope` 将六腿合并到一张承载包络散点图，以不同颜色
区分腿名，承载边界和安全区域只绘制一次：
横轴带符号法向力 Fn（正=拉力），纵轴非负切向力大小 Ft。斜线
`Ft=mu*(A-Fn)` 与法向上限 `Fn=A` 划分允许区域 `Fn<=A, 0<=Ft<=mu*(A-Fn)`；
背景绿色为允许区，红色为区外，每个有效支撑接触样本绘成散点，超限点加红色外圈并保留腿色。
默认参数下边界经过 `(Fn,Ft)=(0,180),(100,120),(300,0)`，散点与边界的纵向差为
当前法向载荷下的切向承载余量。该图替代单独的裕量时间曲线，具体数值仍保留在
`forces.csv`，并新增 `valid_contact` 对应样本的 `admissible` 标记。
