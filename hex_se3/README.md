# hex_se3

SE(3) 键盘标注、轨迹读写、shortcut、CPU/Torch 优化和原版风格可视化。

## 键盘标注初始位姿

在 `config/*.yaml` 中按场景设置：

```yaml
initial_pose:
  xyz: [-0.03, 2.245, 1.603]
  rpy_deg: [88.0, 0.3, -80.0]
```

`xyz` 是机器人原点在世界坐标系中的位置，单位为米；`rpy_deg` 依次为
roll、pitch、yaw，单位为度，旋转矩阵为 `Rz(yaw) @ Ry(pitch) @ Rx(roll)`。
这与终端打印的 `rpy_deg` 使用相同约定，可将打印值填回配置。打印按位置三位、
角度一位小数取整；欧拉角跨越标准范围或处于万向锁时可能显示为等价角度。

```bash
rosrun hex_se3 keyboard_pose_labeler.py --config src/hex_se3/config/blade_block.yaml
# 临时覆盖位置；姿态仍从配置读取
rosrun hex_se3 keyboard_pose_labeler.py --config src/hex_se3/config/blade_block.yaml \
  --xyz 0.1 2.2 1.6
```

`--xyz`、`--rpy-deg` 分别覆盖对应配置字段；未指定时读取 YAML，旧配置缺少字段时
分别回退至上例中的默认数值。每个向量必须包含三个有限数值。
初始姿态构造现使用 SpatialMath 的 `order="zyx"`，与 SciPy 的 `as_euler("xyz")`
打印约定一致；同一组输入角度相较旧版 `order="xyz"` 会产生不同的机器人朝向。

## H5 机器人移动快照

```bash
source devel/setup.zsh
python3 -m hex_se3.full_traj_robot_vis
python3 -m hex_se3.full_traj_robot_vis --h5 data/h5_log/your_recording.h5 --times 0 100 200 300
# 离屏导出后退出；当前 VTK 的离屏模式仍需要有效 DISPLAY 或 Xvfb
python3 -m hex_se3.full_traj_robot_vis --off-screen
```

也可直接运行 `src/hex_se3/src/hex_se3/full_traj_robot_vis.py`；catkin 构建后提供
`rosrun hex_se3 full_traj_robot_vis.py`。导入模块不会读取文件或创建窗口。
配置集中在模块顶部。默认在同一场景叠加相对首次 RUNNING 的
`0,100,200,300,400,500 s` 六个快照。
`SWING_LEGS_BY_SNAPSHOT={2:['rf'],5:['lb']}` 按时间列表的 0-based 序号选腿。
300 s 附近处于控制停顿，因此默认用 500 s 展示 lb；若选定腿在支撑，跳过该条摆动曲线。

实体模型按 URDF joint/visual 变换加载 STL、颜色、缩放和视觉几何，使用同步后的真实
机身位姿、电机关节角和 foot 舵机角，不加载体素或重新规划。未记录的
`ball1/ball2/suck` 被动角按零角近似，不能精确还原吸盘的被动倾斜；前三个电机关节
决定的 foot 关节原点不受此近似影响。无效、超时、暂停/reset 跨段的反馈不用于快照，
跳过原因会打印并保存；全部无效时报错。

橙色线为 H5 `reference_path` 指向的输入 JSON Bézier 路径，蓝色线为实际机身轨迹，
按 `FRAME_TIME_STEP_S` 绘制 RGB 姿态坐标轴。落脚点取 `planning/landing_world`，按腿去重着色。
选定摆动区间中，实线为反馈 FK 足端轨迹，虚线根据轨迹版本、执行索引和同一行目标机身
位姿恢复规划足端世界坐标，不把整条 B 系曲线固定在某个快照上。
足端点为 `l_<leg>_foot` 关节原点。轨迹在无效样本、暂停/reset 或大时间间断处断开。

鼠标旋转/缩放，按 `S` 保存当前视角，关闭窗口时也会保存。默认输出至
`data/recording_visualization/<H5文件名>/`：`full_traj_snapshots.png` 和 `snapshots.json`。
JSON 包含请求/实际时刻、同步时间戳、机身位姿、关节角、相机、被动关节近似说明，以及
选定摆动轨迹的世界坐标。`--output-dir` 可指定输出目录。灯光、PBR、材质、相机、图层均可调整。
默认使用明亮的 Phong 材质、环境补光及跟随相机的灯光。STL 合并重合顶点后重算法线，
按 `SMOOTH_FEATURE_ANGLE` 平滑曲面并保留机械锐边，不移动网格表面。
`ROBOT_AMBIENT` 和 `CAMERA_LIGHT_INTENSITY` 控制暗部亮度；有环境反射需求时可开启 `ENABLE_PBR`。
当前 VTK 9.3 阴影 pass 与轨迹线/点混合场景存在 shader 兼容问题，`ENABLE_SHADOWS` 默认关闭。

使用参考实物的分部件配色模型，可显式指定独立的 colored URDF：

```bash
python3 -m hex_se3.full_traj_robot_vis --off-screen \
  --urdf src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.urdf \
  --output-dir data/recording_visualization/colored
```

查看器读取 URDF 顶部的共享材质，`MATERIAL_STYLES` 为银色支架、黑色电机等设置不同高光参数。
配色在 `hex_all_magnetic_colored.xacro` 中修改后重新生成 URDF；默认仍使用 H5 记录的模型路径。

```bash
python3 -m unittest discover -s src/hex_se3/tests -v
```

在工作空间根目录执行，先 `source devel/setup.bash`。示例轨迹位于
`src/hex_se3/data/trajectories/`，安装时随 hex_se3 一起安装。

```bash
# 原版多位姿静态场景，默认展示 5 个 teleop 位姿
rosrun hex_se3 se3_static_vis.py

# 多路径；每条路径显示所选来源的位姿
rosrun hex_se3 se3_static_vis.py --path \
  src/hex_se3/data/trajectories/shortcut_initial_se3_path_20261105_173348.json \
  src/hex_se3/data/trajectories/optimized_cma_es_torch_path_20261105_183455_665425.json \
  --source waypoints --indices 0 1

# 动画（原版默认 5 倍速度）
rosrun hex_se3 se3_animation_vis.py --path \
  src/hex_se3/data/trajectories/optimized_cma_es_torch_path_20261105_183455_665425.json

# 通用入口：直接调用两个查看器，默认 1 倍速度
rosrun hex_se3 view_path.py --mode static --source teleop --indices 0 1 2 3 4 \
  --path src/hex_se3/data/trajectories/feasibility_teleop_demo_20261105_220311.json
```

三个入口均支持 `--config` 指定场景 YAML，默认使用本包的 complex_surface4 配置。
静态模块顶部保留原版逐路径样式、位姿来源和索引、图层开关及固定相机配置；
默认隐藏路径线、标签和路径坐标轴，保留原版显示效果。

动画按键：Space 播放/暂停，左右箭头或 N/B 单步，R 重置，C 切换 Dense/Bezier，
F 跟随相机，L 切换可行落脚点，+/- 速度，H 帮助，Q/Esc 关闭。
Teleop 轨迹每个位姿间隔按 1 秒播放，不提供 Bezier 切换。
`view_path --stride` 是 `--landing-stride` 的兼容别名，仅控制背景落脚点采样。
