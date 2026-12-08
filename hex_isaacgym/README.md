# hex_isaacgym

仿真查看器可在后端 YAML 中配置相机（complex 使用 `config/complex_surface4.yaml`）：

```yaml
viewer:
  follow_robot: false
  camera_offset: [0.3, -1.2, -0.1]
follow_camera:
  enabled: true
  camera_offset: [0.3, -1.2, -0.1]
  up_vector: [0, 0, 1]
  width: 640
  height: 480
  fps: 25
  horizontal_fov: 75.0  # 度
```

两个 `camera_offset` 均定义在机器人 **R 系**下（单位 m），世界位置为
`p_W + R_WR @ camera_offset`，注视点为 R 原点。旧配置中的 viewer 偏移也改为按 R 系解释。
`viewer.follow_robot: false` 时仅初始化视角，之后可用鼠标自由调整全景；设为 `true` 时持续跟随。
viewer 的默认上方向由仿真的 `up_axis` 决定，当前为世界 Y 轴。跟随相机的 `follow_camera.up_vector` 定义在世界坐标系下，
默认 `[0, 0, 1]`，`[0, -1, 0]` 表示 −Y 朝上，`[-1, 0, 0]` 表示 −X 朝上。
该向量必须包含三个有限数且长度非零，使用时会归一化并投影到成像平面。
视线与上方向平行时，采用与视线最不平行的世界坐标轴作为备用上方向。
相机位置偏移随机器人旋转，上方向保持在世界坐标系中。
相机姿态采用 Isaac Gym 的 OpenGL 约定：局部 +X 向右、+Y 向上、−Z 指向注视点。

`follow_camera` 是独立相机，图像发布到 `/hex/sim/follow_camera/image_raw`，类型为
`sensor_msgs/Image`、编码为 `rgb8`。`fps` 按仿真时间调度，实际显示帧率受仿真速度限制，
且最高为控制频率。图像只展示场景，不包含 viewer 中通过 lines API 绘制的参考路径。
complex 配置默认以 640×480、25 FPS 启用，省略 `follow_camera` 时默认关闭。

窗口由 launch 中的 `show_camera` 参数控制，ROS 仿真节点只负责发布图像。
`hex_runner sim.launch mode:=complex` 默认打开独立 `rqt_image_view` 窗口，其他模式默认关闭；
`hex_isaacgym backend.launch` 默认关闭，可显式传入 `show_camera:=true`。
窗口由 roslaunch 管理，关闭窗口不停止仿真，也不自动重启。它可以先于图像发布启动并等待话题。
窗口使用 Qt 布局，可拖动边框调整大小，图像按比例适配窗口；显示缩放不改变 YAML 中设置的相机输出分辨率。
工具栏的 Original zoom（原始比例）按钮需保持关闭，开启时会将图像显示区域固定为原始像素大小。
`headless:=true` 时不创建 viewer，也不打开图像窗口，但启用的相机仍会渲染并发布图像，
因此仍需可用的图形设备。窗口开关与 YAML 的 `follow_camera.enabled` 独立，查看画面需启用相机。
原 YAML 中的 `show_window` 已移除，修改 YAML 后重启仿真生效。启动示例：

```bash
roslaunch hex_runner sim.launch mode:=complex show_camera:=true
roslaunch hex_runner sim.launch mode:=complex show_camera:=false
# 或按需手动查看已发布的图像：
rosrun rqt_image_view rqt_image_view /hex/sim/follow_camera/image_raw
# 或在 RViz 中添加 Image 面板，选择同一话题。
```

仅查看图像无需 CameraInfo 或 TF；当前不发布相机标定和相机 TF。

独立的单机器人 Isaac Gym 设备后端，不包含专家、路径执行或闭环协调器。
专家和操作入口已迁往 hex_runner，不保留 expert_sim/expert_climb 等旧入口。

```bash
source devel/setup.bash
roslaunch hex_isaacgym backend.launch device:=cpu headless:=true \
  to_sim_info:=$PWD/src/hex_runner/config/to_sim_info.yaml
# 配套控制器与完整用法
roslaunch hex_runner sim.launch mode:=climb
```

订阅 `/hex/motor/command`、`/hex/servo/command`、`/hex/magnetic/command`，
发布对应 state、`/hex/perception/gravity`、`/hex/perception/pose`。
协议与硬件相同，详见 hex_runner/README.md。回调只缓存命令，物理线程独占物理张量。
目标按100Hz实时推进，每次推进4个0.0025秒物理步；不依赖 runner 驱动物理步进。
计算超时不补算追赶；实际速率受设备性能影响，本机GPU管线回归慢于实时，/clock仍按实际物理步递增。

电机支持 option=-1失能、0零力矩、1 MIT，其他模式明确拒绝。
MIT 使用消息的 kp/kd、位置、速度、前馈，扭矩受 URDF 限制。
舵机每腿最终使能为 enable && enable_<leg>；失能腿的 foot 主动力矩为零，
使能腿继续位置 PD；被动关节约束仍按模型执行。
磁吸 attached_* 发布 clip(物理吸附力/最大吸附力, 0, 1)，不回显 enabled_*，不在仿真端进行阈值判定。
正常反馈 valid_* 均为 true；吸附/释放阈值在 runner 各模式配置中设置，由 expert 统一判断。
仿真施加的力与接触力只在 `/hex/sim/diagnostics` 发布，不作为虚构实物传感器输入。
IMU 输出 world 中姿态、body 系角速度和扣除重力后转换至 body 的比力；
reset 后首帧线加速度不可用，协方差首项为-1。完整位姿 frame_id=world，根链为body。

`robot_urdf` 只在 `hex_runner/config/<模式>.yaml` 中配置；普通版、彩色版或四足模型都从这里选择。
runner 将解析后的 URDF 路径写入 `to_sim_info.yaml`，仿真从同一份文件读取模型、初态和参考路径。
后端 YAML（`plane.yaml`、`quad_plane.yaml`、`complex_surface4.yaml`）只配置物理和渲染参数，
不再包含 `asset.robot_urdf`；旧的重复字段会报错提示迁移，需从自定义后端 YAML 中删除。
`to_sim_info.yaml` 默认位于 hex_runner/config 下，由 runner 自动生成，不应手动维护。
组合 sim.launch 先创建 Expert 并生成文件，再启动后端。独立启动前先运行 runner 生成文件。
后端直接读取 YAML，不解析 runner 配置、不求逆解、不创建 Expert 或规划 voxel。
文件不存在、YAML 解析失败或必要字段缺失时报错退出，不等待文件、不使用默认初态。
切换 URDF 后重新启动 runner 和仿真即可；reset 会校验当前文件中的 URDF 与已加载模型一致，
更换模型需重启仿真，不能仅通过 reset 热切换。
直接使用 Python 库时，可构造 `BackendConfig(robot_urdf=路径, ...)`，或通过
`BackendConfig.from_yaml(后端配置, overrides={"robot_urdf": 路径})` 显式传入模型。
参考路径也从文件读取，不再订阅 `/hex/reference_path`。
`/hex/sim/reset` (std_srvs/Trigger) 在物理循环恢复初态并清空执行器和传感器历史，
时间保持递增。操作顺序：暂停步态（complex 用 pause，climb 发零速度）→ 完成 runner reset 的文件更新 → sim reset → 等反馈后恢复控制。
可用 `publish_clock:=true` 发布 /clock；所有外部设备名称均支持 remap/namespace。

纯物理库接口：`reset(InitialState, adhesion_init=None)`、`step(ActuatorCommand)`、`get_state()`、`close()`。
ActuatorCommand 包含目标角、力矩、磁吸、六腿布尔数组 servo_enabled 及电机增益/速度。
servo_enabled 默认六腿全 true，显式传入时必须为 (6,) bool 数组；诊断同样发布该数组。
该接口仅供物理测试使用，runner 不依赖它。
Isaac Gym 必须先于 Torch 导入，loader 负责导入顺序。

```bash
python3 src/hex_isaacgym/scripts/test_backend.py --steps 5 --resets 2 --report /tmp/hex_backend.json
python3 src/hex_isaacgym/scripts/test_reset.py --to-sim-info src/hex_runner/config/to_sim_info.yaml
```

物理 reset 重新读取 to_sim_info.yaml 中的机身矩阵、q 和 magnetic，并更新绘制路径。
这些数据都由 runner 的 Expert 生成，仿真端不重复进行环境初始化。
启动和物理 reset 同时恢复这些目标及使能状态，不使用复位前的最后命令。
初始吸附腿立即恢复 suction_force_max，每腿三个作用点各分担1/3，其余腿为零。
复位当周期先发布恢复后的初态，不推进物理；下周期继续正常步进，仿真时间不回退。

执行器回调直接更新可变的 ActuatorCommand 字段，保留未涉及的通道。回调间使用锁；
物理循环持有同一对象引用，步进中读取到的模式可能更新，但已转换的目标张量通常下一周期更新。

重力 topic 为 `std_msgs/Float64MultiArray`，data 是由实际世界重力投影得到的机身系单位向下向量。
不再发布旧的 sensor_msgs/Imu topic。

仿真内部不保存电机模式。消息 option=1 使用位置、速度、kp/kd/tau 计算力矩；option=-1/0 清零电机增益及前馈力矩，option=2 已移除并被拒绝。舵机仍通过独立使能字段控制。
