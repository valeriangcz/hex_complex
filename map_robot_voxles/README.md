# map_robot_voxles

环境点图、ESDF、机器人体素、整机可行性检查及共享 PyVista 场景组件。包名沿用项目约定中的 `voxles` 拼写。

在工作空间根目录 `source devel/setup.bash` 后：

```bash
# 地图独立四视图：无需机器人配置或缓存
rosrun map_robot_voxles view_map_robot.py --mode map \
  --map-config src/map_robot_voxles/config/complex_surface4.yaml

# 机器人完整工作空间：无需地图配置或缓存
rosrun map_robot_voxles view_map_robot.py --mode robot \
  --robot-config src/map_robot_voxles/config/hex_magnetic.yaml

# 整机可行性视图
rosrun map_robot_voxles view_map_robot.py --mode feasibility \
  --map-config src/map_robot_voxles/config/complex_surface4.yaml \
  --robot-config src/map_robot_voxles/config/hex_magnetic.yaml \
  --xyz 0 0 0 --rpy-deg 0 0 0
```

地图显示原始点、落脚表面、非落脚点及边界、叠加及法向四视图。
机器人模式默认完整显示，可用 `--stride 8` 降采样腿部工作空间。
各模式支持 `--off-screen --screenshot /tmp/scene.png`，渲染需要可用的 DISPLAY 或 Xvfb。

构建地图时，配置中的 `point_map.verbose: true` 会显示各阶段的进度与耗时：

```bash
rosrun map_robot_voxles build_map.py --config src/map_robot_voxles/config/ship_hull_block.yaml
```

STL 采样先显示模型面积、间距和目标点数，结束后报告实际点数。采样库不提供中间计数，
因此该阶段只显示开始和完成；法向朝向检查、PCA 法向计算、边缘检测和回退去重显示
已处理点数/总点数。读取、建树、筛选、降采样和保存显示阶段开始、完成及耗时。
CPU 的 STL 包含测试和厚度射线查询每批最多 256 点/条，避免一次创建全部射线的临时数组。
`verbose: false` 关闭这些输出，异常及警告仍保留。需要 Python 包 `tqdm`（ROS 依赖 `python3-tqdm`）。

STL 法向朝向检查可使用 CUDA（船体配置已启用）：

```yaml
point_map:
  mesh_query_device: cuda:0
  mesh_query_batch_size: 65536
```

默认设备为 `cpu`，默认批量为 CPU 256 点、CUDA 65536 点。此选项只加速 STL 法向朝向检查；
CPU 路径的批量上限始终为 256，即使切回 CPU 时保留了 CUDA 的批量配置也不会扩大。
采样、自动厚度检测、PCA 法向、边缘检测及 ESDF 仍采用原来的 CPU 实现。CUDA 模式复用一个
Warp BVH，用双向射线交点的奇偶性判断模型内外；不确定结果按每批 256 点在 CPU 复核。
GPU 每批同步完成后才更新进度，并显示 CPU 复核数量。

当前 ROS/Python 3.8 环境使用可选依赖 `warp-lang==0.10.1`：

```bash
python3 -m pip install 'warp-lang==0.10.1'
```

CPU 构建和 `.npz` 缓存读取不导入 Warp。显式选择 CUDA 时会在大量采样前检查设备、构建 BVH
并执行查询内核；CUDA 不可用、编译或执行失败会直接报错，不会静默退回 CPU。可将配置改为
`mesh_query_device: cpu`，恢复 CPU 路径。无需修改采样间距。

先检查 `nvidia-smi` 能否识别设备，再进行同输入性能/结果对比（不写地图缓存）：

```bash
python3 src/map_robot_voxles/scripts/benchmark_mesh_queries.py \
  --config src/map_robot_voxles/config/ship_hull_block.yaml \
  --device cuda:0 --count 4096 --full --report /tmp/ship_hull_cuda.json
```

报告区分初始化、BVH、首次编译/预检和预热后查询耗时，并记录法向差异、CPU 复核数、
峰值主存及通过进程内 NVML 每 100 ms 采样的显存高水位（不可读时为 null）。
CPU 只比较指定子集，`--full` 另测配置间距下的完整采样集，不运行后续地图构建。
`--device cpu` 可验证相同 Warp 内核，但报告会标为 `cpu_kernel_only`，不代表完成 GPU 验收。

示例轨迹统一位于 `hex_se3/data/trajectories/`，共 5 个原项目 JSON，随 hex_se3 安装。
读取代码可使用 `map_robot_voxles.resources.package_resource` 定位源码或安装后的资源。
