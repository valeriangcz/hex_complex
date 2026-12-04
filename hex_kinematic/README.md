# hex_kinematic

C++ 库 `hex_kinematic_cpp` 使用 Eigen，公开头文件为 `hex_kinematic/kinematic.hpp`。
实现正逆运动学、雅可比及二阶导数、阻尼逆解、力估计、坐标变换和 URDF 质量模型；
当前原生控制入口仅覆盖六足。Python 和 Torch 模块保留，不依赖 C++ 绑定。

C++ 的 `Angles` 为 6×4、`JointMatrix` 为 6×3，均按行保存各腿数据；
`Rows3` 用于任意数量的运动学点。单点／方向变换接收 `Vector3d` 和腿索引，
左右腿的旋转及腿根平移与 Python 一致。质量参数在模型加载时缓存，质心计算复用每条腿的旋转。

```cpp
#include <hex_kinematic/kinematic.hpp>
hex_kinematic::Kinematic kin(urdf_path);
Eigen::Vector3d q(0.0, 0.6, -1.9);
auto foot = kin.ForwardKinReturn(q);
auto jacobian = kin.Jacobian(q);
auto branches = kin.InverseKin2Branches(foot);  // valid[0/1] 分别对应 ankle 正／负分支
```

六足机器人正逆运动学、Jacobian、坐标变换和 URDF 质量模型。算法模块不依赖 ROS、地图、PyVista 或 Isaac Gym。

`Kinematic` 的腿顺序固定为 `lb, lf, lm, rb, rf, rm`。需要质量/质心计算时必须显式传入 `hex_all.urdf`。

`ForwardKinCollisionSpheres(joints)` 无须加载 URDF，接收全部腿的前三个关节角
或四个关节角（rad，第四列不参与计算）。每条腿返回四个球心，顺序为
`thigh, knee, ankle, ankle_collision`。Python 使用实例的腿顺序，输入形状为
`(num_legs, 3)` 或 `(num_legs, 4)`；返回字典中的 `centers_B`、`centers_R`
均为 `(num_legs, 4, 3)` 的 float64 数组。C++ 接收 6×3 或 6×4 矩阵，返回
`CollisionSpheresResult`，用 `result.centers_B[leg].row(sphere)` 或
`result.centers_R[leg].row(sphere)` 访问球心。B 为各腿基坐标系，R 为机身坐标系，
位置单位均为 m。

该函数采用当前模型的解析布局：thigh 球心位于 knee 关节原点，knee 球心位于
第二杆段中点，ankle 球心位于 ankle 关节原点，额外 ankle 球心位于第三杆段中点。
自定义杆长时仍使用中点规则；修改 URDF 的碰撞布局不会自动更新该函数。

```python
kin = Kinematic()
spheres = kin.ForwardKinCollisionSpheres(np.zeros((6, 3)))
knee_body = spheres["centers_R"][:, 1, :]  # 六条腿的 knee 碰撞球球心
```

```cpp
hex_kinematic::JointMatrix joints = hex_kinematic::JointMatrix::Zero();
const auto spheres = kin.ForwardKinCollisionSpheres(joints);
const auto knee_body = spheres.centers_R[0].row(1);  // lb 腿
```

## 分部件配色模型

`resources/hex_magnetic/urdf/hex_all_magnetic_colored.xacro` 为独立的配色模型，
对应生成文件为 `hex_all_magnetic_colored.urdf`。参考实物配色：镂空支架和法兰为银色铝材，
机身上下轮廓框板为银色，内侧盖板和侧板为石墨灰，电机外壳、传动齿轮和把手为黑色，
紧固件为钢灰色，磁吸杯为暖灰色。开关圆柱侧壳为深红色，顶盖和安装部分为银色。
颜色在 Xacro 顶部的具名 `material` 中调整。

原 STL 含多个 CAD 部件，因此把三角面按部件划分到 `colored_meshes/` 中的不同材质 STL，
开关同一 CAD 部件内的侧壳与顶盖再按表面位置分组。
每个 link 使用多个 visual；关节、碰撞体、惯量、网格坐标和三角面均保留。
`colored_meshes/manifest.json` 记录部件分组、三角面数量和文件校验值。
原始 Xacro、URDF 和 STL 保留，可继续使用。

在工作空间根目录执行：

```bash
# 修改颜色后重新生成默认的 course 网格版本
xacro src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.xacro \
  -o src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.urdf
# 高精度版本，输出在同一目录以保持相对网格路径有效
xacro src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.xacro mesh_type:=fine \
  -o src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored_fine.urdf
```

Isaac Gym 的 `asset.robot_urdf` 可设置为
`package://hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.urdf`。
保持 `AssetOptions.use_mesh_materials=False`（SDK 默认值），使用 URDF 材质颜色。
Xacro 的 RGBA 可在不同查看器中共享；高光、粗糙度和灯光效果由各查看器设置。

若源 CAD STL 更新，可运行 `python3 src/hex_kinematic/scripts/build_colored_visuals.py`
重新划分两种精度的网格并生成 Xacro、URDF 和清单（依赖 PyVista、NumPy、xacro）。
该脚本按当前 CAD 部件尺寸识别材质；更换 CAD 结构后应复查分类规则及预览。
完整重建时颜色取自脚本的 `PALETTE`，会覆盖生成 Xacro 中的手工调色。
