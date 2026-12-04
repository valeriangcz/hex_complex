#!/usr/bin/env python3
"""离线分析两条规划路径与优化路径的仿真执行结果。

先 source devel/setup.zsh，再运行 python3 src/tools/simulation_res_analysis.py。
所有可调参数集中在下面；不读取额外分析配置文件。仅接受 schema_version=2 的完整 H5。
"""
import sys
sys.path.extend(["/home/val/BIH_ws/hex_complex/src/hex_runner/src",
                 "/home/val/BIH_ws/hex_complex/src/hex_kinematic/src",
                 "/home/val/BIH_ws/hex_complex/src/map_robot_voxles/src",
                 "/home/val/BIH_ws/hex_complex/src/hex_se3/src"])
from pathlib import Path
import csv
import hashlib
import json
import math
import pickle
import tempfile
import warnings
import xml.etree.ElementTree as ET

import h5py
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

# ---------- 输入、输出路径（相对本工作区；也可以直接写绝对路径） ----------
workspace_root = Path(__file__).resolve().parents[2]
runner_config_file = workspace_root / 'src/hex_runner/config/complex.yaml'
initial_path = workspace_root / 'src/hex_se3/data/trajectories/shortcut_initial_se3_path_20261118_150538.json'
optimized_path = workspace_root / 'src/hex_se3/data/trajectories/optimized_cma_es_torch_path_20261118_191401_619695.json'
h5_path = "/home/val/BIH_ws/hex_complex/data/h5_log/complex_20261125_164933_940565_36c4bf7c.h5"  # None：选择 h5_directory 中最新的 H5；也可填写明确的文件路径
h5_directory = workspace_root / 'data/h5_log'
output_directory = workspace_root / 'data/simulation_analysis'
cache_directory = Path(__file__).resolve().parent / 'cache'  # <H5 文件名去扩展名>.pkl；删除后重新计算
comparison_output_directory = output_directory / 'comparsion'
simulation_output_directory = output_directory / 'simulation_record'
robot_urdf = workspace_root / 'src/hex_kinematic/resources/hex_magnetic/urdf/hex_all.urdf'
robot_cache_directory = workspace_root / 'data/robots/hex_magnetic'
point_map_file = workspace_root / 'data/maps/complex_surface4/complex_surface4_point_map.npz'
environment_cache_file = workspace_root / 'data/maps/complex_surface4/env_voxels.npz'
body_leg_mesh = workspace_root / 'src/hex_kinematic/resources/hex_magnetic/body_leg_collision.STL'
body_environment_mesh = workspace_root / 'src/hex_kinematic/resources/hex_magnetic/body_env_collision.STL'

# ---------- 分析参数 ----------
analyze_paths = True
analyze_execution = True
# 路径按 runner_config_file 的 control_dt 查询 Bézier 曲线，保留精确终点。
execution_sample_stride = 1
ik_branch = 1  # 与路径优化器一致：六腿共用 0 或 1 分支
scoring_reference = 'torch'  # torch：CMA-ES Torch 优化器参数；numpy：NumPy 优化器参数
leg_names = ('lb', 'lf', 'lm', 'rb', 'rf', 'rm')
# 行顺序与 leg_names 一致；列为 thigh/knee/ankle，对应驱动节点实际 CAN ID。
motor_ids = ((9, 8, 7), (3, 2, 1), (6, 5, 4), (18, 17, 16), (12, 11, 10), (15, 14, 13))
motor_joint_names = ('thigh', 'knee', 'ankle')
collision_sphere_names = ('thigh', 'knee', 'ankle', 'ankle_collision')
top_k = 6
body_nearest_point_count = 2400  # 按到机身原点的距离选取环境表面点
comparison_cache_version = 2  # 路径指标计算口径；绘图设置不影响此版本
normal_angle_cache_version = 2  # 已确认吸附的支撑期；吸附力方向恢复吸盘 Z 轴
start_time = 0.0  # 相对记录中首次 RUNNING 的主机单调时间，单位 s
end_time = None
sync_tolerance = 0.05  # 异步源匹配的最大时间差，单位 s
max_source_gap = 0.25  # 源数据出现更大间断时断开绘图，单位 s
suction_force_max = 300.0  # N；必须与本次仿真记录一致
friction_coefficient = 0.55  # 当前地形静/动摩擦及机器人摩擦系数均为 0.6
contact_force_threshold = 1.0  # N；小于此值不评估支撑接触裕量
progress_interval = 100
enable_var = False #在小提琴图上写下var的文字

# ---------- 绘图参数：全部图表共用 ----------
figure_size = (12, 9)
# 青绿／紫色调参考 WGSN 2026 趋势，具体色值为白底图表与红色点云调整。
# Initial、Optimized 的颜色与 se3_static_vis.PATH_LINE_COLOR 保持一致。
path_colors = ('#6252A0', '#007F86')
path_labels = ('Initial', 'Optimized')
path_line_styles = ('--', '-')
leg_colors = ('#426B9A', '#C17C50', '#638568', '#8A659C', '#B3984C', '#398D95')
line_width = 8.0
line_style = '-'
marker = None
marker_size = 8.0
font_directory = workspace_root / 'data/fonts'
font_family = 'Times New Roman'
font_size = 30
grid_enabled = True
grid_alpha = 0.22
figure_dpi = 150
save_formats = ('png', 'pdf')
show_figures = False
violin_width = 0.6
violin_group_offset = 0.21
violin_group_width = 0.41
violin_alpha = 0.65
violin_points = 100
violin_bandwidth = 'scott'
violin_stat_color = '#364152'
violin_mean_color = '#B88738'
violin_annotation_font_size = 8
variance_annotation_rotation = 0
variance_annotation_offset = 6  # 最大值横杠上方，单位 pt
variance_collision_step = 9
violin_y_margin = 0.14
# 小提琴图纵轴范围：None 自动缩放；(下限, 上限) 固定范围。
# 例如 (0, 100)，或 (0, None) 仅固定下限；键名对应输出图片名。
# tracking_*_error_distribution 分别控制合并图 tracking_error_distribution 的左右纵轴。
violin_y_limits = {
    'feasible_count_distribution':None,     # 可行落足点数量
    'mechanical_margin_distribution': (80,160),  # 力学裕量，N
    'xb3_angle_deg_distribution': (0,95),      # 足端对齐角，deg
    'plane_angle_deg_distribution': (0,22),    # 法向与腿平面夹角，deg
    'collision_margin_m_distribution': (0.0,0.2),  # 碰撞裕量，m；路径比较和仿真记录共用
    'motor_torque': (0,12),                    # 每条腿三个电机的平均绝对力矩，N·m
    'planning_duration': None,               # 规划耗时，ms
    'tracking_position_error_distribution': None,  # 合并图左纵轴：位置跟踪误差，m
    'tracking_rotation_error_distribution': None,  # 合并图右纵轴：旋转跟踪误差，deg
    'plane_angle_deg':(0.0,25.0)
}
unavailable_band_positions = (0.025, 0.065)  # 子图内的 Initial / Optimized 两条状态带
unavailable_band_width = 4
torque_figure_width_scale = 1.3
statistic_marker_size = 7
tracking_figure_height_scale = 0.65
tracking_error_colors = ('#426B9A', '#A66B46')  # 左轴位置误差，右轴旋转角误差
tracking_error_line_styles = ('-', '-')
compact_figure_height_scale = 0.75
compact_panel_wspace = 0.0
compact_panel_hspace = 0.1
compact_panel_margins = dict(left=0.065, right=0.955, bottom=0.17, top=0.98)
body_safety_clearance = 0.01  # epsilon_c；仅绘图参考
# 边界线颜色：键名与 violin_y_limits 一致；未单独配置的图使用 default。
safety_line_color = {
    'default': '#B65C57',
    'body_clearance': '#B65C57',              # 机身安全距离曲线
    'collision_margin_m': '#B65C57',          # 碰撞裕量曲线（路径比较和仿真记录共用）
    'feasible_count_distribution': "#1CB8B0",
    'mechanical_margin_distribution': "#DE29C0",
    'xb3_angle_deg_distribution': '#07D345',
    'xb3_angle_deg': "#07D345",
    'plane_angle_deg': "#2512D2",
    'plane_angle_deg_distribution': '#2512D2',
    'collision_margin_m_distribution': '#B65C57',
    'motor_torque': '#B65C57',
    'planning_duration': '#B65C57',
    'tracking_position_error_distribution': '#B65C57',
    'tracking_rotation_error_distribution': '#B65C57',
}
safety_line_style = ':'
# 小提琴图边界横线：() 不绘制；每条线填写 (纵轴数值, 图例文字)。
# 执行 XB3 曲线共用对应分布图配置；吸盘 Z 轴曲线单独读取 URDF ball2 限位。
# 支持多条线，例如 ((80, 'Lower bound'), (160, 'Upper bound'))。
# 颜色按上面的 safety_line_color 图名配置，线型使用 safety_line_style。
violin_boundary_lines = {
    'feasible_count_distribution': ((6,r''),),
    'mechanical_margin_distribution': ((85,r''),),
    'xb3_angle_deg_distribution': ((90,r''),),
    'plane_angle_deg_distribution': ((20,r''),),
    'collision_margin_m_distribution': ((body_safety_clearance, r'' ),),
    'motor_torque': ((27,r''),),
    'planning_duration': (),
    'tracking_position_error_distribution': (),
    'tracking_rotation_error_distribution': (),
}
violin_boundary_legend_font_size = 15
force_safe_color = '#E1EEE8'
force_unsafe_color = '#F5E5E3'
force_boundary_color = '#364152'
force_overload_color = '#B65C57'
force_scatter_size = 20
force_scatter_alpha = 0.8
force_axis_padding = 0.08
force_normal_limits = None  # None 自动覆盖所有数据及 300 N 边界；也可设置 (min,max)
force_tangential_limits = None
force_boundary_points = 200
force_legend_font_size = 25
force_legend_marker_scale = 3


def validate_settings():
    for name, value in (('execution_sample_stride', execution_sample_stride), ('top_k', top_k),
                        ('body_nearest_point_count', body_nearest_point_count)):
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            raise ValueError(name + ' 必须为正整数')
    if ik_branch not in (0, 1):
        raise ValueError('ik_branch 必须为 0 或 1')
    if scoring_reference not in ('torch', 'numpy'):
        raise ValueError('scoring_reference 必须为 torch 或 numpy')
    ids = np.asarray(motor_ids)
    if ids.shape != (6, 3) or sorted(ids.ravel()) != list(range(1, 19)):
        raise ValueError('motor_ids 必须按六腿×三关节给出实际电机 ID 1–18')
    if sync_tolerance <= 0 or max_source_gap <= 0 or suction_force_max <= 0 or friction_coefficient < 0:
        raise ValueError('同步容差、间断阈值和吸附上限必须为正，摩擦系数不得为负')
    if start_time < 0 or (end_time is not None and end_time <= start_time):
        raise ValueError('分析时间范围无效')


def read_control_dt(path):
    """Use the runner's control period, independently of the physics timestep."""
    settings = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    value = settings.get('control_dt') if isinstance(settings, dict) else None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
        raise ValueError(str(path)+' 的 control_dt 必须为有限正数（s）')
    return float(value)


def bezier_duration(document):
    if not document.bezier_segments:
        raise ValueError('轨迹缺少 Bézier 分段，不能按控制周期计算位姿')
    durations = np.array([segment.duration for segment in document.bezier_segments], dtype=float)
    if not np.isfinite(durations).all() or np.any(durations <= 0):
        raise ValueError('Bézier 分段时长必须为有限正数（s）')
    duration = math.fsum(durations)
    if not np.isfinite(duration):
        raise ValueError('Bézier 总时长必须为有限正数（s）')
    return duration


def iter_bezier_samples(document, sample_dt):
    """Yield (time_s, SE3) on one global control grid, followed by the endpoint.

    Time belongs to the segment starting at a shared boundary. Only the final
    endpoint is special-cased to u=1. Dense poses/timestamps are never queried.
    """
    from hex_se3 import se3_de_casteljau
    if isinstance(sample_dt, bool) or not np.isfinite(sample_dt) or sample_dt <= 0:
        raise ValueError('sample_dt 必须为有限正数（s）')
    duration = bezier_duration(document)
    segments = document.bezier_segments
    ends = np.cumsum([segment.duration for segment in segments])
    ends[-1] = duration
    segment_index = 0
    yield 0., se3_de_casteljau(segments[0].control_poses, 0.)
    for tick in range(1, math.ceil(duration/sample_dt)):
        time_s = tick*sample_dt
        # Avoid duplicating the endpoint when a mathematically exact multiple
        # differs by floating-point roundoff. The initial t=0 is always kept.
        if time_s >= duration or math.isclose(time_s, duration, rel_tol=0., abs_tol=1e-10):
            break
        while segment_index < len(segments)-1 and time_s >= ends[segment_index]:
            segment_index += 1
        start = 0. if segment_index == 0 else ends[segment_index-1]
        segment = segments[segment_index]
        u = np.clip((time_s-start)/segment.duration, 0., 1.)
        yield time_s, se3_de_casteljau(segment.control_poses, u)
    yield duration, se3_de_casteljau(segments[-1].control_poses, 1.)


def write_csv(path, fields, rows):
    with Path(path).open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def statistics(values):
    """Ignore unavailable samples; variance is population variance (ddof=0)."""
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if not values.size:
        return dict(count=0, mean=None, variance=None, min=None, max=None, rmse=None)
    return dict(count=int(values.size), mean=float(values.mean()), variance=float(values.var()),
                min=float(values.min()), max=float(values.max()), rmse=float(np.sqrt(np.mean(values**2))))


def path_report_samples(path, key, leg):
    """Mask synthetic foothold penalties without changing cached/raw measurements."""
    samples = np.array(path[key][:, leg], dtype=float, copy=True)
    if key in ('mechanical_margin', 'plane_angle_deg', 'xb3_angle_deg', 'collision_margin_m'):
        samples[path['selected_count'][:, leg] == 0] = np.nan
    return samples


def unavailable_progress_intervals(progress, unavailable):
    """Merge unavailable samples into intervals bounded by sample midpoints."""
    progress = np.asarray(progress)
    if not len(progress):
        return []
    edges = np.r_[progress[0], (progress[:-1]+progress[1:])/2, progress[-1]]
    changes = np.diff(np.r_[False, unavailable, False].astype(int))
    starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)
    return [[float(edges[start]), float(edges[end])] for start, end in zip(starts, ends)]


def pose_motion_increment(previous, current):
    """World body-origin displacement and shortest SO(3) rotation, in m and deg."""
    distance = float(np.linalg.norm(current.t-previous.t))
    rotation = float(np.rad2deg(Rotation.from_matrix(previous.R.T @ current.R).magnitude()))
    return distance, rotation


def backfill_path_motion(path, filename, sample_dt):
    """Recover geometry on the original sampling grid, without voxel/IK scoring."""
    from hex_se3 import load_trajectory
    document = load_trajectory(filename)
    times = path['time_s']
    distance = np.zeros(len(times))
    rotation = np.zeros(len(times))
    previous = None
    count = 0
    for index, (time_s, pose) in enumerate(iter_bezier_samples(document, sample_dt)):
        if index >= len(times) or not np.isclose(time_s, times[index], atol=1e-9, rtol=0.):
            raise ValueError('轨迹采样时间与缓存不一致，请删除比较缓存后重新计算：'+str(filename))
        if previous is not None:
            delta_distance, delta_rotation = pose_motion_increment(previous, pose)
            distance[index] = distance[index-1]+delta_distance
            rotation[index] = rotation[index-1]+delta_rotation
        previous = pose
        count += 1
        if progress_interval and (count % 10000 == 0 or count == len(times)):
            print('%s：补算轨迹长度 %d/%d' % (Path(filename).name, count, len(times)), flush=True)
    if count != len(times):
        raise ValueError('轨迹样本数与缓存不一致，请删除比较缓存后重新计算：'+str(filename))
    path.update(cumulative_distance_m=distance, cumulative_rotation_deg=rotation)


def trajectory_feasibility(path, *, include_body=False):
    """Union failures; midpoint cells split each motion increment equally at a transition.

    Motion is a sampled polyline: translation norms and shortest SO(3) angle
    increments, accumulated separately. Never weight geometry by elapsed time.
    Duration fields remain available for interval/report compatibility.
    """
    infeasible = np.any(path['selected_count'] == 0, axis=1)
    if include_body:
        clearance = path['body_clearance_m']
        infeasible |= ~np.isfinite(clearance) | (clearance < body_safety_clearance)
    intervals = unavailable_progress_intervals(path['time_s'], infeasible)
    duration = float(path['time_s'][-1]-path['time_s'][0])
    infeasible_duration = sum(end-start for start, end in intervals)
    report = dict(total_duration_s=duration, infeasible_duration_s=infeasible_duration,
                  infeasible_percentage=100.*infeasible_duration/duration if duration > 0 else None,
                  time_intervals_s=intervals,
                  progress_intervals=unavailable_progress_intervals(path['progress'], infeasible))
    weights = (infeasible[:-1].astype(float)+infeasible[1:].astype(float))/2
    for metric, cumulative in (('distance_m', path['cumulative_distance_m']),
                               ('rotation_deg', path['cumulative_rotation_deg'])):
        steps = np.diff(cumulative)
        total = float(steps.sum())
        failed = float(np.dot(steps, weights))
        percentage = 'distance' if metric == 'distance_m' else 'rotation'
        report.update({'total_'+metric: total, 'infeasible_'+metric: failed,
                       'infeasible_'+percentage+'_percentage': 100.*failed/total if total > 0 else None})
    return report


def comparison_report_summary(paths, summary):
    """Refresh report statistics from cached arrays, independently of scoring."""
    definitions = dict(summary.get('definitions', {}))
    definitions['foothold_reporting'] = (
        'selected_count == 0: exclude synthetic penalties from metric curves, violins and statistics; '
        'retain zeros in feasible/selected counts and their per-leg interval bands; '
        'raw path CSV/cache values and genuine negative clearances are retained')
    definitions['quality_reporting'] = (
        'mechanical_margin, plane_angle_deg, xb3_angle_deg and collision_margin_m: '
        'optimized path only, over its own valid samples; no initial-versus-optimized quality comparison; '
        'body clearance and feasible counts retain full-path comparison')
    definitions['trajectory_feasibility'] = (
        'infeasible if any leg has selected_count == 0, or body clearance is nonfinite or below '
        'body_safety_clearance; union intervals bounded by sample-time midpoints, '
        'each adjacent sample interval contributes half its motion increment per infeasible endpoint; '
        'distance=sum(norm(delta world body-origin position)), m; rotation=sum(shortest SO(3) '
        'relative rotation magnitude), deg; accumulated travel, not endpoint displacement/Euler difference; '
        'report infeasible distance and rotation divided by their respective totals; zero total gives null '
        'percentage; legacy duration fields retained separately')
    definitions['trajectory_body_safety_clearance_m'] = body_safety_clearance
    if 'no_selected_footholds' in definitions:
        definitions['no_selected_footholds'] = dict(definitions['no_selected_footholds'])
        definitions['no_selected_footholds']['collision_margin_m'] = (
            'per-leg mean of min(-LEG_ANKLE_SOFT_MARGIN, min(env_esdf)) minus each URDF sphere radius; '
            'raw penalty excluded from report statistics')
    reports = {}
    for name, path in zip(('initial', 'optimized'), paths):
        reports[name] = dict(duration_s=float(path['time_s'][-1]), sample_count=len(path['time_s']),
            body_clearance_m=statistics(path['body_clearance_m']),
            legs={leg: {key: statistics(path_report_samples(path, key, l))
                        for key, values in path.items() if values.ndim == 2
                        and (name == 'optimized' or key not in (
                            'mechanical_margin', 'plane_angle_deg', 'xb3_angle_deg', 'collision_margin_m'))}
                  for l, leg in enumerate(leg_names)},
            trajectory_feasibility=trajectory_feasibility(path, include_body=True))
    return dict(summary, definitions=definitions, paths=reports)


def select_footholds(details):
    """Select one fixed set per leg from the optimizer's hard-feasible candidates."""
    values = {}
    for name in ('feasible_count', 'selected_count', 'mechanical_margin', 'xb3_angle_deg',
                 'plane_angle_deg', 'collision_margin_m'):
        values[name] = np.full(6, np.nan)
    selected_indices = []
    for leg, data in enumerate(details['legs']):
        eligible = np.flatnonzero(data['feasible'] & np.isfinite(data['point_cost']))
        # Stable tie-breaking preserves increasing original landing-point index.
        selected = eligible[np.argsort(data['point_cost'][eligible], kind='stable')[:top_k]]
        values['feasible_count'][leg] = np.count_nonzero(data['feasible'])
        values['selected_count'][leg] = len(selected)
        selected_indices.append(np.asarray(data['landing_indices'][selected], dtype=int).tolist())
        if not len(selected):
            values['mechanical_margin'][leg] = 0.
            values['plane_angle_deg'][leg] = 90.
            values['xb3_angle_deg'][leg] = 180.
            continue
        for output, field in (('mechanical_margin', 'mechanical_margin'),
                              ('xb3_angle_deg', 'xb3_angle'), ('plane_angle_deg', 'plane_angle')):
            result = np.mean(data[field][selected])
            values[output][leg] = np.rad2deg(result) if 'angle' in field else result
    return values, selected_indices


def body_environment_clearance(state, world_pose):
    """Minimum body ESDF over nearby environment points; out-of-grid is missing."""
    environment = state.env_pointsmap_voxels
    count = min(body_nearest_point_count, len(environment.points))
    if not count or not np.isfinite(world_pose).all():
        return np.nan
    _, indices = environment._tree.query(world_pose[:3, 3], k=count)
    world_points = environment.points[np.atleast_1d(indices)]
    body_points = (world_points-world_pose[:3, 3]) @ world_pose[:3, :3]
    body = state.robot_voxels.body_voxels
    distances = body.TrilinearSample(body.esdf_for_env, body_points, outside_value=np.nan)
    distances = distances[np.isfinite(distances)]
    return float(distances.min()) if distances.size else np.nan


def worst_collision_margin(state, radii):
    """Match the scoring function's worst ankle distance, then subtract sphere radii."""
    distance = min(-state.LEG_ANKLE_SOFT_MARGIN,
                   float(np.min(state.env_pointsmap_voxels.env_esdf)))
    return (distance-np.asarray(radii)).mean(axis=1)


def load_collision_radii(path):
    """Match the four analytic FK spheres to actual URDF collision radii."""
    links = {node.get('name'): node for node in ET.parse(path).getroot().findall('link')}
    radii = np.empty((6, 4))
    for leg, name in enumerate(leg_names):
        for sphere, part in enumerate(collision_sphere_names):
            link = links.get('l_'+name+'_'+part)
            nodes = [] if link is None else link.findall('collision/geometry/sphere')
            if len(nodes) != 1:
                raise ValueError('需要一个碰撞球：l_'+name+'_'+part)
            radii[leg, sphere] = float(nodes[0].get('radius'))
    if not np.isfinite(radii).all() or np.any(radii <= 0):
        raise ValueError('碰撞球半径必须为有限正数')
    return radii


def collision_sphere_metrics(model, environment, radii, joints, world_pose, valid=None):
    """Four-sphere mean surface clearance; incomplete legs remain NaN.

    Analytic FK supplies body-frame centers. Only actual, finite inputs are
    sampled; placeholder angles for invalid legs never enter the distance mean.
    """
    joints = np.asarray(joints, dtype=float)
    valid_legs = np.isfinite(joints).all(axis=1)
    if valid is not None:
        valid_legs &= valid
    centers = np.full((6, 4, 3), np.nan)
    esdf = np.full((6, 4), np.nan)
    if np.isfinite(world_pose).all() and valid_legs.any():
        safe_joints = np.where(valid_legs[:, None], joints, 0.)
        body_centers = model.ForwardKinCollisionSpheres(safe_joints)['centers_R']
        centers[valid_legs] = body_centers[valid_legs] @ world_pose[:3, :3].T+world_pose[:3, 3]
        esdf[valid_legs] = environment.voxels.TrilinearSample(
            environment.env_esdf, centers[valid_legs].reshape(-1, 3), outside_value=np.nan
        ).reshape(-1, 4)
        esdf[~np.isfinite(esdf)] = np.nan
    clearance = esdf-radii
    return dict(centers_world=centers, esdf_m=esdf, clearance_m=clearance,
                collision_margin_m=clearance.mean(axis=1))


def selected_sphere_clearance(state, world_pose, selected, radii):
    """Evaluate the same selected cache IK branches, without re-ranking points."""
    counts = np.array([len(indices) for indices in selected])
    means = np.full(6, np.nan)
    if not counts.any():
        return means
    joints = np.full((counts.max(), 6, 3), np.nan)
    for leg, indices in enumerate(selected):
        if not indices:
            continue
        world_points = state.env_pointsmap_voxels.landing_points[indices]
        body_points = (world_points-world_pose[:3, 3]) @ world_pose[:3, :3]
        leg_points = state.kin._R2B(body_points.T, leg).T
        flat = state.robot_voxels.leg_voxels.Pos2FlatIndex(leg_points)
        joints[:len(indices), leg] = state.robot_voxels.leg_voxels.joints[flat, ik_branch]
    candidates = np.array([collision_sphere_metrics(
        state.kin, state.env_pointsmap_voxels, radii, q, world_pose
    )['collision_margin_m'] for q in joints])
    for leg, count in enumerate(counts):
        if count:
            means[leg] = candidates[:count, leg].mean()
    return means


def configure_scoring(state):
    """Reuse shared NumPy point equations with the chosen optimizer's thresholds.

    Torch and NumPy currently have different class constants. Override only this
    offline instance, so both paths are compared under one explicitly chosen rule.
    """
    if scoring_reference == 'torch':
        from map_robot_voxles.hex_state_torch import HexStateTorch
        for key, value in vars(HexStateTorch).items():
            if key.startswith(('BODY_', 'LEG_', 'COST_')):
                setattr(state, key, value)
    return {key: getattr(state, key) for key in dir(state) if key.startswith(('BODY_', 'LEG_', 'COST_'))}


def analyze_path(path, state, destination, name, *, sphere_radii, sample_dt):
    from hex_se3 import load_trajectory
    document = load_trajectory(path)
    duration = bezier_duration(document)
    output = dict(progress=[], time_s=[], body_clearance_m=[],
                  cumulative_distance_m=[], cumulative_rotation_deg=[])
    empty_collision_margin = worst_collision_margin(state, sphere_radii)
    rows = []
    previous = None
    for i, (time_s, pose) in enumerate(iter_bezier_samples(document, sample_dt)):
        delta_distance, delta_rotation = ((0., 0.) if previous is None
                                          else pose_motion_increment(previous, pose))
        output['cumulative_distance_m'].append(
            (output['cumulative_distance_m'][-1] if i else 0.)+delta_distance)
        output['cumulative_rotation_deg'].append(
            (output['cumulative_rotation_deg'][-1] if i else 0.)+delta_rotation)
        previous = pose
        output['time_s'].append(time_s)
        output['progress'].append(time_s/duration)
        _, details = state.RobotFeasiCost(pose, sol_index=ik_branch, return_details=True)
        output['body_clearance_m'].append(body_environment_clearance(state, pose.A))
        values, selected = select_footholds(details)
        values['collision_margin_m'] = selected_sphere_clearance(
            state, pose.A, selected, sphere_radii)
        empty = values['selected_count'] == 0
        values['collision_margin_m'][empty] = empty_collision_margin[empty]
        for key, value in values.items():
            output.setdefault(key, []).append(value)
        for leg in range(6):
            rows.append(dict(sample_index=i, time_s=time_s,
                progress=output['progress'][i], leg=leg_names[leg],
                cumulative_distance_m=output['cumulative_distance_m'][i],
                cumulative_rotation_deg=output['cumulative_rotation_deg'][i],
                body_clearance_m=output['body_clearance_m'][-1],
                selected_landing_indices=json.dumps(selected[leg]),
                **{key: value[leg] for key, value in values.items()}))
        if progress_interval and (i % progress_interval == 0 or time_s == duration):
            print('%s: %d poses; %.2f/%.2f s' % (name, i+1, time_s, duration), flush=True)
    output = {key: np.asarray(value) for key, value in output.items()}
    write_csv(destination / (name+'_path.csv'), list(rows[0]), rows)
    return output


def load_recording(path):
    """Strict v2 contract: missing fields/empty required streams are errors."""
    from hex_runner.recording import SCHEMAS
    with h5py.File(path, 'r') as handle:
        if handle.attrs.get('schema_version') != 2:
            raise ValueError('仅支持新的 schema_version=2 H5，请重新采集：'+str(path))
        if not handle.attrs.get('normal_close', False) or handle.attrs.get('incomplete', True):
            raise ValueError('H5 未完整关闭或记录失败：'+str(handle.attrs.get('error', '')))
        if tuple(json.loads(handle.attrs['leg_names'])) != leg_names:
            raise ValueError('H5 腿顺序与 leg_names 不一致')
        data = {}
        for group, fields in SCHEMAS.items():
            data[group] = {}
            lengths = set()
            for field, (_, shape) in fields.items():
                key = group+'/'+field
                if key not in handle or handle[key].shape[1:] != shape:
                    raise ValueError('H5 必需字段缺失或形状错误：'+key)
                dataset = handle[key]
                value = dataset.asstr()[:] if dataset.dtype.kind in ('O', 'S', 'U') else dataset[:]
                data[group][field] = value
                lengths.add(len(value))
            if len(lengths) != 1:
                raise ValueError('H5 同组字段长度不一致：'+group)
        for group in ('runner', 'planning', 'feedback/pose', 'feedback/motor', 'simulation', 'planning_events'):
            if not len(next(iter(data[group].values()))):
                raise ValueError('H5 必需数据为空：'+group+'；请检查仿真采集链路')
        for group in ('runner', 'planning', 'feedback/pose', 'feedback/motor', 'simulation'):
            times = data[group]['received_ns']
            if np.any(np.diff(times) < 0):
                raise ValueError('H5 主机单调时间乱序：'+group)
        if not np.array_equal(data['runner']['received_ns'], data['planning']['received_ns']):
            raise ValueError('runner 与 planning 记录未逐行对应')
        #不需要检测这些参数是否与全局一致
        # for key in ('suction_force_max', 'static_friction', 'dynamic_friction', 'robot_friction'):
        #     expected = suction_force_max if key == 'suction_force_max' else friction_coefficient
        #     if not np.allclose(data['simulation'][key], expected):
        #         raise ValueError('%s 与全局参数 %s 不一致' % (key, expected))
        reference = str(handle.attrs.get('reference_path', ''))
        if Path(reference).name != Path(optimized_path).name:
            raise ValueError('H5 输入轨迹不是当前 optimized_path：'+reference)
        recorded_hash = str(handle.attrs.get('reference_path_sha256', ''))
        if not recorded_hash or recorded_hash != hashlib.sha256(Path(optimized_path).read_bytes()).hexdigest():
            raise ValueError('H5 轨迹内容标识与 optimized_path 不一致')
        data['attributes'] = {key: str(value) for key, value in handle.attrs.items()}
    return data


def segment_ids(runner):
    """Each uninterrupted RUNNING block/reset is an independent interval."""
    active = runner['phase'] == 'RUNNING'
    reset = runner['reset_count']
    starts = active & np.r_[True, (~active[:-1]) | (reset[1:] != reset[:-1])]
    return np.where(active, np.cumsum(starts)-1, -1)


def previous_indices(times, query):
    return np.searchsorted(times, query, side='right')-1


def nearest_indices(times, query):
    high = np.clip(np.searchsorted(times, query), 0, len(times)-1)
    low = np.maximum(high-1, 0)
    return np.where(np.abs(times[low]-query) <= np.abs(times[high]-query), low, high)


def source_segments(data, group, segments):
    times = data[group]['received_ns']
    runner_times = data['runner']['received_ns']
    index = previous_indices(runner_times, times)
    clipped = np.clip(index, 0, len(runner_times)-1)
    result = segments[clipped].copy()
    # No extrapolation before/after the recorded runner lifetime.
    result[(index < 0) | (times > runner_times[-1])] = -1
    return result


def pose_errors(target, actual):
    delta_rotation = np.swapaxes(target[:, :3, :3], -1, -2) @ actual[:, :3, :3]
    return (np.linalg.norm(actual[:, :3, 3]-target[:, :3, 3], axis=1),
            np.rad2deg(Rotation.from_matrix(delta_rotation).magnitude()))


def nearest_rpy(rpy, reference):
    """Choose an equivalent XYZ Euler representation nearest a reference.

    Besides 2*pi wrapping, (r+pi, pi-p, y+pi) is the other Euler branch.
    At gimbal lock roll/yaw have one free coordinate; share its adjustment
    between roll and yaw instead of treating SciPy's zero yaw as measurement.
    """
    rpy, reference = np.asarray(rpy), np.asarray(reference)
    other = rpy + np.array([np.pi, 0., np.pi])
    other[..., 1] = np.pi-rpy[..., 1]
    first_delta = np.arctan2(np.sin(rpy-reference), np.cos(rpy-reference))
    other_delta = np.arctan2(np.sin(other-reference), np.cos(other-reference))
    choose_other = np.sum(other_delta**2, axis=-1) < np.sum(first_delta**2, axis=-1)
    result = reference+np.where(choose_other[..., None], other_delta, first_delta)
    singular = np.abs(np.cos(rpy[..., 1])) < 1e-7
    direction = np.where(np.sin(rpy[..., 1]) >= 0, -1., 1.)
    constraint = rpy[..., 0]+direction*rpy[..., 2]
    difference = constraint-(reference[..., 0]+direction*reference[..., 2])
    difference = np.arctan2(np.sin(difference), np.cos(difference))
    result[..., 0] = np.where(singular, reference[..., 0]+difference/2, result[..., 0])
    result[..., 2] = np.where(singular, reference[..., 2]+direction*difference/2, result[..., 2])
    return result


def pose_components(target, actual, segments, times):
    """World XYZ and fixed-axis XYZ Euler RPY, continuous within each interval.

    R = Rz(yaw) Ry(pitch) Rx(roll). Euler component differences are display
    coordinates; the separate SO(3) angle remains the invariant rotation error.
    """
    # nearest_rpy explicitly resolves the free coordinate at gimbal lock.
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected.*', category=UserWarning)
        actual_rpy = Rotation.from_matrix(actual[:, :3, :3]).as_euler('xyz')
        target_rpy = Rotation.from_matrix(target[:, :3, :3]).as_euler('xyz')
    breaks = np.r_[0, np.flatnonzero((np.diff(segments) != 0) |
                                   (np.diff(times) > max_source_gap))+1, len(times)]
    for low, high in zip(breaks[:-1], breaks[1:]):
        for index in range(low+1, high):
            actual_rpy[index] = nearest_rpy(actual_rpy[index], actual_rpy[index-1])
    target_rpy = nearest_rpy(target_rpy, actual_rpy)
    measured = np.column_stack((actual[:, :3, 3], np.rad2deg(actual_rpy)))
    planned = np.column_stack((target[:, :3, 3], np.rad2deg(target_rpy)))
    return planned, measured, measured-planned


def force_capacity(normal_force):
    """Unclipped line: negative capacity means the normal limit is exceeded."""
    return friction_coefficient*(suction_force_max-np.asarray(normal_force))


def force_admissible(normal_force, tangential_force):
    normal, tangent = np.broadcast_arrays(normal_force, tangential_force)
    return (np.isfinite(normal) & np.isfinite(tangent) & (normal <= suction_force_max)
            & (tangent >= 0) & (tangent <= force_capacity(normal)+1e-9))


def force_metrics(contact, adhesion, normals):
    normals = np.asarray(normals, dtype=float)
    length = np.linalg.norm(normals, axis=-1, keepdims=True)
    normalized = np.divide(normals, length, out=np.full_like(normals, np.nan), where=length > 1e-8)
    force = -(np.asarray(contact)+np.asarray(adhesion))
    normal = np.sum(force*normalized, axis=-1)
    tangential = np.linalg.norm(force-normal[..., None]*normalized, axis=-1)
    return dict(normal_force_N=normal, tangential_force_N=tangential,
                suction_margin_N=suction_force_max-np.maximum(normal, 0),
                friction_margin_N=friction_coefficient*np.maximum(suction_force_max-normal, 0)-tangential)


def time_mask(times, origin):
    seconds = (times-origin)*1e-9
    return (seconds >= start_time) & (True if end_time is None else seconds <= end_time)


def measured_motor_poses(data, motor_indices, segments):
    """Nearest valid world poses at motor timestamps, without crossing segments."""
    motor, pose = data['feedback/motor'], data['feedback/pose']
    times = motor['received_ns'][motor_indices]
    motor_segments = source_segments(data, 'feedback/motor', segments)[motor_indices]
    pose_segments = source_segments(data, 'feedback/pose', segments)
    pi = nearest_indices(pose['received_ns'], times)
    positions, quaternions = pose['position'][pi], pose['quaternion_xyzw'][pi]
    valid_pose = (pose['valid'][pi] & (pose_segments[pi] == motor_segments)
                  & (np.abs(pose['received_ns'][pi]-times)*1e-9 <= sync_tolerance)
                  & np.isfinite(positions).all(axis=1) & np.isfinite(quaternions).all(axis=1)
                  & (np.linalg.norm(quaternions, axis=1) > 1e-12)
                  & (pose['frame_id'][pi] == 'world'))
    poses = np.full((len(times), 4, 4), np.nan)
    if valid_pose.any():
        poses[valid_pose] = np.eye(4)
        poses[valid_pose, :3, :3] = Rotation.from_quat(quaternions[valid_pose]).as_matrix()
        poses[valid_pose, :3, 3] = positions[valid_pose]
    return times, motor_segments, poses


def normal_angle_metrics(model, joints, world_pose, normals_world, adhesion_world, valid):
    """XB3 vs -support normal; cup Z (adhesion direction) vs leg plane, degrees.

    The recorded force direction precedes the measured joint pose by one physics
    substep. Values are not clipped to the URDF limit. Each metric has its own
    validity: a missing map normal must not invalidate a measured cup direction.
    """
    result = {key: np.full(6, np.nan) for key in ('xb3_angle_deg', 'plane_angle_deg')}
    if not np.isfinite(world_pose).all():
        return result
    joints = np.asarray(joints, dtype=float)
    good = np.asarray(valid, dtype=bool) & np.isfinite(joints).all(axis=1)
    if not good.any():
        return result
    selected = joints[good]
    indices = np.flatnonzero(good)
    xb3_world = model.LegVectorToR(model.Get_X_B3(selected).T, indices).T @ world_pose[:3, :3].T
    plane_world = model.LegVectorToR(model.Get_Z_B3(selected).T, indices).T @ world_pose[:3, :3].T
    for key, vectors, axes in (
            ('xb3_angle_deg', -np.asarray(normals_world)[good], xb3_world),
            ('plane_angle_deg', np.asarray(adhesion_world)[good], plane_world)):
        lengths = np.linalg.norm(vectors, axis=1)
        available = np.isfinite(vectors).all(axis=1) & (lengths > 1e-8)
        dots = np.sum(axes[available] * vectors[available] / lengths[available, None], axis=1)
        value = (np.arccos(np.clip(dots, -1., 1.)) if key == 'xb3_angle_deg'
                 else np.arcsin(np.clip(np.abs(dots), 0., 1.)))
        result[key][indices[available]] = np.rad2deg(value)
    return result


def normal_angle_calculation():
    return dict(version=normal_angle_cache_version, start_time=start_time, end_time=end_time,
                execution_sample_stride=execution_sample_stride, sync_tolerance=sync_tolerance,
                simulation_reset_policy='same_simulation_epoch',
                robot_urdf_sha256=hashlib.sha256(Path(robot_urdf).read_bytes()).hexdigest())


def load_cup_plane_limits(path):
    joints = {node.get('name'): node for node in ET.parse(path).getroot().findall('joint')}
    limits = []
    for leg in leg_names:
        bounds = joints['j_'+leg+'_ball2'].find('limit')
        limits.append(np.rad2deg(max(abs(float(bounds.get('lower'))), abs(float(bounds.get('upper'))))))
    return np.asarray(limits)


def recorded_attachment_threshold(data):
    config = json.loads(data.get('attributes', {}).get('config_json', '{}'))
    value = float(config.get('expert_parameters', {}).get('magnetic_attach_above', .85))
    if not np.isfinite(value) or not 0 <= value <= 1:
        raise ValueError('H5 magnetic_attach_above 必须为 [0, 1] 内的有限数')
    return value


def support_snapshots(data, times, sample_segments, segments):
    """Hold stale planning state only when bracketing snapshots agree per leg."""
    runner_times = data['runner']['received_ns']
    previous = previous_indices(runner_times, times)
    ri = np.clip(previous, 0, len(runner_times)-1)
    following = np.minimum(ri+1, len(runner_times)-1)
    same = (previous >= 0) & (segments[ri] == sample_segments)
    fresh = same & ((times-runner_times[ri])*1e-9 <= sync_tolerance)
    planning = data['planning']
    normals = planning['support_normal_world']
    stable = ((same & (previous+1 < len(runner_times))
               & (segments[following] == sample_segments))[:, None]
              & planning['stance'][ri] & planning['stance'][following]
              & np.isfinite(normals[ri]).all(axis=-1) & np.isfinite(normals[following]).all(axis=-1)
              & (np.linalg.norm(normals[ri], axis=-1) > 1e-8)
              & np.isclose(normals[ri], normals[following], atol=1e-6, rtol=0.).all(axis=-1))
    held = ~fresh[:, None] & stable
    return ri, fresh[:, None] | held, held


def recording_origin(data, segments):
    runner = data['runner']
    running = np.flatnonzero(segments >= 0)
    if not len(running):
        raise ValueError('H5 中没有 RUNNING 数据')
    origin = runner['received_ns'][running[0]]
    events = data['planning_events']
    first_events = events['started_ns'][
        (events['reset_count'] == runner['reset_count'][running[0]])
        & (events['finished_ns'] <= origin)]
    return min(origin, first_events.min()) if len(first_events) else origin


def analyze_normal_angles(data, destination, *, model):
    """Confirmed attached stance only; recover cup Z from applied adhesion force."""
    segments = segment_ids(data['runner'])
    origin = recording_origin(data, segments)
    motor = data['feedback/motor']
    motor_segments = source_segments(data, 'feedback/motor', segments)
    indices = np.flatnonzero((motor_segments >= 0) & time_mask(motor['received_ns'], origin))[::execution_sample_stride]
    if not len(indices):
        raise ValueError('分析范围内没有电机角度样本')
    times, sample_segments, poses = measured_motor_poses(data, indices, segments)
    ri, snapshot_valid, held = support_snapshots(data, times, sample_segments, segments)
    planning = data['planning']
    stance = planning['stance'][ri]
    magnetic = data['feedback/magnetic']
    if not len(magnetic['received_ns']):
        raise ValueError('缺少磁吸反馈，无法筛选已完成吸附的支撑期')
    previous = previous_indices(magnetic['received_ns'], times)
    gi = np.clip(previous, 0, len(magnetic['received_ns'])-1)
    magnetic_segments = source_segments(data, 'feedback/magnetic', segments)
    magnetic_valid = ((previous >= 0) & (magnetic_segments[gi] == sample_segments)
                      & ((times-magnetic['received_ns'][gi])*1e-9 <= sync_tolerance))
    threshold = recorded_attachment_threshold(data)
    attached = magnetic['attached'][gi]
    confirmed = (stance & snapshot_valid & magnetic_valid[:, None]
                 & magnetic['valid'][gi] & magnetic['enabled'][gi]
                 & np.isfinite(attached) & (attached >= 0) & (attached <= 1)
                 & (np.asarray(attached, dtype=np.float32) > np.float32(threshold)))
    simulation = data['simulation']
    si = nearest_indices(simulation['received_ns'], times)
    sim_previous = previous_indices(simulation['received_ns'], times)
    sim_prior = np.clip(sim_previous, 0, len(simulation['received_ns'])-1)
    simulation_segments = source_segments(data, 'simulation', segments)
    # Simulator reset_count and runner reset_count are independent counters.
    # Reject a nearest future sample from a new simulator epoch, rather than
    # comparing these counters numerically and losing valid post-runner-reset data.
    force_valid = ((simulation_segments[si] == sample_segments)
                   & (sim_previous >= 0)
                   & (simulation['reset_count'][si] == simulation['reset_count'][sim_prior])
                   & (np.abs(simulation['received_ns'][si]-times)*1e-9 <= sync_tolerance))
    forces = simulation['adhesion_force_world'][si].copy()
    forces[~force_valid] = np.nan
    result = dict(time_s=(times-origin)*1e-9, segment=sample_segments,
                  calculation=normal_angle_calculation(), attachment_threshold=threshold,
                  plane_limit_deg=load_cup_plane_limits(robot_urdf),
                  stance=stance, attached_ratio=attached, confirmed_support=confirmed,
                  normal_snapshot_held=held,
                  xb3_angle_deg=np.full((len(times), 6), np.nan),
                  plane_angle_deg=np.full((len(times), 6), np.nan))
    for k, index in enumerate(indices):
        metrics = normal_angle_metrics(model, motor['position'][index], poses[k],
            planning['support_normal_world'][ri[k]], forces[k], motor['valid'][index] & confirmed[k])
        for key, values in metrics.items():
            result[key][k] = values
    result['xb3_valid'] = np.isfinite(result['xb3_angle_deg'])
    result['plane_valid'] = np.isfinite(result['plane_angle_deg'])
    fields = ('time_s', 'segment', 'leg', 'stance', 'attached_ratio', 'confirmed_support',
              'normal_snapshot_held', 'xb3_valid', 'plane_valid', 'xb3_angle_deg', 'plane_angle_deg')
    rows = (dict(time_s=result['time_s'][k], segment=sample_segments[k], leg=name,
                 **{key: result[key][k, leg] for key in fields[3:]})
            for k in range(len(times)) for leg, name in enumerate(leg_names))
    write_csv(destination/'normal_angles.csv', fields, rows)
    return result


def normal_angle_summary(angles):
    summary = {key: {leg: statistics(angles[key][:, l]) for l, leg in enumerate(leg_names)}
               for key in ('xb3_angle_deg', 'plane_angle_deg')}
    summary['plane_limit_exceedance'] = {}
    for l, leg in enumerate(leg_names):
        values = angles['plane_angle_deg'][:, l]
        values = values[np.isfinite(values)]
        limit = angles['plane_limit_deg'][l]
        summary['plane_limit_exceedance'][leg] = dict(limit_deg=float(limit), valid_count=len(values),
            exceed_count=int(np.count_nonzero(values > limit)),
            max_excess_deg=float(max(0., np.max(values)-limit)) if len(values) else None)
    summary['attachment_threshold'] = angles['attachment_threshold']
    return summary


normal_angle_definition = (
    'confirmed support only: stance, valid enabled magnetic feedback, attached strictly above recorded '
    'magnetic_attach_above (default 0.85); previous magnetic feedback and nearest measured world pose '
    'within sync_tolerance, same RUNNING segment; stale planning snapshots held only between agreeing '
    'stance/support-normal snapshots in the same segment; XB3 angle to negative support surface normal; '
    'plane_angle_deg=asin(abs(dot(unit(adhesion_force_world), world leg-plane normal from Get_Z_B3))); '
    'nearest simulation feedback within sync_tolerance, same RUNNING segment and simulation epoch; force orientation '
    'precedes measured pose by approximately one physics substep; degrees, no clipping to URDF limits; '
    'missing or unconfirmed support=NaN; independent validity for each angle')


def analyze_collision_spheres(data, motor_indices, segments, origin, destination, *,
                              model, environment, sphere_radii):
    """Synchronize measured motor angles with measured world poses, per segment."""
    motor = data['feedback/motor']
    times, motor_segments, poses = measured_motor_poses(data, motor_indices, segments)
    result = dict(time_s=(times-origin)*1e-9, segment=motor_segments,
                  centers_world=np.full((len(times), 6, 4, 3), np.nan),
                  esdf_m=np.full((len(times), 6, 4), np.nan),
                  clearance_m=np.full((len(times), 6, 4), np.nan),
                  collision_margin_m=np.full((len(times), 6), np.nan))
    for k, index in enumerate(motor_indices):
        metrics = collision_sphere_metrics(model, environment, sphere_radii,
            motor['position'][index], poses[k], valid=motor['valid'][index])
        for key, values in metrics.items():
            result[key][k] = values
        if progress_interval and (k % (progress_interval*10) == 0 or k == len(times)-1):
            print('collision spheres: %d/%d samples' % (k+1, len(times)), flush=True)

    def rows():
        for k in range(len(times)):
            for leg, name in enumerate(leg_names):
                for sphere, part in enumerate(collision_sphere_names):
                    center = result['centers_world'][k, leg, sphere]
                    yield dict(time_s=result['time_s'][k], segment=motor_segments[k], leg=name, sphere=part,
                        x_world_m=center[0], y_world_m=center[1], z_world_m=center[2],
                        radius_m=sphere_radii[leg, sphere], esdf_m=result['esdf_m'][k, leg, sphere],
                        clearance_m=result['clearance_m'][k, leg, sphere],
                        collision_margin_m=result['collision_margin_m'][k, leg],
                        valid=bool(np.isfinite(result['clearance_m'][k, leg, sphere])))
    fields = ('time_s', 'segment', 'leg', 'sphere', 'x_world_m', 'y_world_m', 'z_world_m',
              'radius_m', 'esdf_m', 'clearance_m', 'collision_margin_m', 'valid')
    write_csv(destination/'collision_spheres.csv', fields, rows())
    return result


def analyze_recording(data, destination, *, model, environment, sphere_radii):
    runner, planning = data['runner'], data['planning']
    segments = segment_ids(runner)
    running = np.flatnonzero(segments >= 0)
    origin = recording_origin(data, segments)
    runner_times = runner['received_ns']
    pose = data['feedback/pose']
    pose_segments = source_segments(data, 'feedback/pose', segments)
    # Match measured poses to current targets at runner snapshots, with no interpolation
    # across pauses/resets. Do not fall back to nearest geometry on the global path.
    pose_index = nearest_indices(pose['received_ns'], runner_times)
    mask = ((segments >= 0) & planning['target_valid'] & pose['valid'][pose_index]
            & (pose_segments[pose_index] == segments)
            & (np.abs(pose['received_ns'][pose_index]-runner_times)*1e-9 <= sync_tolerance)
            & time_mask(runner_times, origin))
    mask &= np.isfinite(planning['target_pose']).all(axis=(1, 2))
    indices = np.flatnonzero(mask)[::execution_sample_stride]
    if not len(indices):
        raise ValueError('没有可同步的即时目标与实际 SE3 样本')
    actual = np.tile(np.eye(4), (len(indices), 1, 1))
    actual[:, :3, :3] = Rotation.from_quat(pose['quaternion_xyzw'][pose_index[indices]]).as_matrix()
    actual[:, :3, 3] = pose['position'][pose_index[indices]]
    position_error, rotation_error = pose_errors(planning['target_pose'][indices], actual)
    tracking = dict(time_s=(runner_times[indices]-origin)*1e-9, segment=segments[indices],
                    position_error_m=position_error, rotation_error_deg=rotation_error)
    components = ('x', 'y', 'z', 'roll_deg', 'pitch_deg', 'yaw_deg')
    planned, measured, error = pose_components(planning['target_pose'][indices], actual,
                                              tracking['segment'], tracking['time_s'])
    for column, component in enumerate(components):
        tracking['target_'+component] = planned[:, column]
        tracking['actual_'+component] = measured[:, column]
        tracking['error_'+component] = error[:, column]
    tracking_rows = []
    for k, i in enumerate(indices):
        row = {name: value[k] for name, value in tracking.items()}
        row.update(reset_count=runner['reset_count'][i], body_trajectory_id=planning['body_trajectory_id'][i],
                   body_plan_id=planning['body_plan_id'][i], follow_path_index=planning['follow_path_index'][i],
                   target_x=planning['target_pose'][i, 0, 3], target_y=planning['target_pose'][i, 1, 3],
                   target_z=planning['target_pose'][i, 2, 3], actual_x=actual[k, 0, 3],
                   actual_y=actual[k, 1, 3], actual_z=actual[k, 2, 3])
        tracking_rows.append(row)
    write_csv(destination/'tracking.csv', list(tracking_rows[0]), tracking_rows)

    motor = data['feedback/motor']
    motor_segments = source_segments(data, 'feedback/motor', segments)
    motor_mask = (motor_segments >= 0) & time_mask(motor['received_ns'], origin)
    mi = np.flatnonzero(motor_mask)[::execution_sample_stride]
    if not len(mi):
        raise ValueError('分析范围内没有电机力矩样本')
    torques = motor['torque'][mi].copy()
    torques[~motor['valid'][mi]] = np.nan
    torque_result = dict(time_s=(motor['received_ns'][mi]-origin)*1e-9,
                         segment=motor_segments[mi], torque=torques)
    torque_rows = [dict(time_s=torque_result['time_s'][k], segment=motor_segments[i],
        leg=leg_names[leg], motor=joint+1, motor_id=motor_ids[leg][joint], joint=motor_joint_names[joint],
        torque_Nm=torques[k, leg, joint], absolute_torque_Nm=abs(torques[k, leg, joint]))
        for k, i in enumerate(mi) for leg in range(6) for joint in range(3)]
    write_csv(destination/'torque.csv', list(torque_rows[0]), torque_rows)
    sphere_result = analyze_collision_spheres(data, mi, segments, origin, destination,
        model=model, environment=environment, sphere_radii=sphere_radii)
    angles = analyze_normal_angles(data, destination, model=model)

    sim = data['simulation']
    sim_segments = source_segments(data, 'simulation', segments)
    pi = previous_indices(runner_times, sim['received_ns'])
    pi = np.clip(pi, 0, len(runner_times)-1)
    sim_mask = ((sim_segments >= 0) & time_mask(sim['received_ns'], origin)
                & ((sim['received_ns']-runner_times[pi])*1e-9 <= sync_tolerance))
    si = np.flatnonzero(sim_mask)[::execution_sample_stride]
    if not len(si):
        raise ValueError('没有可同步的接触力与支撑法向样本')
    force_result = force_metrics(sim['contact_force_world'][si], sim['adhesion_force_world'][si],
                                 planning['support_normal_world'][pi[si]])
    valid_contact = (planning['stance'][pi[si]] &
                     (np.linalg.norm(sim['contact_force_world'][si], axis=-1) > contact_force_threshold)
                     & np.isfinite(planning['support_normal_world'][pi[si]]).all(axis=-1)
                     & (np.linalg.norm(planning['support_normal_world'][pi[si]], axis=-1) > 1e-8))
    # Keep normal/tangential forces for swing too; margins apply to support contact only.
    for key in ('suction_margin_N', 'friction_margin_N'):
        force_result[key][~valid_contact] = np.nan
    force_result.update(time_s=(sim['received_ns'][si]-origin)*1e-9, segment=sim_segments[si],
                        adhesion_force_N=sim['adhesion_force'][si])
    admissible = force_admissible(force_result['normal_force_N'], force_result['tangential_force_N'])
    force_rows = [dict(time_s=force_result['time_s'][k], segment=sim_segments[i],
        leg=leg_names[leg], stance=bool(planning['stance'][pi[i], leg]), valid_contact=bool(valid_contact[k, leg]),
        admissible=bool(admissible[k, leg]) if valid_contact[k, leg] else '',
        **{key: value[k, leg] for key, value in force_result.items() if key not in ('time_s', 'segment')})
        for k, i in enumerate(si) for leg in range(6)]
    write_csv(destination/'forces.csv', list(force_rows[0]), force_rows)
    force_result.update(valid_contact=valid_contact, admissible=admissible)

    events = data['planning_events']
    # Event finish can be after the last feedback sample; classify by the enclosing
    # runner snapshot and its reset, not by the event's start (which may be READY).
    ei = np.clip(np.searchsorted(runner_times, events['finished_ns']), 0, len(runner_times)-1)
    event_segments = segments[ei].copy()
    prior = np.maximum(ei-1, 0)
    terminal_call = (np.isin(runner['phase'][ei], ['FAULT', 'COMPLETED'])
                     & (segments[prior] >= 0)
                     & (runner['reset_count'][ei] == runner['reset_count'][prior]))
    event_segments[terminal_call] = segments[prior[terminal_call]]
    event_mask = ((event_segments >= 0) & (events['reset_count'] == runner['reset_count'][ei])
                  & time_mask(events['finished_ns'], origin))
    event_indices = np.flatnonzero(event_mask)
    if not len(event_indices):
        raise ValueError('分析范围内没有实际规划事件')
    event_rows = [dict(id=int(events['id'][i]), time_s=(events['finished_ns'][i]-origin)*1e-9,
        segment=int(event_segments[i]), reset_count=int(events['reset_count'][i]), kind=events['kind'][i],
        duration_s=float(events['duration_s'][i]), success=bool(events['success'][i]), error=events['error'][i],
        legs=json.dumps(np.flatnonzero(events['legs'][i]).tolist()), body_plan_id=int(events['body_plan_id'][i]),
        body_trajectory_id=int(events['body_trajectory_id'][i])) for i in event_indices]
    write_csv(destination/'planning_events.csv', list(event_rows[0]), event_rows)
    summary = dict(
        tracking={key: statistics(value) for key, value in tracking.items() if 'error' in key},
        torque={leg: {str(joint+1): statistics(np.abs(torques[:, l, joint])) for joint in range(3)}
                for l, leg in enumerate(leg_names)},
        force={key: {leg: statistics(value[:, l]) for l, leg in enumerate(leg_names)}
               for key, value in force_result.items() if key not in ('time_s', 'segment', 'valid_contact', 'admissible')},
        force_envelope={leg: dict(valid_count=int(valid_contact[:, l].sum()),
            overload_count=int(np.count_nonzero(valid_contact[:, l] & ~admissible[:, l])))
            for l, leg in enumerate(leg_names)},
        planning={kind: dict(statistics(events['duration_s'][event_mask & (events['kind'] == kind)]),
            failures=int(np.count_nonzero(event_mask & (events['kind'] == kind) & ~events['success'])))
            for kind in ('swing', 'stance')},
        synchronization=dict(runner_samples=int(len(running)), tracking_samples=int(len(indices)),
                             motor_samples=int(len(mi)), force_samples=int(len(si))),
        normal_angles=normal_angle_summary(angles),
        collision_spheres={leg: statistics(sphere_result['collision_margin_m'][:, l])
                           for l, leg in enumerate(leg_names)})
    torque_stats = [dict(motor_id=motor_ids[l][j], leg=leg, joint=motor_joint_names[j],
        **statistics(np.abs(torques[:, l, j]))) for l, leg in enumerate(leg_names) for j in range(3)]
    torque_stats.sort(key=lambda row: row['motor_id'])
    write_csv(destination/'torque_statistics.csv', list(torque_stats[0]), torque_stats)
    planning_stats = [dict(kind=kind, **statistics(events['duration_s'][event_mask & (events['kind'] == kind)]*1000),
        failures=summary['planning'][kind]['failures']) for kind in ('stance', 'swing')]
    write_csv(destination/'planning_statistics_ms.csv', list(planning_stats[0]), planning_stats)
    return dict(tracking=tracking, torque=torque_result, forces=force_result, events=event_rows,
                collision_spheres=sphere_result, normal_angles=angles), summary


def setup_plotting():
    import matplotlib
    if not show_figures:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    manager = font_manager.fontManager
    registered = {entry.fname for entry in manager.ttflist}
    font_paths = [str(path) for path in sorted(font_directory.glob('*.ttf'))
                  if str(path) not in registered]
    if hasattr(manager, 'addfont'):
        for font_path in font_paths:
            manager.addfont(font_path)
    elif font_paths:  # Matplotlib < 3.2 has no addfont().
        from matplotlib import ft2font
        for font_path in font_paths:
            font = ft2font.FT2Font(font_path)
            entry = font_manager.ttfFontProperty(font)
            # Older versions mistake "Roman" in the family name for a weight.
            entry.weight = 700 if font.style_flags & ft2font.BOLD else 400
            manager.ttflist.append(entry)
        manager._findfont_cached.cache_clear()
    plt.rcParams.update({'font.family': font_family, 'font.size': font_size,
        'lines.linewidth': line_width, 'lines.linestyle': line_style,
        'lines.markersize': marker_size, 'figure.dpi': figure_dpi,
        'figure.facecolor': 'white', 'axes.facecolor': 'white',
        'axes.edgecolor': '#77818E', 'axes.labelcolor': '#364152',
        'text.color': '#364152', 'xtick.color': '#364152', 'ytick.color': '#364152',
        'grid.color': '#AAB3BE', 'axes.axisbelow': True})
    return plt


def get_safety_line_color(name):
    return safety_line_color.get(name, safety_line_color['default'])


def finish_figure(plt, figure, destination, name, *, compact=False, secondary_axes=(), axis_names=None):
    for axis in figure.axes:
        axis_name = axis_names.get(axis, name) if axis_names else name
        y_limits = violin_y_limits.get(axis_name)
        boundaries = violin_boundary_lines.get(axis_name, ())
        axis.grid(True, alpha=grid_alpha) if grid_enabled and axis not in secondary_axes else axis.grid(False)
        for value, label in boundaries:
            axis.axhline(value, color=get_safety_line_color(axis_name), linestyle=safety_line_style,
                         linewidth=line_width, label=label, zorder=4)
        if any(label and not label.startswith('_') for _, label in boundaries):
            axis.legend(fontsize=violin_boundary_legend_font_size)
        if any(text.get_gid() == 'violin_variance' for text in axis.texts):
            axis.margins(y=violin_y_margin)
        if y_limits is not None:
            axis.set_ylim(*y_limits)
    if compact:
        margins = dict(compact_panel_margins)
        if any(text.get_rotation() in (90., 270.) for text in figure.texts):
            margins['left'] = max(margins['left'], .12)
        figure.subplots_adjust(wspace=compact_panel_wspace, hspace=compact_panel_hspace,
                               **margins)
        # Adjacent panels share a border; keep endpoint labels at the outer edges.
        for axis in figure.axes:
            spec = axis.get_subplotspec()
            _, columns, start, end = spec.get_geometry()
            end = start if end is None else end
            if columns > 1:
                labels = axis.get_xticklabels()
                if labels and end % columns != columns-1:
                    labels[-1].set_visible(False)
                if labels and start % columns != 0:
                    labels[0].set_visible(False)
    else:
        figure.tight_layout()
    arrange_variance_labels(figure)
    for extension in save_formats:
        figure.savefig(destination/(name+'.'+extension), dpi=figure_dpi)
    if not show_figures:
        plt.close(figure)


def arrange_variance_labels(figure):
    """Keep horizontal variance labels above their max caps, without collisions."""
    groups = [[text for text in axis.texts if text.get_gid() == 'violin_variance']
              for axis in figure.axes]
    if not any(groups):
        return
    figure.canvas.draw()
    renderer = figure.canvas.get_renderer()
    for annotations in groups:
        placed = []
        for annotation in sorted(annotations, key=lambda item: item.xy[0]):
            for _ in range(len(annotations)+1):
                box = annotation.get_window_extent(renderer).expanded(1.05, 1.12)
                if not any(box.overlaps(previous) for previous in placed):
                    break
                dx, dy = annotation.get_position()
                annotation.set_position((dx, dy+variance_collision_step))
            placed.append(annotation.get_window_extent(renderer).expanded(1.05, 1.12))


def draw_violin(axis, values, position, color, width):
    """Density uses finite samples only; constants/empty sets have no fake KDE."""
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if not len(values):
        axis.text(position, .03, 'N/A', transform=axis.get_xaxis_transform(), ha='center')
        return
    if len(values) > 1 and np.ptp(values) > 1e-12:
        parts = axis.violinplot([values], positions=[position], widths=width, points=violin_points,
            bw_method=violin_bandwidth, showmeans=False, showmedians=False, showextrema=False)
        for body in parts['bodies']:
            body.set(facecolor=color, edgecolor=color, alpha=violin_alpha)
    else:
        axis.hlines(values[0], position-width/2, position+width/2, color=color, linewidth=line_width)
    low, high = values.min(), values.max()
    axis.vlines(position, low, high, color=violin_stat_color, linewidth=line_width*.7)
    axis.hlines([low, high], position-width*.12, position+width*.12,
                color=violin_stat_color, linewidth=line_width*.7)
    axis.plot(position, values.mean(), 'D', color=violin_mean_color,
              markeredgecolor='white', markeredgewidth=.7,
              markersize=statistic_marker_size, zorder=5)
    if enable_var:
        annotation = axis.annotate('%.3g' % values.var(), xy=(position, high),
            xytext=(0, variance_annotation_offset), textcoords='offset points',
            ha='center', va='bottom', rotation=variance_annotation_rotation,
            fontsize=violin_annotation_font_size, color=color)
        annotation.set_gid('violin_variance')


def clearance_reference_lines(axis):
    # axis.axhline(0., color=force_boundary_color, linewidth=line_width*.7, label='Zero collision margin')
    axis.axhline(body_safety_clearance, color=get_safety_line_color('collision_margin_m'), linestyle=safety_line_style,
                 label=r'$\epsilon_c=%.3g\,\mathrm{m}$' % body_safety_clearance)


def draw_unavailable_band(axis, path, leg, path_index):
    """Use axes-height coordinates so status bands do not alter metric limits."""
    from matplotlib.collections import LineCollection
    y = unavailable_band_positions[path_index]
    axis.plot([0., 1.], [y, y], transform=axis.get_xaxis_transform(), color='#E4E4E4',
              linewidth=unavailable_band_width, solid_capstyle='butt', zorder=6)
    intervals = unavailable_progress_intervals(path['progress'], path['selected_count'][:, leg] == 0)
    if intervals:
        band = LineCollection([[(start, y), (end, y)] for start, end in intervals],
            transform=axis.get_xaxis_transform(), colors=path_colors[path_index],
            linewidths=unavailable_band_width, zorder=7)
        band.set_gid('foothold_unavailable_intervals')
        axis.add_collection(band, autolim=False)


def plot_paths(plt, paths, destination):
    figure, axis = plt.subplots(figsize=figure_size)
    for i, values in enumerate(paths):
        axis.plot(values['progress'], values['body_clearance_m'], color=path_colors[i],
                  linestyle=path_line_styles[i], marker=marker, label=path_labels[i])
    axis.axhline(body_safety_clearance, color=get_safety_line_color('body_clearance'), linestyle=safety_line_style,
                 label=r'$\epsilon_c=%.3g\,\mathrm{m}$' % body_safety_clearance)
    axis.set(xlabel='Path progress', ylabel='Body ESDF clearance (m)', xlim=(0., 1.))
    finish_figure(plt, figure, destination, 'body_clearance')
    trajectory_rows = []
    for name, values in zip(('initial', 'optimized'), paths):
        availability = trajectory_feasibility(values, include_body=True)
        trajectory_rows.append(dict(path=name, **{key: availability[key] for key in (
            'total_distance_m', 'infeasible_distance_m', 'infeasible_distance_percentage',
            'total_rotation_deg', 'infeasible_rotation_deg', 'infeasible_rotation_percentage')}))
    write_csv(destination/'trajectory_feasibility.csv', list(trajectory_rows[0]), trajectory_rows)
    for key, label, distribution_label in (
            ('feasible_count', 'Feasible landing count', 'Feasible Landing Points'),
            ('mechanical_margin', 'Voxel mechanical margin (N; top-six mean)', 'Force Margin (N)'),
            ('xb3_angle_deg', 'Foot alignment (deg; top-six mean)',
             r'$\mathrm{arccos}(-{}^B{\bf x}_3 \cdot {}^B{\bf n}_i)$'),
            ('plane_angle_deg', 'Normal to leg plane (deg; top-six mean)', 
             r'$\mathrm{arccos}({}^B{\bf u} \cdot {}^B{\bf n}_i)$'),
            ('collision_margin_m', 'Mean collision margin (m; four spheres, top-%d mean)' % top_k,
             'Mean collision margin (m)')):
        collision_margin = key == 'collision_margin_m'
        comparing = key == 'feasible_count'
        metric_paths = list(enumerate(paths)) if comparing else [(1, paths[1])]
        figure, axes = plt.subplots(3, 2, figsize=(figure_size[0], figure_size[1]*compact_figure_height_scale),
                                    sharex=True, sharey=True)
        for leg, axis in enumerate(axes.flat):
            for i, values in metric_paths:
                axis.plot(values['progress'], path_report_samples(values, key, leg), color=path_colors[i],
                          linestyle=path_line_styles[i], marker=marker, label=path_labels[i])
                draw_unavailable_band(axis, values, leg, i)
            axis.set_xlim(0., 1.)
            axis.margins(y=violin_y_margin)
            if collision_margin:
                clearance_reference_lines(axis)
                axis.text(.02, .94, leg_names[leg], transform=axis.transAxes, va='top',
                          bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=1.))
        if collision_margin:
            figure.text(0.012, 0.5, distribution_label, rotation=90, va='center', fontsize=font_size)
            axis.axhline(0.01, color=get_safety_line_color(key), linestyle=safety_line_style,
                 label=r'$\epsilon_c=%.3g\,\mathrm{m}$' % body_safety_clearance)
        figure.text(0.5, 0.02, 'Path progress', ha='center', fontsize=font_size)
        finish_figure(plt, figure, destination, key, compact=True)
        figure, axis = plt.subplots(figsize=figure_size)
        rows = []
        for leg, name in enumerate(leg_names):
            for i, values in metric_paths:
                samples = path_report_samples(values, key, leg)
                position = leg+(-1 if i == 0 else 1)*violin_group_offset if comparing else leg
                draw_violin(axis, samples, position,
                            path_colors[i], violin_group_width if comparing else violin_width)
                rows.append(dict(path=('initial', 'optimized')[i], leg=name, **statistics(samples)))
        axis.set(xticks=np.arange(6), xticklabels=leg_names, ylabel=distribution_label, xlim=(-.6, 5.6))
        write_csv(destination/(key+'_statistics.csv'), list(rows[0]), rows)
        finish_figure(plt, figure, destination, key+'_distribution')


def separated_line(axis, times, values, segments, **kwargs):
    """Insert gaps at resets, pauses, and missing-source intervals."""
    times, values, segments = map(np.asarray, (times, values, segments))
    breaks = np.r_[False, (segments[1:] != segments[:-1]) | (np.diff(times) > max_source_gap)]
    x = np.insert(times, np.flatnonzero(breaks), np.nan)
    y = np.insert(values.astype(float), np.flatnonzero(breaks), np.nan)
    axis.plot(x, y, marker=marker, **kwargs)


def plot_force_envelope(plt, force, destination):
    normal, tangent = force['normal_force_N'], force['tangential_force_N']
    valid = force['valid_contact'] & np.isfinite(normal) & np.isfinite(tangent)
    measured_normal, measured_tangent = normal[valid], tangent[valid]
    xmin = min(0., float(measured_normal.min())) if len(measured_normal) else 0.
    xmax = max(suction_force_max, float(measured_normal.max())) if len(measured_normal) else suction_force_max
    span = max(xmax-xmin, 1.)
    xmin, xmax = xmin-force_axis_padding*span, xmax+force_axis_padding*span
    xlimits = force_normal_limits or (xmin, xmax)
    ymax = max(float(force_capacity(xlimits[0])), float(measured_tangent.max()) if len(measured_tangent) else 0., 1.)
    ylimits = force_tangential_limits or (0., ymax*(1+force_axis_padding))
    boundary_x = np.linspace(xlimits[0], min(xlimits[1], suction_force_max), force_boundary_points)
    capacity = force_capacity(boundary_x)
    figure, axis = plt.subplots(figsize=figure_size)
    axis.axhspan(*ylimits, color=force_unsafe_color, label='Outside capacity', zorder=0)
    axis.fill_between(boundary_x, 0, capacity, color=force_safe_color, label='Admissible', zorder=0.1)
    axis.plot(boundary_x, capacity, color=force_boundary_color, linewidth=line_width,
              label='Ft = %.3g (%.3g - Fn)' % (friction_coefficient, suction_force_max))
    axis.axvline(suction_force_max, color=force_boundary_color, linestyle='--', linewidth=line_width,
                 label='Normal limit')
    for leg in range(6):
        mask = valid[:, leg]
        axis.scatter(normal[mask, leg], tangent[mask, leg], s=force_scatter_size,
                     alpha=force_scatter_alpha, color=leg_colors[leg], rasterized=True, label=leg_names[leg])
        outside = mask & ~force_admissible(normal[:, leg], tangent[:, leg])
        if outside.any():
            axis.scatter(normal[outside, leg], tangent[outside, leg], s=force_scatter_size*3,
                         facecolors='none', edgecolors=force_overload_color, rasterized=True,
                         label='Overload', zorder=5)
    if not valid.any():
        axis.text(.5, .5, 'No valid support samples', transform=axis.transAxes, ha='center')
    axis.set(xlim=xlimits, ylim=ylimits, xlabel='Fn (N; positive = tension)', ylabel='Ft (N)')
    handles, labels = axis.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    legend = axis.legend(list(unique.values()), list(unique), loc='upper right',
                         bbox_to_anchor=(0.9, 0.97),
                         fontsize=force_legend_font_size, markerscale=force_legend_marker_scale,
                         framealpha=.9, facecolor='white')
    for handle in legend.legendHandles:
        handle.set_alpha(1.)
    finish_figure(plt, figure, destination, 'force_envelope')


def plot_sphere_clearance(plt, spheres, destination):
    figure, axes = plt.subplots(3, 2,
        figsize=(figure_size[0], figure_size[1]*compact_figure_height_scale), sharex=True, sharey=True)
    for leg, axis in enumerate(axes.flat):
        separated_line(axis, spheres['time_s'], spheres['collision_margin_m'][:, leg],
                       spheres['segment'], color=leg_colors[leg])
        clearance_reference_lines(axis)
        axis.text(.02, .94, leg_names[leg], transform=axis.transAxes, va='top',
                  bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=1.))
    figure.text(0.012, 0.5, 'Measured collision margin (m)',
                rotation=90, va='center', fontsize=font_size)
    figure.text(0.5, 0.02, 'Time from first RUNNING (s)', ha='center', fontsize=font_size)
    finish_figure(plt, figure, destination, 'collision_margin_m', compact=True)
    figure, axis = plt.subplots(figsize=figure_size)
    for leg, name in enumerate(leg_names):
        draw_violin(axis, spheres['collision_margin_m'][:, leg], leg, leg_colors[leg], violin_width)
    axis.set(xticks=np.arange(len(leg_names)), xticklabels=leg_names,
             ylabel='Measured collision margin (m)', xlim=(-.6, len(leg_names)-.4))
    finish_figure(plt, figure, destination, 'collision_margin_m_distribution')


def plot_normal_angles(plt, angles, destination):
    for key, label in (('xb3_angle_deg', r'$\mathrm{arccos}(-{}^B{\bf x}_3 \cdot {}^B{\bf n}_i)$'),
                       ('plane_angle_deg', r'$\mathrm{arccos}({}^B{\bf u} \cdot {}^B{\bf n}_i)$')):
        figure, axes = plt.subplots(3, 2,
            figsize=(figure_size[0], figure_size[1]*compact_figure_height_scale),
            sharex=True, sharey=True)
        for leg, axis in enumerate(axes.flat):
            separated_line(axis, angles['time_s'], angles[key][:, leg],
                           angles['segment'], color=leg_colors[leg])
            boundaries = (((angles['plane_limit_deg'][leg], ''),) if key == 'plane_angle_deg'
                          else violin_boundary_lines.get(key+'_distribution', ()))
            for value, boundary_label in boundaries:
                axis.axhline(value, color=get_safety_line_color(key+'_distribution'),
                             linestyle=safety_line_style, linewidth=line_width, label=boundary_label)
            axis.text(.02, .94, leg_names[leg], transform=axis.transAxes, va='top',
                      bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=1.))
        figure.text(0.012, 0.5, label, rotation=90, va='center', fontsize=font_size)
        figure.text(0.5, 0.02, 'Time (s)', ha='center', fontsize=font_size)
        finish_figure(plt, figure, destination, key, compact=True)


def plot_execution(plt, result, destination):
    plot_sphere_clearance(plt, result['collision_spheres'], destination)
    plot_normal_angles(plt, result['normal_angles'], destination)
    tracking = result['tracking']
    figure, left = plt.subplots(figsize=(figure_size[0], figure_size[1]*tracking_figure_height_scale))
    right = left.twinx()
    for i, (axis, key, label) in enumerate(((left, 'position_error_m', 'Position error (m)'),
                                           (right, 'rotation_error_deg', 'Rotation error (deg)'))):
        separated_line(axis, tracking['time_s'], tracking[key], tracking['segment'],
                       color=tracking_error_colors[i], linestyle=tracking_error_line_styles[i], label=label)
        axis.set_ylabel(label, color=tracking_error_colors[i])
        axis.tick_params(axis='y', colors=tracking_error_colors[i])
        axis.spines['left' if i == 0 else 'right'].set_color(tracking_error_colors[i])
    left.set_xlabel('Time from first RUNNING (s)')
    finish_figure(plt, figure, destination, 'tracking_error', secondary_axes=(right,))
    # 横轴左侧为位置误差、右侧为旋转误差；左右纵轴分别使用 m 和 deg。
    figure, left = plt.subplots(figsize=figure_size)
    right = left.twinx()
    for i, (axis, key, label) in enumerate(((left, 'position_error_m', 'Position error (m)'),
                                           (right, 'rotation_error_deg', 'Rotation error (deg)'))):
        draw_violin(axis, tracking[key], i, tracking_error_colors[i], violin_width)
        axis.set_ylabel(label, color=tracking_error_colors[i])
        axis.tick_params(axis='y', colors=tracking_error_colors[i])
        axis.spines['left' if i == 0 else 'right'].set_color(tracking_error_colors[i])
    left.set(xticks=[0, 1], xticklabels=['Position', 'Rotation'], xlim=(-.6, 1.6))
    finish_figure(plt, figure, destination, 'tracking_error_distribution', secondary_axes=(right,),
                  axis_names={left: 'tracking_position_error_distribution',
                              right: 'tracking_rotation_error_distribution'})
    torque = result['torque']['torque']
    # 每个采样时刻先取三个电机力矩的绝对值，再按腿求平均，避免正负力矩抵消。
    leg_torque = np.mean(np.abs(torque), axis=2)
    figure, axis = plt.subplots(figsize=(figure_size[0]*torque_figure_width_scale, figure_size[1]))
    for leg, name in enumerate(leg_names):
        draw_violin(axis, leg_torque[:, leg], leg, leg_colors[leg], violin_width)
    axis.set(xticks=np.arange(len(leg_names)), xticklabels=leg_names,
             ylabel='Mean absolute torque (N m)')
    finish_figure(plt, figure, destination, 'motor_torque')
    force = result['forces']
    plot_force_envelope(plt, force, destination)
    for key in ('normal_force_N', 'tangential_force_N', 'adhesion_force_N'):
        compact = key in ('normal_force_N', 'tangential_force_N')
        size = (figure_size[0], figure_size[1]*compact_figure_height_scale) if compact else figure_size
        figure, axes = plt.subplots(3, 2, figsize=size, sharex=True)
        for leg, axis in enumerate(axes.flat):
            separated_line(axis, force['time_s'], force[key][:, leg], force['segment'], color=leg_colors[leg])
            if not compact:
                axis.set(ylabel=key.replace('_', ' '), xlabel='Time (s)')
                axis.text(.02, .94, leg_names[leg], transform=axis.transAxes, va='top',
                          bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=1.))
        if compact:
            figure.text(0.5, 0.02, 'Time (s)', ha='center', fontsize=font_size)
        finish_figure(plt, figure, destination, key, compact=compact)
    figure, axis = plt.subplots(figsize=figure_size)
    for position, kind in enumerate(('stance', 'swing')):
        samples = [row['duration_s']*1000 for row in result['events'] if row['kind'] == kind]
        draw_violin(axis, samples, position, path_colors[position], violin_width)
    axis.set(xticks=[0, 1], xticklabels=['stance', 'swing'], xlabel='Actual planner calls (including failures)', ylabel='Wall planning time (ms)')
    finish_figure(plt, figure, destination, 'planning_duration')


def save_summary(destination, summary):
    (destination/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')


def load_analysis_cache(path):
    if path is None or not path.is_file():
        return {}
    try:
        with path.open('rb') as stream:
            cached = pickle.load(stream)
        if not isinstance(cached, dict):
            raise ValueError('缓存内容不是分析结果字典')
    except (OSError, EOFError, pickle.UnpicklingError, ValueError) as error:
        print('缓存无法读取，将重新计算：%s (%s)' % (path, error), flush=True)
        return {}
    print('读取分析缓存：'+str(path), flush=True)
    return cached


def save_analysis_cache(path, cached):
    """Publish complete numeric results before plotting, without partial files."""
    if path is None:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.'+path.stem, suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            pickle.dump(cached, stream, protocol=pickle.HIGHEST_PROTOCOL)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    print('保存分析缓存：'+str(path), flush=True)


def render_analysis(cached):
    """Replot cached arrays using current figure settings, with no model/ESDF work."""
    plt = setup_plotting()
    if analyze_paths:
        destination = Path(comparison_output_directory)
        destination.mkdir(parents=True, exist_ok=True)
        plot_paths(plt, cached['comparison']['paths'], destination)
        save_summary(destination, cached['comparison']['summary'])
        for name, report in cached['comparison']['summary']['paths'].items():
            feasibility = report['trajectory_feasibility']
            percentages = [('%0.3f%%' % feasibility[key]) if feasibility[key] is not None else 'N/A'
                           for key in ('infeasible_distance_percentage', 'infeasible_rotation_percentage')]
            print('%s：不可行距离 %.3f / 累计距离 %.3f m（%s）；不可行转角 %.3f / 累计转角 %.3f°（%s）' % (
                name, feasibility['infeasible_distance_m'], feasibility['total_distance_m'], percentages[0],
                feasibility['infeasible_rotation_deg'], feasibility['total_rotation_deg'], percentages[1]), flush=True)
        print('体素比较完成：'+str(destination), flush=True)
    if analyze_execution:
        destination = Path(simulation_output_directory)
        destination.mkdir(parents=True, exist_ok=True)
        plot_execution(plt, cached['execution']['result'], destination)
        save_summary(destination, cached['execution']['summary'])
        print('执行分析完成：'+str(destination), flush=True)
    if show_figures:
        plt.show()


def main():
    validate_settings()
    if not (analyze_paths or analyze_execution):
        return
    recording_path, data = None, None
    candidates = list(Path(h5_directory).glob('*.h5'))
    recording_path = Path(h5_path) if h5_path is not None else (max(candidates, key=lambda p: p.stat().st_mtime_ns) if candidates else None)
    if recording_path is None and analyze_execution:
        raise FileNotFoundError('未找到新的 H5；请先重新运行仿真采集，或设置 h5_path')
    cache_path = Path(cache_directory)/(recording_path.stem+'.pkl') if recording_path is not None else None
    cached = load_analysis_cache(cache_path)
    comparison_calculation = dict(version=comparison_cache_version,
                                  body_nearest_point_count=body_nearest_point_count)
    need_paths = analyze_paths and cached.get('comparison', {}).get('calculation') != comparison_calculation
    need_execution = analyze_execution and 'execution' not in cached
    report_changed = False
    if analyze_paths and not need_paths:
        comparison = cached['comparison']
        for name, filename, path in zip(('initial', 'optimized'), (initial_path, optimized_path), comparison['paths']):
            if 'cumulative_distance_m' not in path or 'cumulative_rotation_deg' not in path:
                filename = comparison['summary'].get('inputs', {}).get(name+'_path', filename)
                sample_dt = comparison['summary'].get('parameters', {}).get('path_sample_dt_s')
                if sample_dt is None:
                    sample_dt = read_control_dt(runner_config_file)
                backfill_path_motion(path, filename, sample_dt)
                report_changed = True
        updated_summary = comparison_report_summary(comparison['paths'], comparison['summary'])
        report_changed |= updated_summary != comparison['summary']
        comparison['summary'] = updated_summary
    if (analyze_execution and not need_execution
            and cached['execution']['result'].get('normal_angles', {}).get('calculation') != normal_angle_calculation()):
        print('更新支撑期夹角：吸附力方向恢复吸盘 Z 轴（保留其他分析缓存）', flush=True)
        data = load_recording(recording_path)
        from hex_kinematic import Kinematic
        destination = Path(simulation_output_directory)
        destination.mkdir(parents=True, exist_ok=True)
        angles = analyze_normal_angles(data, destination, model=Kinematic(urdf_path=robot_urdf))
        cached['execution']['result']['normal_angles'] = angles
        cached['execution']['summary'].setdefault('execution', {})['normal_angles'] = normal_angle_summary(angles)
        cached['execution']['summary'].setdefault('definitions', {})['normal_angles'] = normal_angle_definition
        report_changed = True
    if not (need_paths or need_execution):
        if report_changed:
            save_analysis_cache(cache_path, cached)
        render_analysis(cached)
        return
    if cache_path is not None:
        print('计算缓存中缺少的分析结果：'+str(cache_path), flush=True)
    sample_dt = read_control_dt(runner_config_file) if need_paths else None
    if need_execution:
        data = load_recording(recording_path)
    if need_paths or need_execution:
        from hex_kinematic import Kinematic
        from map_robot_voxles import EnvPointsVoxels
        model = Kinematic(urdf_path=robot_urdf)
        sphere_radii = load_collision_radii(robot_urdf)
        environment = EnvPointsVoxels(point_map_file, env_cache_file=environment_cache_file)
        sphere_definition = dict(
            collision_margin_m='arithmetic mean of four (world-center ESDF - URDF sphere radius); m; negative values retained',
            sphere_order=collision_sphere_names, sphere_radii_m=sphere_radii.tolist(),
            sphere_geometry='ForwardKinCollisionSpheres analytic four-sphere layout; no automatic URDF center updates',
            missing_distance='NaN for invalid feedback, unmatched world pose, or outside ESDF; all four spheres required')
    if need_paths:
        from map_robot_voxles import HexState
        destination = Path(comparison_output_directory)
        destination.mkdir(parents=True, exist_ok=True)
        state = HexState(model, robot_cache_dir=robot_cache_directory, point_map_file=point_map_file,
                         env_pointsmap_voxels=environment, body_leg_mesh=body_leg_mesh, body_env_mesh=body_environment_mesh)
        thresholds = configure_scoring(state)
        paths = [analyze_path(path, state, destination, name, sphere_radii=sphere_radii, sample_dt=sample_dt)
                 for path, name in ((initial_path, 'initial'), (optimized_path, 'optimized'))]
        summary = dict(inputs=dict(initial_path=str(initial_path), optimized_path=str(optimized_path),
                                  robot_urdf=str(robot_urdf), environment_cache_file=str(environment_cache_file),
                                  runner_config_file=str(runner_config_file)),
            parameters=dict(top_k=top_k, ik_branch=ik_branch, path_sample_dt_s=sample_dt,
                            body_nearest_point_count=body_nearest_point_count,
                            scoring_reference=scoring_reference, scoring_thresholds=thresholds),
            definitions=dict(force='mechanical_margin directly from voxel cache; mean of the same best feasible six',
                distance='body ESDF minimum at nearest environment surface points; four-sphere mean surface clearance averaged over the same selected top-k candidates; m',
                body_clearance_m='nearest environment.points by distance to body origin, transformed into body frame; trilinear body esdf_for_env; ignore invalid/out-of-grid samples; NaN if none remain',
                no_selected_footholds=dict(mechanical_margin=0., plane_angle_deg=90., xb3_angle_deg=180.,
                    collision_margin_m='per-leg mean of min(-LEG_ANKLE_SOFT_MARGIN, min(env_esdf)) minus each URDF sphere radius; included in statistics'),
                angles='degrees', **sphere_definition,
                path_sampling='global control-period time grid plus exact endpoint; direct SE(3) Bezier evaluation from control poses',
                path_progress='time_s / sum(bezier segment durations); each path independently spans [0, 1]',
                feasible_count='all hard-feasible candidates per leg; never truncated to top_k'))
        summary = comparison_report_summary(paths, summary)
        cached['comparison'] = dict(calculation=comparison_calculation, paths=paths, summary=summary)
    if need_execution:
        destination = Path(simulation_output_directory)
        destination.mkdir(parents=True, exist_ok=True)
        result, execution_summary = analyze_recording(data, destination,
            model=model, environment=environment, sphere_radii=sphere_radii)
        summary = dict(inputs=dict(optimized_path=str(optimized_path), h5_path=str(recording_path),
                                  robot_urdf=str(robot_urdf), environment_cache_file=str(environment_cache_file)),
            parameters=dict(suction_force_max=suction_force_max, friction_coefficient=friction_coefficient,
                start_time=start_time, end_time=end_time, sync_tolerance=sync_tolerance,
                execution_sample_stride=execution_sample_stride, motor_ids=motor_ids, leg_names=leg_names),
            definitions=dict(force='robot on environment = -(contact_on_robot + adhesion_on_robot)',
                normal='signed dot with support-point world normal; positive=tension',
                force_envelope='Fn<=A and 0<=Ft<=mu*(A-Fn)',
                suction_margin='A-max(Fn,0)', friction_margin='mu*max(A-Fn,0)-Ft',
                torque='statistics of absolute torque; raw signed torque retained in CSV; N*m',
                torque_variance='population variance of absolute torque; (N*m)^2',
                planning='actual call wall seconds in summary; milliseconds in violin and statistics CSV; failures included',
                rpy='fixed-axis xyz; R=Rz(yaw)*Ry(pitch)*Rx(roll); degrees; continuous equivalent branches per interval',
                component_error='actual - planned; angle differences wrapped to shortest branch',
                collision_feedback='measured motor angles and nearest measured world pose within sync_tolerance and same RUNNING segment',
                normal_angles=normal_angle_definition,
                **sphere_definition), execution=execution_summary)
        cached['execution'] = dict(result=result, summary=summary)
    save_analysis_cache(cache_path, cached)
    render_analysis(cached)


if __name__ == '__main__':
    main()
