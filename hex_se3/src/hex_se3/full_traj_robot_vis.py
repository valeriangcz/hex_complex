"""H5 feedback-driven STL robot snapshots and world-frame trajectories.

Importing this module performs no file I/O and creates no render window.
Snapshot indices below are zero-based indices into SNAPSHOT_TIMES_S.
"""
from __future__ import annotations

import sys
sys.path.extend(["/home/val/BIH_ws/hex_complex/src/hex_runner/src",
                 "/home/val/BIH_ws/hex_complex/src/hex_kinematic/src",
                 "/home/val/BIH_ws/hex_complex/src/map_robot_voxles/src",
                 "/home/val/BIH_ws/hex_complex/src/hex_se3/src"])


import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


# ======================== 用户配置 ========================
WORKSPACE_ROOT = Path(__file__).resolve().parents[4]
H5_FILE = WORKSPACE_ROOT / 'data/h5_log/complex_20261204_213421_736051_f590da9a.h5'
ROBOT_URDF = WORKSPACE_ROOT/'src/hex_kinematic/resources/hex_magnetic/urdf/hex_all_magnetic_colored.urdf'  # None：读取 H5 config_json 中的 robot_urdf
REFERENCE_PATH = None  # None：读取 H5 reference_path 中的输入 JSON 路径
MAP_STL = WORKSPACE_ROOT / 'src/map_robot_voxles/resources/maps/ship_hull_for_view_aligned.STL'
OUTPUT_DIRECTORY = WORKSPACE_ROOT / 'data/recording_visualization'  # 自动追加 H5 文件名
SNAPSHOT_TIMES_S = [0,50,100,150,200,250,280,330,350,380]  # 相对首次 RUNNING 的主机接收时间
SWING_LEGS_BY_SNAPSHOT = {2: ['rf'], 5: ['lb']}
enable_all_swing = True  # True：整份 H5 的全部摆动；False：按 SWING_LEGS_BY_SNAPSHOT 选择
SYNC_TOLERANCE_S = .05
MAX_SOURCE_GAP_S = .25
REFERENCE_SAMPLE_DT = .1
FRAME_TIME_STEP_S = 30.
FRAME_SIZE = .07  # m
SHOW_MAP = True
SHOW_REFERENCE = True
SHOW_MEASURED = True
SHOW_FRAMES = True
SHOW_LANDINGS = True
SHOW_ROBOTS = True
SHOW_SWINGS = True
SHOW_LABELS = False
MAP_OPACITY = 1.0
ROBOT_OPACITY = 1.
REFERENCE_COLOR = '#007F86'
MEASURED_COLOR = "#8C3FA8"
LEG_COLORS = ('#426B9A', '#C17C50', '#638568', '#8A659C', '#B3984C', '#398D95')
PATH_LINE_WIDTH = 10.
SWING_LINE_WIDTH = 6.  # 实测摆动轨迹线宽；规划虚线为此值 + 1
SWING_OPACITY = 0.2  # 摆动轨迹透明度：0 完全透明，1 不透明；规划和实测共用
LANDING_POINT_SIZE = 3.
DASH_LENGTH = .015  # 规划摆动轨迹虚线的线段/间隙长度，m
WINDOW_SIZE = (1920, 1080)
BACKGROUND = 'white'
CAMERA_POSITION = None  # (相机位置, 观察目标, up)，None 为场景等轴测视角
ENABLE_SHADOWS = False  # VTK 9.3 的阴影 pass 与轨迹线/点混合场景存在 shader 问题；可按环境开启
ENABLE_PBR = False  # 无 HDR 环境反射时，Phong 比金属 PBR 更明亮稳定
METALLIC = .15
ROUGHNESS = .6
SMOOTH_FEATURE_ANGLE = 45.  # 小于此夹角的面共享平滑法线，保留直角等机械锐边
ROBOT_AMBIENT = .35
ROBOT_DIFFUSE = .55
ROBOT_SPECULAR = .04
ROBOT_SPECULAR_POWER = 20.
CAMERA_LIGHT_INTENSITY = .35  # 随相机转动的补光，避免背光面发黑
MATERIAL_STYLES = {
    'colored_aluminum': dict(specular=.28, specular_power=60., metallic=.65, roughness=.35),
    'colored_chassis': dict(specular=.10, specular_power=35., metallic=.05, roughness=.75),
    'colored_motor': dict(specular=.05, specular_power=25., metallic=.05, roughness=.8),
    'colored_handle': dict(specular=.06, specular_power=25., metallic=0., roughness=.8),
    'colored_hardware': dict(specular=.3, specular_power=65., metallic=.7, roughness=.3),
    'colored_magnet': dict(specular=.18, specular_power=40., metallic=.45, roughness=.45),
    'colored_switch_red': dict(specular=.16, specular_power=45., metallic=0., roughness=.5),
}
# ==========================================================

PASSIVE_PARTS = ('ball1', 'ball2', 'suck')
MOTOR_PARTS = ('thigh', 'knee', 'ankle')


def resolve_resource(value, base=None):
    value = str(value)
    if value.startswith('package://'):
        package, relative = value[len('package://'):].split('/', 1)
        path = WORKSPACE_ROOT / 'src' / package / relative
        if not path.is_file():
            import rospkg
            path = Path(rospkg.RosPack().get_path(package)) / relative
    else:
        path = Path(value).expanduser()
        if not path.is_absolute():
            path = (base or WORKSPACE_ROOT) / path
    path = path.resolve()
    if not path.is_file():
        raise FileNotFoundError(str(path))
    return path


def origin_matrix(node):
    result = np.eye(4)
    if node is not None:
        result[:3, 3] = np.fromstring(node.get('xyz', '0 0 0'), sep=' ')
        result[:3, :3] = Rotation.from_euler('xyz', np.fromstring(node.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return result


def prepare_surface(mesh):
    """Weld STL seams and rebuild shading normals without moving the surface."""
    return mesh.clean(tolerance=0., absolute=True).compute_normals(
        point_normals=True, cell_normals=True, split_vertices=True,
        feature_angle=SMOOTH_FEATURE_ANGLE, consistent_normals=True,
        auto_orient_normals=True, inplace=False)


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray


@dataclass
class Visual:
    link: str
    origin: np.ndarray
    kind: str
    parameters: dict
    rgba: tuple
    material_name: str = ''


class URDFVisualModel:
    """URDF visual/FK reader; no ROS, physics or voxel model is needed."""

    def __init__(self, path):
        self.path = resolve_resource(path)
        root = ET.parse(self.path).getroot()
        self.links = {node.get('name') for node in root.findall('link')}
        self.parents, self.joints = {}, {}
        for node in root.findall('joint'):
            kind = node.get('type')
            if kind not in ('fixed', 'revolute', 'continuous'):
                raise ValueError('Unsupported joint type: '+str(kind))
            axis_node = node.find('axis')
            axis = np.fromstring(axis_node.get('xyz', '1 0 0') if axis_node is not None else '1 0 0', sep=' ')
            if kind != 'fixed':
                if not np.isfinite(axis).all() or np.linalg.norm(axis) <= 0:
                    raise ValueError('Invalid joint axis: '+node.get('name'))
                axis /= np.linalg.norm(axis)
            joint = Joint(node.get('name'), node.find('parent').get('link'), node.find('child').get('link'),
                          kind, origin_matrix(node.find('origin')), axis)
            if joint.child in self.parents:
                raise ValueError('Multiple parents for link: '+joint.child)
            self.parents[joint.child] = joint
            self.joints[joint.name] = joint
        if self.links-set(self.parents) != {'body'}:
            raise ValueError('Expected a single URDF body root')
        colors = {node.get('name'): tuple(map(float, node.find('color').get('rgba').split()))
                  for node in root.findall('material') if node.find('color') is not None}
        self.visuals = []
        for link in root.findall('link'):
            for node in link.findall('visual'):
                geometry = node.find('geometry')
                if geometry is None or len(geometry) != 1:
                    raise ValueError('Expected one visual geometry: '+link.get('name'))
                shape = geometry[0]
                if shape.tag not in ('mesh', 'sphere', 'cylinder', 'box'):
                    raise ValueError('Unsupported visual geometry: '+shape.tag)
                parameters = dict(shape.attrib)
                if shape.tag == 'mesh':
                    parameters['filename'] = resolve_resource(parameters['filename'], self.path.parent)
                material = node.find('material')
                color = None if material is None else material.find('color')
                rgba = tuple(map(float, color.get('rgba').split())) if color is not None else colors.get(
                    material.get('name') if material is not None else '', (.75, .75, .75, 1.))
                self.visuals.append(Visual(link.get('name'), origin_matrix(node.find('origin')), shape.tag,
                                           parameters, rgba, material.get('name', '') if material is not None else ''))
        self._meshes = {}

    def link_pose(self, link, angles, world_pose=None, cache=None):
        cache = {} if cache is None else cache
        if link in cache:
            return cache[link]
        if link == 'body':
            pose = np.eye(4) if world_pose is None else np.asarray(world_pose)
        else:
            joint = self.parents[link]
            motion = np.eye(4)
            if joint.kind != 'fixed':
                motion[:3, :3] = Rotation.from_rotvec(joint.axis*angles.get(joint.name, 0.)).as_matrix()
            pose = self.link_pose(joint.parent, angles, world_pose, cache) @ joint.origin @ motion
        cache[link] = pose
        return pose

    def base_point(self, leg, point):
        """Leg B frame -> body via the fixed hip mounting transform."""
        base = self.joints['j_'+leg+'_thigh'].origin
        return base[:3, :3] @ point+base[:3, 3]

    def mesh(self, visual):
        import pyvista as pv
        key = (visual.kind, tuple(sorted((k, str(v)) for k, v in visual.parameters.items())))
        if key not in self._meshes:
            p = visual.parameters
            if visual.kind == 'mesh':
                mesh = pv.read(p['filename'])
                mesh = mesh.scale(np.fromstring(p.get('scale', '1 1 1'), sep=' '), inplace=False)
            elif visual.kind == 'sphere':
                mesh = pv.Sphere(radius=float(p['radius']))
            elif visual.kind == 'cylinder':
                mesh = pv.Cylinder(radius=float(p['radius']), height=float(p['length']), direction=(0, 0, 1))
            else:
                x, y, z = np.fromstring(p['size'], sep=' ')/2
                mesh = pv.Box(bounds=(-x, x, -y, y, -z, z))
            self._meshes[key] = prepare_surface(mesh)
        return self._meshes[key]


def nearest_index(times, query):
    high = min(int(np.searchsorted(times, query)), len(times)-1)
    low = max(high-1, 0)
    return low if abs(int(times[low])-int(query)) <= abs(int(times[high])-int(query)) else high


def segment_ids(phases, resets):
    active = phases == 'RUNNING'
    starts = active & np.r_[True, (~active[:-1]) | (resets[1:] != resets[:-1])]
    return np.where(active, np.cumsum(starts)-1, -1)


@dataclass
class Snapshot:
    index: int
    requested_s: float
    actual_s: float
    received_ns: int
    segment: int
    planning_index: int
    pose: np.ndarray
    motor: np.ndarray
    servo: np.ndarray
    source_stamps: dict

    def angles(self, leg_names):
        values = {f'j_{leg}_{part}': float(angle) for leg, row in zip(leg_names, self.motor)
                  for part, angle in zip(MOTOR_PARTS, row)}
        values.update({f'j_{leg}_foot': float(angle) for leg, angle in zip(leg_names, self.servo)})
        return values


class Recording:
    def __init__(self, path):
        import h5py
        self.path = resolve_resource(path)
        fields = {
            'runner': ('received_ns', 'phase', 'reset_count'),
            'feedback/pose': ('received_ns', 'position', 'quaternion_xyzw', 'valid', 'frame_id'),
            'feedback/motor': ('received_ns', 'position', 'valid'),
            'feedback/servo': ('received_ns', 'position', 'valid'),
            'planning': ('received_ns', 'stance', 'target_pose', 'target_valid', 'trajectory_id',
                         'trajectory_index', 'landing_world'),
            'trajectories/feet': ('id', 'leg', 'offset', 'length'),
        }
        with h5py.File(self.path, 'r') as stream:
            if stream.attrs.get('schema_version') != 2:
                raise ValueError('Only schema_version=2 H5 recordings are supported')
            if not stream.attrs.get('normal_close', False) or stream.attrs.get('incomplete', True):
                raise ValueError('H5 recording is incomplete or was not closed normally')
            self.attributes = dict(stream.attrs)
            self.leg_names = tuple(json.loads(stream.attrs['leg_names']))
            self.config = json.loads(stream.attrs['config_json'])
            self.data = {}
            for group, names in fields.items():
                values = {}
                for name in names:
                    dataset = stream[group+'/'+name]
                    values[name] = dataset.asstr()[:] if dataset.dtype.kind in ('S', 'O', 'U') else dataset[:]
                lengths = {len(value) for value in values.values()}
                if len(lengths) != 1 or (not next(iter(lengths)) and group != 'trajectories/feet'):
                    raise ValueError('Empty or inconsistent H5 stream: '+group)
                if 'received_ns' in values and np.any(np.diff(values['received_ns']) < 0):
                    raise ValueError('Unordered H5 stream: '+group)
                self.data[group] = values
            self.feet_points = stream['trajectories/feet_points'][:]
        if len(self.leg_names) != 6 or len(set(self.leg_names)) != 6:
            raise ValueError('Expected six distinct leg names')
        runner = self.data['runner']
        if not np.array_equal(runner['received_ns'], self.data['planning']['received_ns']):
            raise ValueError('runner and planning rows must align')
        self.segments = segment_ids(runner['phase'], runner['reset_count'])
        running = np.flatnonzero(self.segments >= 0)
        if not len(running):
            raise ValueError('H5 recording has no RUNNING interval')
        self.origin_ns = int(runner['received_ns'][running[0]])
        self.versions = {}
        table = self.data['trajectories/feet']
        for identifier, leg, offset, length in zip(*(table[key] for key in ('id', 'leg', 'offset', 'length'))):
            if not (0 <= leg < 6 and 0 <= offset <= offset+length <= len(self.feet_points)):
                raise ValueError('Invalid foot trajectory offset/length/leg')
            if int(identifier) in self.versions:
                raise ValueError('Duplicate foot trajectory version ID')
            self.versions[int(identifier)] = (int(leg), self.feet_points[offset:offset+length])
        self._stream_segments = {}

    def stream_segments(self, group):
        if group not in self._stream_segments:
            times = self.data[group]['received_ns']
            runner_times = self.data['runner']['received_ns']
            index = np.searchsorted(runner_times, times, side='right')-1
            segments = self.segments[np.clip(index, 0, len(runner_times)-1)].copy()
            segments[(index < 0) | (times > runner_times[-1])] = -1
            self._stream_segments[group] = segments
        return self._stream_segments[group]

    def measured_pose(self, index):
        stream = self.data['feedback/pose']
        position, quaternion = stream['position'][index], stream['quaternion_xyzw'][index]
        if (not stream['valid'][index] or stream['frame_id'][index] != 'world'
                or not np.isfinite(position).all() or not np.isfinite(quaternion).all()
                or np.linalg.norm(quaternion) <= 1e-12):
            raise ValueError('Invalid measured world pose')
        result = np.eye(4)
        result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
        result[:3, 3] = position
        return result

    def snapshot(self, index, seconds, tolerance=SYNC_TOLERANCE_S):
        query = self.origin_ns+round(seconds*1e9)
        runner_times = self.data['runner']['received_ns']
        ri = int(np.searchsorted(runner_times, query, side='right')-1)
        if ri < 0 or query > runner_times[-1] or self.segments[ri] < 0:
            raise ValueError('Requested time is outside RUNNING intervals')
        pi = nearest_index(self.data['feedback/pose']['received_ns'], query)
        actual_ns = int(self.data['feedback/pose']['received_ns'][pi])
        if abs(actual_ns-query)*1e-9 > tolerance:
            raise ValueError('No measured pose within synchronization tolerance')
        pose = self.measured_pose(pi)
        source_indices = {'feedback/pose': pi}
        for group in ('feedback/motor', 'feedback/servo'):
            source_indices[group] = nearest_index(self.data[group]['received_ns'], actual_ns)
        stamps = {}
        for group, source_index in source_indices.items():
            source = self.data[group]
            stamp = int(source['received_ns'][source_index])
            if (abs(stamp-actual_ns)*1e-9 > tolerance
                    or self.stream_segments(group)[source_index] != self.segments[ri]
                    or not np.all(source['valid'][source_index])):
                raise ValueError('Unsynchronized or invalid feedback: '+group)
            stamps[group] = stamp
        motor = self.data['feedback/motor']['position'][source_indices['feedback/motor']].copy()
        servo = self.data['feedback/servo']['position'][source_indices['feedback/servo']].copy()
        if motor.shape != (6, 3) or servo.shape != (6,) or not np.isfinite(motor).all() or not np.isfinite(servo).all():
            raise ValueError('Invalid measured joint angles')
        planning_index = int(np.searchsorted(runner_times, actual_ns, side='right')-1)
        return Snapshot(index, seconds, (actual_ns-self.origin_ns)*1e-9, actual_ns,
                        int(self.segments[ri]), planning_index, pose, motor, servo, stamps)


def swing_interval(recording, snapshot, leg):
    planning = recording.data['planning']
    times = planning['received_ns']
    valid = (recording.segments == snapshot.segment) & ~planning['stance'][:, leg]
    center = snapshot.planning_index
    if not valid[center]:
        return None
    first = last = center
    while first > 0 and valid[first-1] and (times[first]-times[first-1])*1e-9 <= MAX_SOURCE_GAP_S:
        first -= 1
    while last+1 < len(times) and valid[last+1] and (times[last+1]-times[last])*1e-9 <= MAX_SOURCE_GAP_S:
        last += 1
    return first, last


def all_swing_intervals(recording):
    """Each observed RUNNING swing once, split at pauses, resets and source gaps."""
    planning = recording.data['planning']
    times = planning['received_ns']
    cuts = ((np.diff(recording.segments) != 0)
            | (np.diff(times)*1e-9 > MAX_SOURCE_GAP_S))
    intervals = []
    for leg in range(len(recording.leg_names)):
        active = (recording.segments >= 0) & ~planning['stance'][:, leg]
        first = np.flatnonzero(active & np.r_[True, ~active[:-1] | cuts])
        last = np.flatnonzero(active & np.r_[~active[1:] | cuts, True])
        intervals.extend((leg, int(start), int(end)) for start, end in zip(first, last))
    return sorted(intervals, key=lambda interval: (interval[1], interval[0], interval[2]))


def planned_swing(recording, model, leg, first, last):
    planning = recording.data['planning']
    points = np.full((last-first+1, 3), np.nan)
    for k, row in enumerate(range(first, last+1)):
        identifier = int(planning['trajectory_id'][row, leg])
        version = recording.versions.get(identifier)
        index = int(planning['trajectory_index'][row, leg])
        if version is None or version[0] != leg or not 0 <= index < len(version[1]):
            continue
        pose = planning['target_pose'][row]
        local_point = version[1][index]
        if not planning['target_valid'][row] or not np.isfinite(pose).all() or not np.isfinite(local_point).all():
            continue
        body_point = model.base_point(recording.leg_names[leg], local_point)
        points[k] = pose[:3, :3] @ body_point+pose[:3, 3]
    times = (planning['received_ns'][first:last+1]-recording.origin_ns)*1e-9
    return dict(time_s=times, points=points)


def measured_swing(recording, model, leg, first, last):
    planning = recording.data['planning']
    motor = recording.data['feedback/motor']
    pose_stream = recording.data['feedback/pose']
    start_ns, end_ns = planning['received_ns'][[first, last]]
    segment = recording.segments[first]
    indices = np.flatnonzero((motor['received_ns'] >= start_ns) & (motor['received_ns'] <= end_ns)
                             & (recording.stream_segments('feedback/motor') == segment))
    points = np.full((len(indices), 3), np.nan)
    for k, index in enumerate(indices):
        time = motor['received_ns'][index]
        pi = nearest_index(pose_stream['received_ns'], time)
        if (not motor['valid'][index, leg] or not np.isfinite(motor['position'][index, leg]).all()
                or abs(int(pose_stream['received_ns'][pi])-int(time))*1e-9 > SYNC_TOLERANCE_S
                or recording.stream_segments('feedback/pose')[pi] != segment):
            continue
        try:
            pose = recording.measured_pose(pi)
        except ValueError:
            continue
        name = recording.leg_names[leg]
        angles = {f'j_{name}_{part}': float(q) for part, q in zip(MOTOR_PARTS, motor['position'][index, leg])}
        # The foot joint origin equals the controller's three-motor FK endpoint.
        # Its position does not depend on the foot/passive-joint rotations.
        points[k] = model.link_pose('l_'+name+'_foot', angles, pose)[:3, 3]
    return dict(time_s=(motor['received_ns'][indices]-recording.origin_ns)*1e-9, points=points)


def reference_curve(path, sample_dt=REFERENCE_SAMPLE_DT):
    from hex_se3.trajectory_io import load_trajectory
    document = load_trajectory(path)
    if not document.bezier_segments:
        raise ValueError('Reference JSON must contain timed Bezier segments')
    # This is display sampling of the input curve, not controller retiming.
    series = document.sample_bezier(sample_dt)
    return dict(time_s=series.time, poses=np.array([pose.A for pose in series.poses]))


def measured_body(recording):
    stream = recording.data['feedback/pose']
    poses = np.full((len(stream['received_ns']), 4, 4), np.nan)
    segments = recording.stream_segments('feedback/pose')
    for index in np.flatnonzero(segments >= 0):
        try:
            poses[index] = recording.measured_pose(index)
        except ValueError:
            pass
    return dict(time_s=(stream['received_ns']-recording.origin_ns)*1e-9, poses=poses, segments=segments)


def curve_parts(points, times, segments=None):
    """Never bridge invalid samples, source gaps, pauses or reset intervals."""
    part = []
    for i, point in enumerate(points):
        finite = np.isfinite(point).all()
        interrupted = (not finite or (i > 0 and (
            times[i]-times[i-1] > MAX_SOURCE_GAP_S
            or (segments is not None and segments[i] != segments[i-1]))))
        if interrupted:
            if len(part) >= 2:
                yield np.asarray(part)
            part = []
        if finite:
            part.append(point)
    if len(part) >= 2:
        yield np.asarray(part)


def dashed_parts(points, length=DASH_LENGTH):
    """Create actual disjoint cells; OpenGL line-stipple is not required."""
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    keep = np.r_[True, np.diff(distance) > 1e-12]
    distance, points = distance[keep], points[keep]
    if len(distance) < 2:
        return
    for start in np.arange(0., distance[-1], 2*length):
        stop = min(start+length, distance[-1])
        query = np.r_[start, distance[(distance > start) & (distance < stop)], stop]
        yield np.column_stack([np.interp(query, distance, points[:, axis]) for axis in range(3)])


def curve_mesh(curves, *, dashed=False):
    """Batch independent curves/dashes into disjoint polyline cells in one mesh."""
    import pyvista as pv
    points, cells = [], []
    offset = 0
    for curve in curves:
        for part in curve_parts(curve['points'], curve['time_s'], curve.get('segments')):
            for line in dashed_parts(part, DASH_LENGTH) if dashed else (part,):
                points.append(line)
                cells.append(np.r_[len(line), np.arange(offset, offset+len(line), dtype=np.int64)])
                offset += len(line)
    if not points:
        return None
    return pv.PolyData(np.concatenate(points), lines=np.concatenate(cells))


def finite_json(value):
    """Represent missing samples as JSON null instead of nonstandard NaN."""
    if isinstance(value, dict):
        return {key: finite_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(item) for item in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if np.isfinite(value) else None
    return value


class SnapshotViewer:
    def __init__(self, recording, model, map_file, reference_file, times, swing_legs, output,
                 *, enable_all_swing=False):
        self.recording, self.model = recording, model
        self.map_file, self.reference_file = map_file, reference_file
        self.output = Path(output)
        if not isinstance(enable_all_swing, bool):
            raise ValueError('enable_all_swing must be a bool')
        self.enable_all_swing = enable_all_swing
        self.snapshots, self.skipped, self.swings = [], [], []
        if (not times or any(isinstance(t, bool) or not np.isfinite(t) or t < 0 for t in times)
                or len(set(times)) != len(times)):
            raise ValueError('Snapshot times must be finite, nonnegative and distinct')
        for index, legs in (() if self.enable_all_swing else swing_legs.items()):
            if (isinstance(index, bool) or not isinstance(index, int) or not 0 <= index < len(times)
                    or any(leg not in recording.leg_names for leg in legs)):
                raise ValueError('Invalid snapshot index or leg in SWING_LEGS_BY_SNAPSHOT')
        for index, seconds in enumerate(times):
            try:
                snapshot = recording.snapshot(index, seconds)
            except ValueError as error:
                self.skipped.append(dict(index=index, requested_s=seconds, reason=str(error)))
                print('Skip snapshot %d at %.3f s: %s' % (index, seconds, error), flush=True)
                continue
            self.snapshots.append(snapshot)
            if SHOW_SWINGS and not self.enable_all_swing:
                for name in swing_legs.get(index, []):
                    leg = recording.leg_names.index(name)
                    interval = swing_interval(recording, snapshot, leg)
                    if interval is None:
                        print('Snapshot %d: %s is in stance; no swing curve' % (index, name), flush=True)
                        continue
                    first, last = interval
                    self.append_swing(leg, first, last, snapshot_index=index)
        if not self.snapshots:
            raise ValueError('No valid synchronized snapshots')
        if SHOW_SWINGS and self.enable_all_swing:
            intervals = all_swing_intervals(recording)
            for count, (leg, first, last) in enumerate(intervals, 1):
                self.append_swing(leg, first, last)
                if count % 100 == 0 or count == len(intervals):
                    print('Prepared swing intervals: %d/%d' % (count, len(intervals)), flush=True)
        self.reference = reference_curve(reference_file) if SHOW_REFERENCE else None
        self.measured = measured_body(recording) if SHOW_MEASURED else None
        self.plotter = None

    def append_swing(self, leg, first, last, snapshot_index=None):
        recording = self.recording
        times = recording.data['planning']['received_ns']
        self.swings.append(dict(snapshot_index=snapshot_index, leg=recording.leg_names[leg],
            segment=int(recording.segments[first]),
            start_s=float((times[first]-recording.origin_ns)*1e-9),
            end_s=float((times[last]-recording.origin_ns)*1e-9),
            planned=planned_swing(recording, self.model, leg, first, last),
            measured=measured_swing(recording, self.model, leg, first, last)))

    def add_curves(self, curves, color, label, width, dashed=False, name=None, opacity=1.):
        mesh = curve_mesh(curves, dashed=dashed)
        if mesh is None:
            return False
        self.plotter.add_mesh(mesh, color=color, line_width=width,
                              label=label, lighting=False, name=name, opacity=opacity)
        return True

    def add_curve(self, curve, color, label, width, dashed=False, opacity=1.):
        return self.add_curves((curve,), color, label, width, dashed=dashed, opacity=opacity)

    def add_swings(self):
        if self.enable_all_swing:
            for leg, color in zip(self.recording.leg_names, LEG_COLORS):
                swings = [swing for swing in self.swings if swing['leg'] == leg]
                for kind, dashed, width in (('measured', False, SWING_LINE_WIDTH),
                                            ('planned', True, SWING_LINE_WIDTH+1)):
                    label = leg+' '+kind+(' (dashed)' if dashed else ' swing')
                    self.add_curves((swing[kind] for swing in swings), color, label, width,
                                    dashed=dashed, name=f'swing_{leg}_{kind}', opacity=SWING_OPACITY)
        else:
            for swing in self.swings:
                color = LEG_COLORS[self.recording.leg_names.index(swing['leg'])]
                prefix = '%d / %s' % (swing['snapshot_index'], swing['leg'])
                self.add_curve(swing['measured'], color, prefix+' measured swing', SWING_LINE_WIDTH,
                               opacity=SWING_OPACITY)
                self.add_curve(swing['planned'], color, prefix+' planned (dashed)', SWING_LINE_WIDTH+1,
                               dashed=True, opacity=SWING_OPACITY)

    def add_frame(self, pose):
        import pyvista as pv
        for axis, color in enumerate(('red', 'green', 'blue')):
            arrow = pv.Arrow(start=pose[:3, 3], direction=pose[:3, axis], scale=FRAME_SIZE)
            self.plotter.add_mesh(arrow, color=color, smooth_shading=True)

    def build_scene(self, off_screen=False):
        import pyvista as pv
        self.plotter = plot = pv.Plotter(off_screen=off_screen, window_size=WINDOW_SIZE, lighting='none')
        plot.set_background(BACKGROUND)
        if SHOW_MAP:
            plot.add_mesh(prepare_surface(pv.read(self.map_file)), color='#C0C3C6', opacity=MAP_OPACITY,
                          ambient=.4, diffuse=.6, specular=.03, smooth_shading=True,
                          show_edges=False, name='environment')
        if self.reference is not None:
            self.add_curve(dict(points=self.reference['poses'][:, :3, 3], time_s=self.reference['time_s']),
                           REFERENCE_COLOR, 'Input JSON reference', PATH_LINE_WIDTH)
        if self.measured is not None:
            self.add_curve(dict(points=self.measured['poses'][:, :3, 3], time_s=self.measured['time_s'],
                                segments=self.measured['segments']),
                           MEASURED_COLOR, 'Measured body', PATH_LINE_WIDTH)
        if SHOW_FRAMES:
            for curve in (self.reference, self.measured):
                if curve is None:
                    continue
                for time in np.arange(0., curve['time_s'][-1]+1e-9, FRAME_TIME_STEP_S):
                    index = nearest_index(curve['time_s'], time)
                    if (abs(curve['time_s'][index]-time) <= max(REFERENCE_SAMPLE_DT, SYNC_TOLERANCE_S)
                            and np.isfinite(curve['poses'][index]).all()):
                        self.add_frame(curve['poses'][index])
        if SHOW_LANDINGS:
            planning = self.recording.data['planning']
            for leg, color in enumerate(LEG_COLORS):
                points = planning['landing_world'][self.recording.segments >= 0, leg]
                points = np.unique(points[np.isfinite(points).all(axis=1)], axis=0)
                if len(points):
                    plot.add_points(points, color=color, point_size=LANDING_POINT_SIZE, render_points_as_spheres=True)
        for snapshot in self.snapshots:
            if SHOW_ROBOTS:
                transforms = {}
                angles = snapshot.angles(self.recording.leg_names)
                for number, visual in enumerate(self.model.visuals):
                    transform = self.model.link_pose(visual.link, angles, snapshot.pose, transforms) @ visual.origin
                    style = dict(ambient=ROBOT_AMBIENT, diffuse=ROBOT_DIFFUSE, specular=ROBOT_SPECULAR,
                                 specular_power=ROBOT_SPECULAR_POWER, metallic=METALLIC, roughness=ROUGHNESS)
                    style.update(MATERIAL_STYLES.get(visual.material_name, {}))
                    actor = plot.add_mesh(self.model.mesh(visual), color=visual.rgba[:3],
                        opacity=visual.rgba[3]*ROBOT_OPACITY, smooth_shading=True, pbr=ENABLE_PBR,
                        show_edges=False, name=f'snapshot_{snapshot.index}_{number}', **style)
                    if not ENABLE_PBR:
                        actor.prop.interpolation = 'phong'
                    actor.user_matrix = transform
            if SHOW_LABELS:
                plot.add_point_labels(snapshot.pose[None, :3, 3]+[0., 0., .14],
                    [f'{snapshot.index}: {snapshot.actual_s:.2f} s'], show_points=False,
                    always_visible=True, font_size=14, shape_opacity=.6, margin=3)
        self.add_swings()
        center = np.mean([snapshot.pose[:3, 3] for snapshot in self.snapshots], axis=0)
        for offset, intensity in (((-3., -4., 6.), .75), ((4., 3., 4.), .35)):
            light = pv.Light(position=center+offset, focal_point=center, intensity=intensity, light_type='scene light')
            light.positional = False
            plot.add_light(light)
        plot.add_light(pv.Light(light_type='headlight', intensity=CAMERA_LIGHT_INTENSITY))
        plot.enable_anti_aliasing('fxaa')
        if ENABLE_SHADOWS:
            plot.enable_shadows()
        plot.add_axes()
        if SHOW_LABELS and (
            self.reference is not None or self.measured is not None or self.swings):
            plot.add_legend(bcolor='white', size=(.30, .28 if self.enable_all_swing else .17))
        if CAMERA_POSITION is None:
            plot.view_isometric()
            plot.reset_camera()
        else:
            plot.camera_position = CAMERA_POSITION
        plot.reset_camera_clipping_range()
        plot.add_key_event('s', self.save)
        return plot

    def save(self):
        if self.plotter is None:
            raise RuntimeError('Build the scene before exporting')
        self.output.mkdir(parents=True, exist_ok=True)
        image = self.output/'full_traj_snapshots.png'
        self.plotter.screenshot(str(image), return_img=False)
        metadata = dict(h5=str(self.recording.path), robot_urdf=str(self.model.path),
            map_stl=str(self.map_file), reference_json=str(self.reference_file),
            leg_names=list(self.recording.leg_names), sync_tolerance_s=SYNC_TOLERANCE_S,
            time_origin_received_ns=self.recording.origin_ns,
            time_basis='host received_ns, relative to first RUNNING; seconds',
            passive_joint_approximation={part: 0. for part in PASSIVE_PARTS},
            foot_point='l_<leg>_foot joint origin, matching the three-motor controller FK endpoint',
            camera_position=[[float(x) for x in row] for row in self.plotter.camera_position],
            rendering=dict(shadows=ENABLE_SHADOWS, pbr=ENABLE_PBR, map_opacity=MAP_OPACITY,
                           swing_line_width=SWING_LINE_WIDTH, swing_planned_line_width=SWING_LINE_WIDTH+1,
                           swing_opacity=SWING_OPACITY,
                           smooth_feature_angle=SMOOTH_FEATURE_ANGLE, ambient=ROBOT_AMBIENT,
                           diffuse=ROBOT_DIFFUSE, specular=ROBOT_SPECULAR,
                           camera_light_intensity=CAMERA_LIGHT_INTENSITY),
            enable_all_swing=self.enable_all_swing, show_swings=SHOW_SWINGS,
            skipped=self.skipped, snapshots=[], swings=[])
        for snapshot in self.snapshots:
            metadata['snapshots'].append(dict(index=snapshot.index, requested_s=snapshot.requested_s,
                actual_s=snapshot.actual_s, segment=snapshot.segment, source_received_ns=snapshot.source_stamps,
                pose_world=snapshot.pose.tolist(), motor_rad=snapshot.motor.tolist(), servo_rad=snapshot.servo.tolist()))
        for swing in self.swings:
            metadata['swings'].append(dict(snapshot_index=swing['snapshot_index'], leg=swing['leg'],
                segment=swing['segment'], start_s=swing['start_s'], end_s=swing['end_s'],
                **{kind: dict(time_s=swing[kind]['time_s'].tolist(), points=swing[kind]['points'].tolist(),
                              valid_count=int(np.isfinite(swing[kind]['points']).all(axis=1).sum()))
                   for kind in ('planned', 'measured')}))
        (self.output/'snapshots.json').write_text(
            json.dumps(finite_json(metadata), ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
        print('Saved snapshot scene: '+str(image), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--h5', type=Path, default=H5_FILE)
    parser.add_argument('--urdf', type=Path, default=ROBOT_URDF)
    parser.add_argument('--map-stl', type=Path, default=MAP_STL)
    parser.add_argument('--reference-path', type=Path, default=REFERENCE_PATH)
    parser.add_argument('--times', type=float, nargs='+', default=SNAPSHOT_TIMES_S)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--off-screen', action='store_true', help='Render and export without an interactive window')
    args = parser.parse_args(argv)
    for name, value in (('SYNC_TOLERANCE_S', SYNC_TOLERANCE_S), ('MAX_SOURCE_GAP_S', MAX_SOURCE_GAP_S),
                        ('REFERENCE_SAMPLE_DT', REFERENCE_SAMPLE_DT), ('FRAME_TIME_STEP_S', FRAME_TIME_STEP_S),
                        ('FRAME_SIZE', FRAME_SIZE), ('DASH_LENGTH', DASH_LENGTH),
                        ('SWING_LINE_WIDTH', SWING_LINE_WIDTH)):
        if not np.isfinite(value) or value <= 0:
            parser.error(name+' must be finite and positive')
    if not np.isfinite(SWING_OPACITY) or not 0 <= SWING_OPACITY <= 1:
        parser.error('SWING_OPACITY must be a finite number between 0 and 1')
    record = Recording(args.h5)
    model = URDFVisualModel(args.urdf or record.config['robot_urdf'])
    reference = resolve_resource(args.reference_path or record.attributes['reference_path'])
    output = args.output_dir or OUTPUT_DIRECTORY/record.path.stem
    # A custom shorter time list naturally omits defaults referring to later snapshots.
    swing_legs = {index: legs for index, legs in SWING_LEGS_BY_SNAPSHOT.items() if index < len(args.times)}
    viewer = SnapshotViewer(record, model, resolve_resource(args.map_stl), reference, args.times, swing_legs, output,
                            enable_all_swing=enable_all_swing)
    print('Rendering %d synchronized feedback snapshots and %d swing intervals; '
          'ball1/ball2/suck angles are approximated as zero.'
          % (len(viewer.snapshots), len(viewer.swings)), flush=True)
    plotter = viewer.build_scene(off_screen=args.off_screen)
    try:
        plotter.show(auto_close=False, interactive=not args.off_screen)
        viewer.save()
    finally:
        plotter.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

