#!/usr/bin/env python3
"""Compare migrated scene geometry, styles, playback and swing math to source.

Builds off-screen actors without rendering; no display server is required.
"""
import argparse
import sys
import types
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for package in ('hex_kinematic', 'map_robot_voxles', 'hex_se3', 'hex_expert'):
    sys.path.insert(0, str(ROOT / 'src' / package / 'src'))


def reference(source, name):
    text = (source / (name + '.py')).read_text()
    text = text.replace('from legged_gym import LEGGED_GYM_ROOT_DIR',
                        'LEGGED_GYM_ROOT_DIR = '+repr(str(source.parents[1])))
    text = text.replace('from legged_gym import EXPERT_COMPLEX_DIR',
                        'EXPERT_COMPLEX_DIR = '+repr(str(source)))
    text = text.replace('from legged_gym.expert_complex_utils import HexState, Kinematic',
                        'from map_robot_voxles import HexState\nfrom hex_kinematic import Kinematic')
    text = text.replace('from legged_gym.expert_complex_utils.env_robot_voxels import Voxels',
                        'from map_robot_voxles import Voxels')
    text = text.replace('from legged_gym.expert_complex_utils.se3_animation_vis import (',
                        'from reference_se3_animation_vis import (')
    module = types.ModuleType('reference_' + name)
    sys.modules[module.__name__] = module
    exec(compile(text, str(source / (name + '.py')), 'exec'), module.__dict__)
    return module


def compare_scenes(first, second):
    """Check every geometric actor, text actor, camera and rendering property."""
    def normalized(plotter):
        actors = {}
        number = 0
        for name, actor in plotter.actors.items():
            if 'Addr=' in name:
                name = 'anonymous_{}'.format(number)
                number += 1
            actors[name] = actor
        return actors
    left, right = normalized(first), normalized(second)
    assert set(left) == set(right), set(left) ^ set(right)
    for name, a in left.items():
        b = right[name]
        if hasattr(a, 'mapper') and hasattr(a.mapper, 'dataset'):
            x, y = a.mapper.dataset, b.mapper.dataset
            np.testing.assert_allclose(x.points, y.points, atol=1e-10)
            if hasattr(x, 'faces'):
                np.testing.assert_array_equal(x.faces, y.faces)
            for field in x.array_names:
                np.testing.assert_array_equal(x[field], y[field])
            for prop in ('color', 'opacity', 'point_size', 'line_width', 'render_points_as_spheres'):
                assert getattr(a.prop, prop) == getattr(b.prop, prop), (name, prop)
            assert a.GetVisibility() == b.GetVisibility(), name
        elif hasattr(a, 'GetInput'):
            assert a.GetInput() == b.GetInput(), name
        elif hasattr(a, 'GetText'):
            for index in range(4):
                assert a.GetText(index) == b.GetText(index), (name, index)
    np.testing.assert_allclose(np.asarray(list(first.camera_position), dtype=float),
                               np.asarray(list(second.camera_position), dtype=float), atol=1e-10)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True,
                        help='original expert_complex_utils directory')
    args = parser.parse_args()
    from hex_se3 import se3_animation_vis as animation, se3_static_vis as static
    from hex_se3.runtime import build_hex_state, load_scene_config
    from hex_expert import swing_traj_vis as swing
    old_animation = reference(args.source, 'se3_animation_vis')
    old_static = reference(args.source, 'se3_static_vis')
    old_swing = reference(args.source, 'swing_traj_vis')
    directory = ROOT / 'src/hex_se3/data/trajectories'
    for path in directory.glob('*.json'):
        assert path.read_bytes() == (args.source / 'SE3_path' / path.name).read_bytes()
        animation.load_se3_path_json(path)
    print('PASS: all five source trajectories match and load', flush=True)
    state, _, _ = build_hex_state(load_scene_config(ROOT / 'src/hex_se3/config/complex_surface4.yaml'))
    path = directory / 'optimized_cma_es_torch_path_20261105_183455_665425.json'
    a = old_animation.SE3PathVisualizer(state, old_animation.load_se3_path_json(path), map_stl=animation.DEFAULT_MAP_STL)
    b = animation.SE3PathVisualizer(state, animation.load_se3_path_json(path))
    p, q = a.build_scene(off_screen=True), b.build_scene(off_screen=True)
    try:
        for ratio in (0., 0.5, 1.):
            for viewer in (a, b):
                viewer.playback.current_time = ratio * viewer.playback.active.duration
                viewer._update_frame()
            compare_scenes(p, q)
        for viewer in (a, b):
            viewer._reset()
            viewer._step(1)
            viewer._switch_source()
            viewer._toggle_landings()
            viewer._toggle_follow()
            viewer._change_speed(1.25)
        compare_scenes(p, q)
        b.playback.playing = True
        b.playback.advance(1e6)
        assert not b.playback.playing
        assert b.playback.current_time == b.playback.active.duration
    finally:
        p.close()
        q.close()
    print('PASS: animation geometry/styles/camera/text at start/middle/end and controls', flush=True)
    old_static.PATH_FILE = [directory / 'feasibility_teleop_demo_20261105_220311.json']
    old_static.MAP_STL = static.MAP_STL
    a = old_static.SE3StaticVisualizer(old_static.load_paths(), state)
    b = static.SE3StaticVisualizer(static.load_paths(), state)
    p, q = a.build_scene(off_screen=True), b.build_scene(off_screen=True)
    try:
        a.update_camera_position()
        b.update_camera_position()
        compare_scenes(p, q)
    finally:
        p.close()
        q.close()
    print('PASS: static five-pose scene geometry/styles/camera/text', flush=True)
    b = swing.SwingTrajectoryVisualizer()
    old_swing.WORKSPACE_CACHE = swing.WORKSPACE_CACHE
    old_swing.WORKSPACE_MIN_B = swing.WORKSPACE_MIN_B
    old_swing.WORKSPACE_VOXEL_SCALE = swing.WORKSPACE_VOXEL_SCALE
    a = old_swing.SwingTrajectoryVisualizer()
    for x, y in zip(a.swings, b.swings):
        np.testing.assert_allclose(x.optimized.c, y.optimized.c, atol=1e-10)
        np.testing.assert_allclose([x.initial_cost, x.optimized_cost], [y.initial_cost, y.optimized_cost], atol=1e-10)
    p, q = a.build_scene(off_screen=True), b.build_scene(off_screen=True)
    try:
        compare_scenes(p, q)
    finally:
        p.close()
        q.close()
    print('PASS: swing optimization and scene geometry/styles/camera/text', flush=True)


if __name__ == '__main__':
    main()
