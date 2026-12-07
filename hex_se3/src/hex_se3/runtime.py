"""Explicit resource resolution shared by SE(3) command-line applications."""

from pathlib import Path

import numpy as np
from spatialmath import SE3

from hex_kinematic import Kinematic
from map_robot_voxles import HexState
from map_robot_voxles.cache_tools import (
    DEFAULT_BRANCHES_INDEX, load_config, resolve_path, validate_branches_index,
)


def load_scene_config(path):
    path = Path(path).expanduser().resolve()
    config = load_config(path)
    config["branches_index"] = validate_branches_index(
        config.get("branches_index", DEFAULT_BRANCHES_INDEX)
    ).tolist()
    config["_config_file"] = path
    config["_workspace_root"] = Path(config["_workspace_root"])
    return config


def scene_path(config, key):
    value = Path(config[key]).expanduser()
    if not value.is_absolute():
        value = config["_workspace_root"] / value
    return value.resolve()


def build_initial_pose(scene_config, *, xyz=None, rpy_deg=None):
    """Resolve CLI/config defaults into W_T_R (world metres, XYZ RPY degrees).

    Each explicit CLI vector overrides its initial_pose field independently.
    R = Rz(yaw) @ Ry(pitch) @ Rx(roll), matching SciPy's extrinsic 'xyz'.
    """
    initial_pose = scene_config.get("initial_pose", {})
    if not isinstance(initial_pose, dict):
        raise ValueError("initial_pose must be a YAML object")

    def vector(field, override, default):
        value = override if override is not None else initial_pose.get(field, default)
        message = f"initial_pose.{field} must contain exactly three finite numbers"
        try:
            result = np.asarray(value)
            if result.shape != (3,) or result.dtype.kind not in "iuf":
                raise ValueError(message)
            result = result.astype(np.float64)
            if not np.isfinite(result).all():
                raise ValueError(message)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(message) from exc
        return result

    position = vector("xyz", xyz, (-0.03, 2.245, 1.603))
    angles = vector("rpy_deg", rpy_deg, (88.0, 0.3, -80.0))
    return SE3.Trans(position) * SE3.RPY(angles, unit="deg", order="zyx")


def build_hex_state(scene_config):
    map_config = load_config(scene_path(scene_config, "map_config"))
    robot_config = load_config(scene_path(scene_config, "robot_config"))
    model = Kinematic(urdf_path=resolve_path(robot_config, robot_config["urdf_file"]))
    state = HexState(
        model,
        robot_cache_dir=resolve_path(robot_config, robot_config["cache_dir"]),
        point_map_file=resolve_path(map_config, map_config["point_map_file"]),
        env_cache_file=resolve_path(map_config, map_config["env_cache_file"]),
        env_voxel_scale=float(map_config.get("env_voxel_scale", 0.01)),
        body_leg_mesh=resolve_path(robot_config, robot_config["body_leg_mesh"]),
        body_env_mesh=resolve_path(robot_config, robot_config["body_env_mesh"]),
    )
    return state, map_config, robot_config
