#!/usr/bin/env python3
"""Capture a read-only migration baseline from the legacy legged_gym tree."""

import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

import numpy as np


POSE_INDICES = (0, 2, 40, 85, 122)
DEFAULT_TRAJECTORY = "teleop_demo_20261105_120503.json"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resource_record(path):
    stat = path.stat()
    return {
        "path": str(path),
        "size": stat.st_size,
        "sha256": sha256(path),
    }


def array_record(value):
    value = np.asarray(value)
    result = {"shape": list(value.shape), "dtype": str(value.dtype)}
    if value.size and np.issubdtype(value.dtype, np.number):
        result.update({
            "min": float(np.nanmin(value)),
            "max": float(np.nanmax(value)),
        })
    return result


def module_version(name):
    try:
        module = importlib.import_module(name)
        return getattr(module, "__version__", "available")
    except Exception as exc:
        return "unavailable: {}".format(exc)


def command_output(command):
    try:
        return subprocess.run(
            command, check=False, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        ).stdout.strip()
    except Exception as exc:
        return "unavailable: {}".format(exc)


def pose_from_record(SE3, translations, angles, axes, index):
    return SE3.Trans(translations[index]) * SE3.AngleAxis(
        angles[index], axes[index]
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source-root", type=Path,
        default=Path("/home/val/BIH_ws/legged_gym"),
    )
    parser.add_argument(
        "--output-dir", type=Path,
        default=Path("data/migration_baseline"),
    )
    args = parser.parse_args()
    source_root = args.source_root.resolve()
    output_dir = args.output_dir.resolve()

    if not (source_root / "legged_gym/expert_complex_utils").is_dir():
        raise FileNotFoundError("legacy source tree not found: {}".format(source_root))
    output_dir.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(source_root))

    # Isaac Gym requires importing its binding before Torch in this environment.
    isaac_root = Path(
        "/home/val/Downloads/IsaacGym_Preview_4_Package/isaacgym/python"
    )
    if isaac_root.is_dir():
        sys.path.insert(0, str(isaac_root))
        try:
            import isaacgym  # noqa: F401
            isaac_status = str(Path(isaacgym.__file__).resolve())
        except Exception as exc:
            isaac_status = "unavailable: {}".format(exc)
    else:
        isaac_status = "source tree not found"

    from spatialmath import SE3
    from legged_gym.expert_complex_utils import ExpertComplex, HexState, Kinematic

    utils_dir = source_root / "legged_gym/expert_complex_utils"
    robot_dir = source_root / "resources/robots/hex_magnetic"
    map_dir = source_root / "resources/environments/structure2"
    voxel_dir = utils_dir / "voxels_info"
    trajectory_dir = utils_dir / "SE3_path"
    trajectory_file = trajectory_dir / DEFAULT_TRAJECTORY

    resources = [
        robot_dir / "urdf/hex_all.urdf",
        robot_dir / "body_leg_collision.STL",
        robot_dir / "body_env_collision.STL",
        map_dir / "complex_surface4.STL",
        map_dir / "complex_surface4_point_map.npz",
        voxel_dir / "leg_voxels_info.npz",
        voxel_dir / "body_voxels_info.npz",
        voxel_dir / "robot_reachable_legs.npz",
        voxel_dir / "env_voxels.npz",
    ] + sorted(trajectory_dir.glob("*.json"))
    missing = [str(path) for path in resources if not path.is_file()]
    if missing:
        raise FileNotFoundError("missing baseline resources: {}".format(missing))

    cache_metadata = {}
    for path in resources:
        if path.suffix.lower() != ".npz":
            continue
        with np.load(str(path), allow_pickle=False) as archive:
            cache_metadata[path.name] = {
                key: array_record(archive[key]) for key in archive.files
            }

    trajectories = {}
    for path in sorted(trajectory_dir.glob("*.json")):
        with path.open("r", encoding="utf-8") as stream:
            data = json.load(stream)
        block = data.get("dense_poses", data)
        translations = block.get("t", [])
        trajectories[path.name] = {
            "schema_version": data.get("schema_version"),
            "top_level_keys": list(data),
            "pose_count": len(translations),
            "first_translation": translations[0] if translations else None,
            "last_translation": translations[-1] if translations else None,
            "protected_pose_indices": data.get("protected_pose_indices"),
        }

    urdf_path = robot_dir / "urdf/hex_all.urdf"
    kinematic = Kinematic(urdf_path=urdf_path)
    q_reference = np.array([
        [0.5, 0.67, -2.2, -0.0407963268],
        [-0.5, 0.67, -2.2, -0.0407963268],
        [0.0, 0.67, -2.2, -0.0407963268],
        [-0.5, 0.67, -2.2, -0.0407963268],
        [0.5, 0.67, -2.2, -0.0407963268],
        [0.0, 0.67, -2.2, -0.0407963268],
    ], dtype=np.float64)
    fk = kinematic.ForwardKinAll(q_reference)
    jacobian = kinematic.Jacobian(q_reference[:, :3])
    ik_solutions, ik_mask = kinematic.InverseKin2MultiBatch(fk["B_foot"])

    with trajectory_file.open("r", encoding="utf-8") as stream:
        teleop = json.load(stream)
    path_se3 = [
        SE3.Trans(t) * SE3.AngleAxis(angle, axis)
        for t, angle, axis in zip(teleop["t"], teleop["ang"], teleop["vec"])
    ]

    arrays = {
        "q_reference": q_reference,
        "kinematic_B_foot": fk["B_foot"],
        "kinematic_leg_com_B": fk["leg_com_B"],
        "kinematic_R_com": fk["R_com"],
        "kinematic_jacobian": jacobian,
        "kinematic_ik_solutions": ik_solutions,
        "kinematic_ik_mask": ik_mask,
    }
    feasibility_summary = {}
    hex_state = HexState(kinematic)
    for index in POSE_INDICES:
        pose = pose_from_record(
            SE3, teleop["t"], teleop["ang"], teleop["vec"], index
        )
        point_indices, landing_indices, body_mask, leg_mask = (
            hex_state.RobotFeasiCheck(pose)
        )
        prefix = "pose_{}".format(index)
        arrays[prefix + "_W_T_R"] = pose.A
        arrays[prefix + "_point_indices"] = point_indices
        arrays[prefix + "_landing_indices"] = landing_indices
        arrays[prefix + "_body_mask"] = body_mask
        arrays[prefix + "_leg_mask"] = leg_mask
        cost_candidates = hex_state.GetRobotFeasiCostPoints(pose)
        arrays[prefix + "_cost_candidates"] = cost_candidates
        arrays[prefix + "_cost"] = np.array([
            hex_state.RobotFeasiCost(pose, cost_candidates, sol_index=0),
            hex_state.RobotFeasiCost(pose, cost_candidates, sol_index=1),
        ], dtype=np.float64)
        feasibility_summary[str(index)] = {
            "point_count": int(len(point_indices)),
            "landing_count": int(len(landing_indices)),
            "body_collision_count": int(np.count_nonzero(~body_mask)),
            "leg_counts": leg_mask.any(axis=-1).sum(axis=1).astype(int).tolist(),
        }

    expert = ExpertComplex()
    expert.LoadSE3(path_se3)
    q_init, tau_init, adhesions_init = expert.SetInitBySE3()
    arrays["expert_q_init"] = q_init.copy()
    arrays["expert_tau_init"] = tau_init.copy()
    arrays["expert_adhesions_init"] = adhesions_init.copy()
    q_step, tau_step, adhesions_step = expert.RequestSingleStep(
        path_se3[0], q_init.copy(), np.zeros((6, 3)), np.full(6, 300.0)
    )
    arrays["expert_q_step_0"] = q_step.copy()
    arrays["expert_tau_step_0"] = tau_step.copy()
    arrays["expert_adhesions_step_0"] = adhesions_step.copy()
    np.savez_compressed(str(output_dir / "baseline_arrays.npz"), **arrays)

    manifest = {
        "schema_version": 1,
        "source_root": str(source_root),
        "status": "legacy-unverified-cache-association",
        "environment": {
            "python": sys.version,
            "python_executable": sys.executable,
            "platform": platform.platform(),
            "display": os.environ.get("DISPLAY"),
            "isaacgym": isaac_status,
            "nvidia_smi": command_output([
                "nvidia-smi", "--query-gpu=name,driver_version,memory.total",
                "--format=csv,noheader",
            ]),
            "versions": {
                name: module_version(name) for name in (
                    "numpy", "scipy", "spatialmath", "trimesh", "open3d",
                    "pyvista", "torch", "rospy", "yaml",
                )
            },
        },
        "resources": [resource_record(path) for path in resources],
        "cache_metadata": cache_metadata,
        "trajectories": trajectories,
        "baseline": {
            "trajectory": str(trajectory_file),
            "pose_indices": list(POSE_INDICES),
            "total_mass": float(kinematic.total_mass),
            "feasibility": feasibility_summary,
            "expert": {
                "initial_stance_group": 0,
                "initial_gaits": adhesions_init.astype(int).tolist(),
                "step_follow_path_index": int(expert.follow_path_index),
                "step_stance_group_index": int(expert.stance_group_index),
                "step_trajectory_lengths": expert.B_e_traj_len.astype(int).tolist(),
            },
            "arrays_file": "baseline_arrays.npz",
        },
    }
    with (output_dir / "manifest.json").open("w", encoding="utf-8") as stream:
        json.dump(manifest, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print("wrote {}".format(output_dir / "manifest.json"))
    print("wrote {}".format(output_dir / "baseline_arrays.npz"))


if __name__ == "__main__":
    main()
