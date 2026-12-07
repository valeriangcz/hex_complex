#!/usr/bin/env python3
"""Launch the migrated PyVista keyboard pose labeler."""

import argparse

from map_robot_voxles.cache_tools import resolve_path
from hex_se3.keyboard_pose_labeler import KeyboardPoseLabeler
from hex_se3.runtime import build_hex_state, build_initial_pose, load_scene_config, scene_path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--output-dir")
    parser.add_argument(
        "--xyz", nargs=3, type=float, default=None, metavar=("X", "Y", "Z"),
        help="Robot origin in world coordinates (metres); overrides initial_pose.xyz",
    )
    parser.add_argument(
        "--rpy-deg", nargs=3, type=float, default=None, metavar=("ROLL", "PITCH", "YAW"),
        help="Roll, pitch, yaw in degrees, R=Rz(yaw) Ry(pitch) Rx(roll); "
             "overrides initial_pose.rpy_deg",
    )
    parser.add_argument("--landing-stride", type=int, default=1)
    args = parser.parse_args()
    config = load_scene_config(args.config)
    try:
        pose = build_initial_pose(config, xyz=args.xyz, rpy_deg=args.rpy_deg)
    except ValueError as exc:
        parser.error(str(exc))
    state, map_config, _ = build_hex_state(config)
    output_dir = args.output_dir or str(scene_path(config, "output_dir"))
    app = KeyboardPoseLabeler(
        state, init_pose=pose, landing_stride=args.landing_stride,
        output_dir=output_dir,
        branches_index=config["branches_index"],
        environment_stl_path=str(resolve_path(map_config, map_config["source_mesh"])),
    )
    app.run()


if __name__ == "__main__":
    main()
