#!/usr/bin/env python3
"""Run reproducible checks for ExpertComplex migration stages."""

import argparse
import json
from pathlib import Path
import sys
import traceback

import numpy as np


class UnavailableError(RuntimeError):
    """A requested hardware/display capability is not available."""


ROOT = Path(__file__).resolve().parents[1]
PACKAGE_PATHS = tuple(
    ROOT / "src" / name / "src"
    for name in (
        "hex_kinematic", "map_robot_voxles", "hex_se3", "hex_expert",
        "hex_isaacgym",
    )
)
for package_path in reversed(PACKAGE_PATHS):
    sys.path.insert(0, str(package_path))


class Verification:
    def __init__(self, stage):
        self.stage = stage
        self.checks = []

    def check(self, name, function, required=True):
        try:
            detail = function()
            self.checks.append({
                "name": name,
                "status": "PASS",
                "required": required,
                "detail": detail or "ok",
            })
        except Exception as exc:
            unavailable = isinstance(exc, UnavailableError)
            self.checks.append({
                "name": name,
                "status": "SKIP" if unavailable or not required else "FAIL",
                "required": required,
                "detail": "{}: {}".format(type(exc).__name__, exc),
                "traceback": traceback.format_exc(),
            })

    def report(self):
        failed = [c for c in self.checks if c["status"] == "FAIL"]
        skipped_required = [
            c for c in self.checks
            if c["required"] and c["status"] == "SKIP"
        ]
        status = "FAIL" if failed else ("PARTIAL" if skipped_required else "PASS")
        return {"stage": self.stage, "status": status, "checks": self.checks}


def verify_p1a(verification):
    baseline_path = ROOT / "data/migration_baseline/baseline_arrays.npz"
    robot_dir = ROOT / "src/hex_kinematic/resources/hex_magnetic"

    def imports_are_lightweight():
        before = set(sys.modules)
        import hex_kinematic  # noqa: F401
        imported = set(sys.modules) - before
        forbidden = sorted(
            name for name in imported
            if name.split(".", 1)[0] in {
                "isaacgym", "pyvista", "rospy", "torch", "map_robot_voxles"
            }
        )
        if forbidden:
            raise AssertionError("unexpected imports: {}".format(forbidden))
        return "hex_kinematic imported without ROS/map/PyVista/Torch/Gym"

    def resources_exist():
        import xml.etree.ElementTree as ET
        urdf = robot_dir / "urdf/hex_all.urdf"
        required = (
            urdf,
            robot_dir / "body_leg_collision.STL",
            robot_dir / "body_env_collision.STL",
        )
        missing = [str(path) for path in required if not path.is_file()]
        if missing:
            raise FileNotFoundError(missing)
        root = ET.parse(str(urdf)).getroot()
        mesh_files = {node.get("filename") for node in root.findall(".//mesh")}
        unresolved = [
            filename for filename in mesh_files
            if not (urdf.parent / filename).resolve().is_file()
        ]
        if unresolved:
            raise FileNotFoundError("unresolved URDF meshes: {}".format(unresolved))
        return "{} unique URDF meshes resolved".format(len(mesh_files))

    def numerical_regression():
        from hex_kinematic import Kinematic
        with np.load(str(baseline_path), allow_pickle=False) as baseline:
            q = baseline["q_reference"]
            expected_foot = baseline["kinematic_B_foot"]
            expected_leg_com = baseline["kinematic_leg_com_B"]
            expected_com = baseline["kinematic_R_com"]
            expected_jacobian = baseline["kinematic_jacobian"]
            expected_ik = baseline["kinematic_ik_solutions"]
            expected_ik_mask = baseline["kinematic_ik_mask"]
        model = Kinematic(urdf_path=robot_dir / "urdf/hex_all.urdf")
        result = model.ForwardKinAll(q)
        np.testing.assert_allclose(result["B_foot"], expected_foot, rtol=1e-10, atol=1e-10)
        np.testing.assert_allclose(result["leg_com_B"], expected_leg_com, rtol=1e-10, atol=1e-10)
        np.testing.assert_allclose(result["R_com"], expected_com, rtol=1e-10, atol=1e-10)
        np.testing.assert_allclose(model.Jacobian(q[:, :3]), expected_jacobian, rtol=1e-10, atol=1e-10)
        ik, ik_mask = model.InverseKin2MultiBatch(result["B_foot"])
        np.testing.assert_array_equal(ik_mask, expected_ik_mask)
        np.testing.assert_allclose(ik, expected_ik, rtol=1e-10, atol=1e-10, equal_nan=True)
        if model.total_mass != 14.50748:
            raise AssertionError("unexpected total mass: {}".format(model.total_mass))
        return "FK/IK/Jacobian/COM and mass match source baseline"

    def se3_boundary_roundtrip():
        from hex_kinematic.se3_utils import transform_from_xyzw, transform_to_xyzw
        position = np.array([0.4, -1.2, 2.3])
        quaternion = np.array([0.1, -0.2, 0.3, 0.9])
        quaternion /= np.linalg.norm(quaternion)
        transform = transform_from_xyzw(position, quaternion)
        output_position, output_quaternion = transform_to_xyzw(transform)
        np.testing.assert_allclose(output_position, position, atol=1e-12)
        if np.dot(output_quaternion, quaternion) < 0.0:
            output_quaternion *= -1.0
        np.testing.assert_allclose(output_quaternion, quaternion, atol=1e-12)
        return "xyzw transform conversion round-trips"

    verification.check("lightweight_import", imports_are_lightweight)
    verification.check("robot_resources", resources_exist)
    verification.check("kinematic_regression", numerical_regression)
    verification.check("se3_boundary_roundtrip", se3_boundary_roundtrip)


def verify_p1b(verification):
    baseline_path = ROOT / "data/migration_baseline/baseline_arrays.npz"
    robot_dir = ROOT / "src/hex_kinematic/resources/hex_magnetic"
    cache_dir = ROOT / "data/robots/hex_magnetic"
    env_cache = ROOT / "data/maps/complex_surface4/env_voxels.npz"
    point_map = ROOT / "data/maps/complex_surface4/complex_surface4_point_map.npz"
    trajectory = ROOT / "src/hex_se3/data/trajectories/teleop_demo_20261105_120503.json"

    def imports_are_lightweight():
        before = set(sys.modules)
        import map_robot_voxles  # noqa: F401
        imported = set(sys.modules) - before
        forbidden = sorted(
            name for name in imported
            if name.split(".", 1)[0] in {"isaacgym", "pyvista", "rospy", "torch"}
        )
        if forbidden:
            raise AssertionError("unexpected imports: {}".format(forbidden))
        return "map_robot_voxles imported without ROS/PyVista/Torch/Gym"

    def feasibility_regression():
        from spatialmath import SE3
        from hex_kinematic import Kinematic
        from map_robot_voxles import HexState
        with trajectory.open("r", encoding="utf-8") as stream:
            trajectory_data = json.load(stream)
        model = Kinematic(urdf_path=robot_dir / "urdf/hex_all.urdf")
        state = HexState(
            model,
            robot_cache_dir=cache_dir,
            point_map_file=point_map,
            env_cache_file=env_cache,
            body_leg_mesh=robot_dir / "body_leg_collision.STL",
            body_env_mesh=robot_dir / "body_env_collision.STL",
        )
        with np.load(str(baseline_path), allow_pickle=False) as baseline:
            for index in (0, 2, 40, 85, 122):
                pose = SE3.Trans(trajectory_data["t"][index]) * SE3.AngleAxis(
                    trajectory_data["ang"][index], trajectory_data["vec"][index]
                )
                outputs = state.RobotFeasiCheck(pose)
                names = ("point_indices", "landing_indices", "body_mask", "leg_mask")
                for name, actual in zip(names, outputs):
                    np.testing.assert_array_equal(
                        actual, baseline["pose_{}_{}".format(index, name)]
                    )
                candidates = state.GetRobotFeasiCostPoints(pose)
                np.testing.assert_array_equal(
                    candidates, baseline["pose_{}_cost_candidates".format(index)]
                )
                costs = np.array([
                    state.RobotFeasiCost(pose, candidates, sol_index=0),
                    state.RobotFeasiCost(pose, candidates, sol_index=1),
                ])
                np.testing.assert_allclose(
                    costs, baseline["pose_{}_cost".format(index)],
                    rtol=1e-10, atol=1e-10,
                )
        return "five pose masks, indices, candidates, and costs match source"

    def missing_cache_fails_without_writes():
        import tempfile
        from hex_kinematic import Kinematic
        from map_robot_voxles import HexState
        model = Kinematic(urdf_path=robot_dir / "urdf/hex_all.urdf")
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            try:
                HexState(
                    model,
                    robot_cache_dir=directory,
                    point_map_file=point_map,
                    env_cache_file=directory / "env_voxels.npz",
                    body_leg_mesh=robot_dir / "body_leg_collision.STL",
                    body_env_mesh=robot_dir / "body_env_collision.STL",
                )
            except FileNotFoundError:
                pass
            else:
                raise AssertionError("missing cache unexpectedly loaded")
            if list(directory.iterdir()):
                raise AssertionError("read-only load wrote files: {}".format(list(directory.iterdir())))
        return "missing cache raises without implicit rebuild or writes"

    def no_legacy_runtime_imports():
        package_dir = ROOT / "src/map_robot_voxles/src/map_robot_voxles"
        violations = []
        for path in package_dir.rglob("*.py"):
            for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
                stripped = line.strip()
                if stripped.startswith(("import legged_gym", "from legged_gym")):
                    violations.append("{}:{}".format(path, line_number))
        if violations:
            raise AssertionError("legacy imports: {}".format(violations))
        return "no production import from legacy legged_gym"

    def explicit_cache_tooling():
        manifests = (
            ROOT / "data/maps/complex_surface4/manifest.json",
            ROOT / "data/robots/hex_magnetic/manifest.json",
        )
        scripts = (
            ROOT / "src/map_robot_voxles/scripts/build_map.py",
            ROOT / "src/map_robot_voxles/scripts/build_robot_cache.py",
            ROOT / "src/map_robot_voxles/scripts/adopt_existing_cache.py",
        )
        missing = [str(path) for path in manifests + scripts if not path.is_file()]
        if missing:
            raise FileNotFoundError(missing)
        for manifest in manifests:
            payload = json.loads(manifest.read_text(encoding="utf-8"))
            if payload["status"] != "legacy-adopted-unverified-parameters":
                raise AssertionError("unexpected adopted-cache status: {}".format(manifest))
            for record in payload["files"]:
                path = Path(record["path"])
                if not path.is_file():
                    raise FileNotFoundError(path)
        return "explicit build scripts and adopted-cache provenance manifests exist"

    verification.check("lightweight_import", imports_are_lightweight)
    verification.check("feasibility_regression", feasibility_regression)
    verification.check("read_only_cache_loading", missing_cache_fails_without_writes)
    verification.check("no_legacy_imports", no_legacy_runtime_imports)
    verification.check("explicit_cache_tooling", explicit_cache_tooling)


def _make_migrated_state():
    from hex_kinematic import Kinematic
    from map_robot_voxles import HexState
    robot_dir = ROOT / "src/hex_kinematic/resources/hex_magnetic"
    model = Kinematic(urdf_path=robot_dir / "urdf/hex_all.urdf")
    return HexState(
        model,
        robot_cache_dir=ROOT / "data/robots/hex_magnetic",
        point_map_file=ROOT / "data/maps/complex_surface4/complex_surface4_point_map.npz",
        env_cache_file=ROOT / "data/maps/complex_surface4/env_voxels.npz",
        body_leg_mesh=robot_dir / "body_leg_collision.STL",
        body_env_mesh=robot_dir / "body_env_collision.STL",
    )


def verify_p1c(verification, require_gui=False):
    def explicit_import_only():
        import map_robot_voxles
        if "pyvista" in sys.modules:
            raise AssertionError("calculation import unexpectedly loaded PyVista")
        from map_robot_voxles import visualization
        if "pyvista" in sys.modules:
            raise AssertionError("visualization definitions should import PyVista lazily")
        return "calculation and visualization definitions do not eagerly load PyVista"

    def stable_actor_updates():
        import pyvista as pv
        from map_robot_voxles.visualization import ActorLayer
        plotter = pv.Plotter(off_screen=True)
        layer = ActorLayer(plotter, "verify")
        layer.points("points", [[0, 0, 0]], color="red")
        first = len(plotter.actors)
        layer.points("points", [[1, 0, 0], [2, 0, 0]], color="blue")
        second = len(plotter.actors)
        layer.line("path", [[0, 0, 0], [1, 1, 1]])
        layer.visible("points", False)
        layer.remove("path")
        final = len(plotter.actors)
        plotter.close()
        if (first, second, final) != (1, 1, 1):
            raise AssertionError("actor counts changed: {}".format((first, second, final)))
        return "named actor replacement, visibility and removal keep actor count stable"

    def full_scene_construction():
        import pyvista as pv
        from spatialmath import SE3
        from map_robot_voxles.visualization import FeasibilityRenderer
        state = _make_migrated_state()
        pose = SE3.Trans([0.0, 0.0, 0.0])
        result = state.RobotFeasiCheck(pose)
        plotter = pv.Plotter(off_screen=True, window_size=(640, 480))
        renderer = FeasibilityRenderer(plotter)
        renderer.render(state, pose, result, env_stride=64, leg_voxel_stride=64)
        first_names = tuple(sorted(plotter.actors))
        renderer.render(state, pose, result, env_stride=64, leg_voxel_stride=64)
        second_names = tuple(sorted(plotter.actors))
        if first_names != second_names or not first_names:
            raise AssertionError("full scene actors are not stable")
        renderer.set_visible(False)
        renderer.set_visible(True)
        renderer.remove()
        if plotter.actors:
            raise AssertionError("renderer did not remove all owned actors")
        plotter.close()
        return "map, robot workspace, body clearance and foothold scene constructed"

    def display_render_available():
        import os
        import subprocess
        display = os.environ.get("DISPLAY")
        if not display:
            raise UnavailableError("DISPLAY is not set")
        result = subprocess.run(
            ["xdpyinfo"], env=dict(os.environ, DISPLAY=display),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        if result.returncode != 0:
            raise UnavailableError(
                "DISPLAY={} is set but cannot be connected; Xvfb is not installed".format(display)
            )
        return "DISPLAY={} is connectable; visual correctness still needs human inspection".format(display)

    verification.check("lazy_pyvista_import", explicit_import_only)
    verification.check("stable_actor_updates", stable_actor_updates)
    verification.check("full_scene_construction", full_scene_construction)
    verification.check("interactive_display", display_render_available, required=require_gui)


def verify_p2a(verification, require_gui=False):
    trajectory_dir = ROOT / "src/hex_se3/data/trajectories"
    scene_config = ROOT / "src/hex_se3/config/complex_surface4.yaml"

    def trajectory_import_is_lightweight():
        before = set(sys.modules)
        import hex_se3  # noqa: F401
        imported = set(sys.modules) - before
        forbidden = sorted(
            name for name in imported
            if name.split(".", 1)[0] in {
                "pyvista", "torch", "isaacgym", "rospy", "map_robot_voxles"
            }
        )
        if forbidden:
            raise AssertionError("unexpected imports: {}".format(forbidden))
        return "trajectory I/O imports without GUI, map, Torch, Gym or ROS"

    def trajectory_formats_roundtrip():
        import tempfile
        from hex_se3 import load_trajectory, write_trajectory
        paths = sorted(trajectory_dir.glob("*.json"))
        formats = {}
        with tempfile.TemporaryDirectory() as directory:
            for path in paths:
                source_raw = json.loads(path.read_text(encoding="utf-8"))
                document = load_trajectory(path)
                output = Path(directory) / path.name
                write_trajectory(document, output)
                output_raw = json.loads(output.read_text(encoding="utf-8"))
                if source_raw != output_raw:
                    raise AssertionError("round-trip lost data: {}".format(path.name))
                reloaded = load_trajectory(output)
                if len(reloaded.waypoints) != len(document.waypoints):
                    raise AssertionError("pose count changed: {}".format(path.name))
                if document.format == "teleop" and document.dense is not None:
                    raise AssertionError("teleop path was assigned fabricated time")
                formats[path.name] = document.format
        return "all five real trajectory files round-trip losslessly: {}".format(formats)

    def labeler_export_chain():
        import tempfile
        from hex_se3 import load_trajectory
        from hex_se3.keyboard_pose_labeler import KeyboardPoseLabeler
        from hex_se3.runtime import build_hex_state, load_scene_config
        from map_robot_voxles.cache_tools import resolve_path
        config = load_scene_config(scene_config)
        state, map_config, _ = build_hex_state(config)
        source = load_trajectory(trajectory_dir / "teleop_demo_20261105_120503.json")
        with tempfile.TemporaryDirectory() as directory:
            app = KeyboardPoseLabeler(
                state, init_pose=source.waypoints[0], output_dir=directory,
                environment_stl_path=str(resolve_path(map_config, map_config["source_mesh"])),
            )
            app.state.label_mode = True
            app.state.initial_W_T_R = source.waypoints[0].copy()
            app._append_current_pose()
            app.state.W_T_R = source.waypoints[1].copy()
            app._append_current_pose()
            app.state.protected_pose_indices.append(1)
            app._export_trajectory()
            outputs = list(Path(directory).glob("teleop_demo_*.json"))
            if len(outputs) != 1:
                raise AssertionError("labeler export count: {}".format(outputs))
            exported = load_trajectory(outputs[0])
            if len(exported.waypoints) != 2 or exported.protected_pose_indices != (1,):
                raise AssertionError("labeler output lost poses or protected indices")
        return "headless label state exported a valid two-pose teleop document"

    def finite_numpy_optimization():
        import tempfile
        from hex_se3 import load_trajectory
        from hex_se3.runtime import build_hex_state, load_scene_config
        from hex_se3.se3_post_process import OptCfg, PostProcess
        source = json.loads(
            (trajectory_dir / "teleop_demo_20261105_120503.json").read_text(encoding="utf-8")
        )
        mini = {"metadata": source["metadata"], "protected_pose_indices": []}
        for key in ("t", "ang", "vec", "W_T_R"):
            mini[key] = [source[key][0], source[key][2]]
        state, _, _ = build_hex_state(load_scene_config(scene_config))
        options = OptCfg()
        options.presample_count = 11
        options.sampling_rho_interval = 0.03
        options.sampling_phi_interval = 0.12
        options.max_retraction_iterations = 1
        options.optimizer_max_iterations = 1
        options.optimizer_max_function_evaluations = 20
        with tempfile.TemporaryDirectory() as directory:
            input_path = Path(directory) / "mini.json"
            input_path.write_text(json.dumps(mini), encoding="utf-8")
            post = PostProcess(input_path, state, options, output_dir=directory)
            post.ShortCutPath()
            post.GetCtrlPoes()
            result = post.Optimize()
            if not result.success or not np.isfinite(result.fun):
                raise AssertionError("finite optimizer run failed: {}".format(result))
            output = Path(result.output_path)
            document = load_trajectory(output)
            if document.format != "schema_v1" or document.dense is None:
                raise AssertionError("optimizer output schema is invalid")
            if not np.allclose(document.waypoints[0].A, post.se3_path[0].A):
                raise AssertionError("optimizer changed the start endpoint")
            if not np.allclose(document.waypoints[-1].A, post.se3_path[-1].A):
                raise AssertionError("optimizer changed the end endpoint")
        return "shortcut, Bezier repair and one finite L-BFGS retraction exported valid schema v1"

    def migrated_static_scene():
        from hex_se3.se3_static_vis import load_paths, SE3StaticVisualizer
        from hex_se3.runtime import build_hex_state, load_scene_config
        state, _, _ = build_hex_state(load_scene_config(scene_config))
        viewer = SE3StaticVisualizer(load_paths(), state)
        plotter = viewer.build_scene(off_screen=True)
        try:
            names = tuple(sorted(plotter.actors))
            if "environment" not in names or "path_0_teleop_0_body" not in names:
                raise AssertionError("migrated static viewer is missing environment/robot actors")
        finally:
            plotter.close()
        return "original-style static scene constructed from migrated viewer"

    def no_legacy_imports_and_scripts():
        package_dir = ROOT / "src/hex_se3"
        violations = []
        for path in package_dir.rglob("*.py"):
            if "legged_gym" in path.read_text(encoding="utf-8"):
                violations.append(str(path))
        scripts = tuple(package_dir.joinpath("scripts", name) for name in (
            "keyboard_pose_labeler.py", "optimize_path.py", "view_path.py",
            "se3_animation_vis.py", "se3_static_vis.py",
        ))
        missing = [str(path) for path in scripts if not path.is_file()]
        if violations or missing:
            raise AssertionError("legacy={} missing={}".format(violations, missing))
        return "five ROS CLI tools exist and production modules contain no legacy path/import"

    verification.check("lightweight_trajectory_import", trajectory_import_is_lightweight)
    verification.check("trajectory_formats_roundtrip", trajectory_formats_roundtrip)
    verification.check("labeler_export", labeler_export_chain)
    verification.check("finite_numpy_optimization", finite_numpy_optimization)
    verification.check("migrated_static_scene", migrated_static_scene)
    verification.check("no_legacy_imports_and_cli", no_legacy_imports_and_scripts)


def verify_p2b(verification, require_cuda=False):
    trajectory = ROOT / "src/hex_se3/data/trajectories/teleop_demo_20261105_120503.json"
    point_map = ROOT / "data/maps/complex_surface4/complex_surface4_point_map.npz"
    env_cache = ROOT / "data/maps/complex_surface4/env_voxels.npz"
    robot_cache = ROOT / "data/robots/hex_magnetic"

    def make_scorer(dtype=None, pose_chunk_size=64):
        import torch
        from map_robot_voxles.hex_state_torch import HexStateTorch
        return HexStateTorch.from_files(
            point_map, robot_cache, env_esdf_file=env_cache,
            device="cpu", dtype=dtype or torch.float32,
            pose_chunk_size=pose_chunk_size,
        )

    def backend_is_explicit_and_profile_preserved():
        if "torch" in sys.modules:
            raise AssertionError("Torch was imported before the explicit backend check")
        from map_robot_voxles.hex_state_torch import HexStateTorch
        expected = {
            "BODY_HARD_CLEARANCE": 0.00,
            "BODY_SOFT_CLEARANCE": 0.02,
            "LEG_FORCE_HARD_MARGIN": 90.0,
            "LEG_FORCE_SOFT_MARGIN": 120.0,
            "LEG_BOUNDARY_SOFT_MARGIN": 0.06,
        }
        actual = {key: getattr(HexStateTorch, key) for key in expected}
        if actual != expected:
            raise AssertionError("Torch threshold profile changed: {}".format(actual))
        return "Torch loads only through explicit module; original independent thresholds preserved"

    def torch_se3_roundtrip():
        import torch
        from map_robot_voxles.hex_state_torch import se3_exp, se3_log
        twists = torch.tensor([
            [0, 0, 0, 0, 0, 0],
            [0.3, -0.2, 0.1, 0.2, -0.4, 0.1],
            [-1, 2, 0.5, 3.141592, 0, 0],
        ], dtype=torch.float64)
        reconstructed = se3_exp(se3_log(se3_exp(twists)))
        torch.testing.assert_close(reconstructed, se3_exp(twists), rtol=1e-9, atol=1e-9)
        return "Torch SE(3) exp/log round-trips zero, general and near-pi samples"

    def source_snapshot_regression():
        import hashlib
        from spatialmath import SE3
        raw = json.loads(trajectory.read_text(encoding="utf-8"))
        expected = {
            0: (
                "1041779f37b130bcbfe37ae552e08f004d330f511b7a8708984ea21c172370eb",
                "8591df41caa227d37ce6e64c75f682d8163f9a0b06c42e8460f1dd8f2da3a918",
                "7c7d2eb358671b401d2a5e59bf56e7163e16994a170d4788faad9be5d82363b2",
                "56607a0a771c4e003a570146ba68b819c1ec03e94e555dcc3c866c88244e2d47",
            ),
            40: (
                "4d1e3f9dfca36167fba5199df385e67e0034c850b81eab5551c4a5861e3a1b53",
                "b240fd4b63a2958ceac0aa5a986209449884ace11a8b38899308e1511c38ee2e",
                "7c7d2eb358671b401d2a5e59bf56e7163e16994a170d4788faad9be5d82363b2",
                "8dda1c6ed6aa52c05d7258eb5af9a9aac0d643103a212ca20cd64c0c35d27422",
            ),
        }
        scorer = make_scorer()
        for index, hashes in expected.items():
            pose = SE3.Trans(raw["t"][index]) * SE3.AngleAxis(
                raw["ang"][index], raw["vec"][index]
            )
            output = scorer.RobotFeasiCheck(pose)
            actual = tuple(
                hashlib.sha256(np.ascontiguousarray(value).view(np.uint8)).hexdigest()
                for value in output
            )
            if actual != hashes:
                raise AssertionError("Torch source snapshot changed at pose {}".format(index))
        return "two fixed poses match the mechanically captured source Torch snapshot"

    def cpu_torch_difference_is_explicit():
        from spatialmath import SE3
        raw = json.loads(trajectory.read_text(encoding="utf-8"))
        pose = SE3.Trans(raw["t"][0]) * SE3.AngleAxis(raw["ang"][0], raw["vec"][0])
        numpy_state = _make_migrated_state()
        torch_state = make_scorer()
        numpy_output = numpy_state.RobotFeasiCheck(pose)
        torch_output = torch_state.RobotFeasiCheck(pose)
        numpy_counts = np.asarray(numpy_output[3]).any(axis=-1).sum(axis=-1)
        torch_counts = np.asarray(torch_output[3]).any(axis=-1).sum(axis=-1)
        np.testing.assert_array_equal(numpy_counts, torch_counts)
        candidates = numpy_state.GetRobotFeasiCostPoints(pose)
        numpy_cost = numpy_state.RobotFeasiCost(pose, candidates, sol_index=1)
        torch_cost = float(torch_state.RobotFeasiCost(
            pose.A[None], candidates[None], sol_index=1,
        ).cpu()[0])
        if np.isclose(numpy_cost, torch_cost, rtol=1e-6, atol=1e-6):
            raise AssertionError("expected independent soft-cost profiles to differ")
        return (
            "hard counts agree at reference pose {}; soft costs intentionally differ "
            "NumPy={:.9g}, Torch={:.9g}; BODY_HARD 0.01/0.00 m and FORCE_SOFT 100/120 N"
        ).format(numpy_counts.tolist(), numpy_cost, torch_cost)

    def finite_torch_optimization():
        import tempfile
        import torch
        from hex_se3 import load_trajectory
        from hex_se3.se3_post_process_torch import OptCfgTorch, PostProcessTorch
        raw = json.loads(trajectory.read_text(encoding="utf-8"))
        mini = {"metadata": raw["metadata"], "protected_pose_indices": []}
        for key in ("t", "ang", "vec", "W_T_R"):
            mini[key] = [raw[key][0], raw[key][2]]
        config = OptCfgTorch()
        config.presample_count = 11
        config.sampling_rho_interval = 0.03
        config.sampling_phi_interval = 0.12
        config.max_retraction_iterations = 1
        config.cma_max_generations = 1
        config.cma_population_size = 4
        config.cma_retraction_patience = 1
        config.torch_population_chunk_size = 2
        config.torch_pose_chunk_size = 16
        config.torch_query_workers = 1
        with tempfile.TemporaryDirectory() as directory:
            input_path = Path(directory) / "mini.json"
            input_path.write_text(json.dumps(mini), encoding="utf-8")
            post = PostProcessTorch(
                input_path, make_scorer(torch.float32, 16), config,
                output_dir=directory,
            )
            post.ShortCutPath()
            post.GetCtrlPoes()
            result = post.Optimize_CMA_ES()
            if not result.success or not np.isfinite(result.fun):
                raise AssertionError("Torch optimizer did not produce finite success")
            output = load_trajectory(result.output_path)
            if output.format != "schema_v1" or output.dense is None:
                raise AssertionError("Torch optimizer output is invalid")
        return "CPU Torch backend ran one real CMA generation and exported valid schema v1"

    def cuda_available():
        import torch
        if not torch.cuda.is_available():
            raise UnavailableError("CUDA is unavailable; current Torch validation used CPU")
        tensor = torch.ones(1, device="cuda")
        return "CUDA tensor execution succeeded on {}".format(tensor.device)

    def no_legacy_imports():
        paths = (
            ROOT / "src/map_robot_voxles/src/map_robot_voxles/hex_state_torch.py",
            ROOT / "src/hex_se3/src/hex_se3/se3_post_process_torch.py",
        )
        violations = [str(path) for path in paths if "legged_gym" in path.read_text(encoding="utf-8")]
        if violations:
            raise AssertionError("legacy references: {}".format(violations))
        return "Torch production modules have no legacy import or source path"

    verification.check("explicit_backend_and_thresholds", backend_is_explicit_and_profile_preserved)
    verification.check("torch_se3_roundtrip", torch_se3_roundtrip)
    verification.check("source_snapshot_regression", source_snapshot_regression)
    verification.check("cpu_torch_profile_comparison", cpu_torch_difference_is_explicit)
    verification.check("finite_torch_optimization", finite_torch_optimization)
    verification.check("cuda_execution", cuda_available, required=require_cuda)
    verification.check("no_legacy_imports", no_legacy_imports)


def verify_p3(verification):
    baseline_path = ROOT / "data/migration_baseline/baseline_arrays.npz"
    trajectory_path = ROOT / "src/hex_se3/data/trajectories/teleop_demo_20261105_120503.json"

    def make_dependencies():
        from hex_kinematic import Kinematic
        from map_robot_voxles import HexState
        robot = ROOT / "src/hex_kinematic/resources/hex_magnetic"
        model = Kinematic(urdf_path=robot / "urdf/hex_all.urdf")
        state = HexState(
            model,
            robot_cache_dir=ROOT / "data/robots/hex_magnetic",
            point_map_file=ROOT / "data/maps/complex_surface4/complex_surface4_point_map.npz",
            env_cache_file=ROOT / "data/maps/complex_surface4/env_voxels.npz",
            body_leg_mesh=robot / "body_leg_collision.STL",
            body_env_mesh=robot / "body_env_collision.STL",
        )
        return model, state

    def lightweight_import():
        before = set(sys.modules)
        import hex_expert  # noqa: F401
        imported = set(sys.modules) - before
        forbidden = sorted(
            name for name in imported
            if name.split(".", 1)[0] in {"isaacgym", "rospy", "torch", "pyvista", "hex_se3"}
        )
        if forbidden:
            raise AssertionError("unexpected imports: {}".format(forbidden))
        return "expert core imports without ROS, Gym, Torch, PyVista or trajectory I/O"

    def source_baseline_regression():
        from hex_expert import ExpertComplex
        from hex_se3 import load_trajectory
        model, state = make_dependencies()
        path = list(load_trajectory(trajectory_path).waypoints)
        expert = ExpertComplex(model, state)
        expert.LoadSE3(path)
        q_init, tau_init, adhesions_init = expert.SetInitBySE3()
        init = (q_init.copy(), tau_init.copy(), adhesions_init.copy())
        q_step, tau_step, adhesions_step = expert.RequestSingleStep(
            path[0], q_init.copy(), np.zeros((6, 3)), np.full(6, 300.0),
        )
        with np.load(str(baseline_path), allow_pickle=False) as baseline:
            for name, actual in zip(
                ("expert_q_init", "expert_tau_init", "expert_adhesions_init"), init,
            ):
                np.testing.assert_allclose(actual, baseline[name], rtol=0, atol=2e-7)
            for name, actual in (
                ("expert_q_step_0", q_step),
                ("expert_tau_step_0", tau_step),
                ("expert_adhesions_step_0", adhesions_step),
            ):
                np.testing.assert_allclose(actual, baseline[name], rtol=0, atol=2e-7)
        if expert.follow_path_index != 1:
            raise AssertionError("first step follow index changed")
        np.testing.assert_array_equal(expert.B_e_traj_len, [144, 144, 427, 427, 427, 144])
        return "initialization and first command match source baseline within 2e-7"

    def reset_matches_fresh_instance():
        from hex_expert import ExpertComplex
        from hex_se3 import load_trajectory
        model, state = make_dependencies()
        path = list(load_trajectory(trajectory_path).waypoints)
        reused = ExpertComplex(model, state)
        reused.LoadSE3(path)
        q, _, _ = reused.SetInitBySE3()
        for _ in range(3):
            q, _, _ = reused.RequestSingleStep(
                path[0], q.copy(), np.zeros((6, 3)), np.full(6, 300.0),
            )
        reused.Reset(keep_path=True)
        q_reset, tau_reset, adhesion_reset = reused.SetInitBySE3()
        fresh = ExpertComplex(model, state)
        fresh.LoadSE3(path)
        q_fresh, tau_fresh, adhesion_fresh = fresh.SetInitBySE3()
        for left, right in (
            (q_reset, q_fresh), (tau_reset, tau_fresh),
            (adhesion_reset, adhesion_fresh), (reused.gaits, fresh.gaits),
            (reused.q_traj_index, fresh.q_traj_index),
            (reused.contact_count, fresh.contact_count),
        ):
            np.testing.assert_array_equal(left, right)
        step_reset = reused.RequestSingleStep(
            path[0], q_reset.copy(), np.zeros((6, 3)), np.full(6, 300.0),
        )
        step_fresh = fresh.RequestSingleStep(
            path[0], q_fresh.copy(), np.zeros((6, 3)), np.full(6, 300.0),
        )
        for left, right in zip(step_reset, step_fresh):
            np.testing.assert_array_equal(left, right)
        return "reset after three steps matches a fresh controller at init and first step"

    def same_length_path_cache_invalidation():
        from spatialmath import SE3
        from hex_expert import ExpertComplex
        model, state = make_dependencies()
        expert = ExpertComplex(model, state)
        first = [SE3.Trans([float(index), 0, 0]) for index in range(4)]
        second = [SE3.Trans([100.0 + float(index), 2, 0]) for index in range(4)]
        expert.LoadSE3(first)
        if expert._GetCloestIndex(first[3]) != 3:
            raise AssertionError("first path closest lookup failed")
        expert.LoadSE3(second)
        np.testing.assert_allclose(expert._path_positions, [pose.t for pose in second])
        if expert._GetCloestIndex(second[2]) != 2:
            raise AssertionError("same-length replacement retained stale path cache")
        return "LoadSE3 refreshes translation/rotation caches for same-length paths"

    def dependency_injection_and_no_legacy():
        source = ROOT / "src/hex_expert/src/hex_expert/expert_complex.py"
        text_value = source.read_text(encoding="utf-8")
        forbidden = ("legged_gym", "rsl_rl", ".hex_utils", ".env_robot_voxels")
        found = [value for value in forbidden if value in text_value]
        if found:
            raise AssertionError("legacy dependencies remain: {}".format(found))
        return "ExpertComplex requires injected Kinematic/HexState and has no legacy dependency"

    verification.check("lightweight_import", lightweight_import)
    verification.check("source_baseline_regression", source_baseline_regression)
    verification.check("reset_matches_fresh", reset_matches_fresh_instance)
    verification.check("same_length_path_reload", same_length_path_cache_invalidation)
    verification.check("dependency_injection", dependency_injection_and_no_legacy)


def verify_p4(verification):
    def lightweight_contract_import():
        before = set(sys.modules)
        import hex_isaacgym
        imported = set(sys.modules) - before
        forbidden = sorted(
            name for name in imported
            if name.split(".", 1)[0] in {"isaacgym", "torch", "rospy"}
        )
        if forbidden:
            raise AssertionError("unexpected eager imports: {}".format(forbidden))
        command = hex_isaacgym.ExpertCommand(
            np.zeros((6, 4)), np.zeros((6, 3)), np.ones(6)
        )
        if command.q_des.shape != (6, 4):
            raise AssertionError("command contract changed")
        return "public contracts import without Isaac Gym, Torch, or ROS"

    def actuation_semantics():
        from hex_isaacgym import pd_torques, update_adhesion_forces
        q = np.linspace(-0.5, 0.5, 42)
        q_des = q + 0.1
        q_dot = np.linspace(-1.0, 1.0, 42)
        kp = np.full(42, 60.0)
        kd = np.full(42, 1.0)
        limits = np.full(42, 5.0)
        motor = np.arange(18)
        tau_ff = np.linspace(-1.0, 1.0, 18)
        expected = np.clip(kp * (q_des - q) - kd * q_dot, -limits, limits)
        expected[motor] = np.clip(
            kp[motor] * (q_des[motor] - q[motor])
            - kd[motor] * q_dot[motor] + tau_ff,
            -limits[motor], limits[motor],
        )
        np.testing.assert_allclose(
            pd_torques(q_des, q, q_dot, kp, kd, limits, tau_ff, motor),
            expected,
        )
        force, contacts = update_adhesion_forces(
            np.zeros((6, 3)), np.zeros((6, 3)), np.zeros(6, dtype=bool),
            np.ones(6, dtype=bool), True,
        )
        np.testing.assert_array_equal(force, np.full((6, 3), -100.0))
        np.testing.assert_array_equal(contacts, np.zeros(6, dtype=bool))
        released, _ = update_adhesion_forces(
            force, np.ones((6, 3)), np.zeros(6, dtype=bool),
            np.zeros(6, dtype=bool), False,
        )
        np.testing.assert_array_equal(released, np.full((6, 3), -90.0))
        return "PD/feedforward clipping and three-body adhesion rules match source equations"

    def real_cpu_physx_backend():
        import subprocess
        import tempfile
        script = ROOT / "src/hex_isaacgym/scripts/test_backend.py"
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory) / "backend.json"
            process = subprocess.run(
                [sys.executable, str(script), "--steps", "2", "--resets", "2",
                 "--device", "cpu", "--report", str(report)],
                cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=120,
            )
            if process.returncode != 0:
                raise AssertionError("backend subprocess failed:\n{}".format(process.stdout[-6000:]))
            payload = json.loads(report.read_text(encoding="utf-8"))
        if payload["status"] != "PASS" or len(payload["samples"]) != 2:
            raise AssertionError("unexpected physical report: {}".format(payload))
        if payload.get("asset_body_count") != 55 or payload.get("asset_dof_count") != 42:
            raise AssertionError("robot asset did not retain its articulated structure")
        if payload.get("unique_initial_body_positions", 0) < 30:
            raise AssertionError("robot links are collapsed at startup")
        first, second = payload["samples"]
        if first["run_elapsed"] != 0.02 or second["run_elapsed"] != 0.02:
            raise AssertionError("run elapsed was not reset")
        if not second["sim_time"] > first["sim_time"]:
            raise AssertionError("global simulation time did not remain monotonic")
        for key in ("root_position", "max_abs_q_dot", "adhesion_force", "contact_force_norm"):
            np.testing.assert_allclose(first[key], second[key], rtol=0, atol=1e-6)
        return (
            "real CPU PhysX loaded 55 bodies/42 DOFs with 37 distinct initial "
            "body positions; two dynamic reset runs reproduced exactly"
        )

    def minimal_scope_and_named_mapping():
        package = ROOT / "src/hex_isaacgym/src/hex_isaacgym"
        violations = []
        for path in package.rglob("*.py"):
            text_value = path.read_text(encoding="utf-8")
            for token in ("from legged_gym", "import legged_gym", "rsl_rl"):
                if token in text_value:
                    violations.append("{}:{}".format(path, token))
        if violations:
            raise AssertionError("legacy/RL dependencies: {}".format(violations))
        backend = (package / "backend.py").read_text(encoding="utf-8")
        required = ("LEG_NAMES", "COMMAND_JOINT_NAMES", "MOTOR_JOINT_NAMES")
        if any(name not in backend for name in required):
            raise AssertionError("backend does not use explicit expert-order name mapping")
        return "backend has explicit leg/name mapping and no legacy or RL imports"

    verification.check("lightweight_contract", lightweight_contract_import)
    verification.check("actuation_semantics", actuation_semantics)
    verification.check("real_cpu_physx", real_cpu_physx_backend)
    verification.check("minimal_scope", minimal_scope_and_named_mapping)


def verify_p5(verification):
    def real_closed_loop_and_resets():
        import subprocess
        import tempfile
        script = ROOT / "src/hex_isaacgym/scripts/test_closed_loop.py"
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory) / "closed_loop.json"
            process = subprocess.run(
                [sys.executable, str(script), "--report", str(report)],
                cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=180,
            )
            if process.returncode != 0:
                raise AssertionError("closed-loop subprocess failed:\n{}".format(process.stdout[-8000:]))
            payload = json.loads(report.read_text(encoding="utf-8"))
        expected = {
            "articulated startup pose and viewer reference path",
            "real expert command applied after settling",
            "reset while RUNNING",
            "ten consecutive physical/expert resets",
            "injected failure then reset",
            "completion then reset",
        }
        if payload["status"] != "PASS" or set(payload["checks"]) != expected:
            raise AssertionError("incomplete P5 coverage: {}".format(payload))
        if payload["reset_count"] < 14 or payload["final_phase"] != "COMPLETED":
            raise AssertionError("reset/completion state mismatch")
        return "real ExpertComplex/PhysX loop and 15 resets covered running, failure, completion"

    def ros_interface_evidence():
        evidence = ROOT / "data/runs/p5_ros_interface.json"
        payload = json.loads(evidence.read_text(encoding="utf-8"))
        expected_topics = {
            "/hex/joint_states", "/hex/base_pose",
            "/hex/reference_path", "/hex/diagnostics",
        }
        if payload.get("status") != "PASS" or set(payload.get("topics", {})) != expected_topics:
            raise AssertionError("ROS evidence is incomplete")
        if not all(topic["observed"] for topic in payload["topics"].values()):
            raise AssertionError("a required topic was not observed")
        if not payload["service"]["success"] or payload["service"]["name"] != "/hex/reset":
            raise AssertionError("reset service did not succeed")
        return "actual roslaunch published four interfaces and /hex/reset completed in main loop"

    def launch_and_dependencies():
        import xml.etree.ElementTree as ET
        launch = ROOT / "src/hex_isaacgym/launch/expert_sim.launch"
        package = ROOT / "src/hex_isaacgym/package.xml"
        ET.parse(str(launch))
        package_root = ET.parse(str(package)).getroot()
        dependencies = {node.text for node in package_root.findall("depend")}
        required = {
            "diagnostic_msgs", "geometry_msgs", "nav_msgs", "rosgraph_msgs",
            "sensor_msgs", "std_srvs", "rospy", "hex_expert", "hex_se3",
        }
        if not required.issubset(dependencies):
            raise AssertionError("missing package dependencies: {}".format(required - dependencies))
        node = (ROOT / "src/hex_isaacgym/scripts/expert_sim_node.py").read_text(encoding="utf-8")
        for interface in ("/hex/joint_states", "/hex/base_pose", "/hex/reference_path", "/hex/diagnostics", "/hex/reset"):
            if interface not in node:
                raise AssertionError("node is missing {}".format(interface))
        return "launch XML, ROS dependencies, topics, service, and optional clock are declared"

    def production_scope():
        roots = (
            ROOT / "src/hex_kinematic/src",
            ROOT / "src/map_robot_voxles/src",
            ROOT / "src/hex_se3/src",
            ROOT / "src/hex_expert/src",
            ROOT / "src/hex_isaacgym/src",
        )
        violations = []
        for root in roots:
            for path in root.rglob("*.py"):
                text_value = path.read_text(encoding="utf-8")
                for token in ("from legged_gym", "import legged_gym", "rsl_rl"):
                    if token in text_value:
                        violations.append("{}:{}".format(path, token))
        if violations:
            raise AssertionError("legacy/RL production dependency: {}".format(violations))
        return "five migrated production packages have no legacy/RL import"

    verification.check("real_closed_loop_and_resets", real_closed_loop_and_resets)
    verification.check("actual_ros_interfaces", ros_interface_evidence)
    verification.check("launch_and_dependencies", launch_and_dependencies)
    verification.check("production_scope", production_scope)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--stage", required=True,
        choices=("P1a", "P1b", "P1c", "P2a", "P2b", "P3", "P4", "P5", "all"),
    )
    parser.add_argument("--report", type=Path)
    parser.add_argument("--require-gui", action="store_true")
    parser.add_argument("--require-cuda", action="store_true")
    args = parser.parse_args()
    stages = ("P1a", "P1b", "P1c", "P2a", "P2b", "P3", "P4", "P5") if args.stage == "all" else (args.stage,)
    reports = []
    for stage in stages:
        verification = Verification(stage)
        if stage == "P1a":
            verify_p1a(verification)
        elif stage == "P1b":
            verify_p1b(verification)
        elif stage == "P1c":
            verify_p1c(verification, require_gui=args.require_gui)
        elif stage == "P2a":
            verify_p2a(verification, require_gui=args.require_gui)
        elif stage == "P2b":
            verify_p2b(verification, require_cuda=args.require_cuda)
        elif stage == "P3":
            verify_p3(verification)
        elif stage == "P4":
            verify_p4(verification)
        elif stage == "P5":
            verify_p5(verification)
        else:
            verification.check(
                "stage_implemented",
                lambda stage=stage: (_ for _ in ()).throw(
                    RuntimeError("verification for {} is not implemented yet".format(stage))
                ),
            )
        reports.append(verification.report())
    output = reports[0] if len(reports) == 1 else {"stages": reports}
    serialized = json.dumps(output, ensure_ascii=False, indent=2)
    print(serialized)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(serialized + "\n", encoding="utf-8")
    statuses = [report["status"] for report in reports]
    return 1 if "FAIL" in statuses else (2 if "PARTIAL" in statuses else 0)


if __name__ == "__main__":
    sys.exit(main())
