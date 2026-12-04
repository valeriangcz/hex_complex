"""Optional Warp mesh containment queries; imported only for the Warp backend.

The kernels use the reference-output API supplied by warp-lang 0.10.1, which
supports the Python 3.8 environment used by this ROS workspace.
"""

import time

import numpy as np
import warp as wp


@wp.func
def _ray_parity(
    mesh_id: wp.uint64, origin: wp.vec3, direction: wp.vec3,
    max_distance: float, step: float,
) -> int:
    travelled = float(0.0)
    hit_count = int(0)
    # Exhaustion is explicitly uncertain, never interpreted as a completed ray.
    while hit_count < 256:
        t = float(0.0)
        u = float(0.0)
        v = float(0.0)
        sign = float(0.0)
        normal = wp.vec3()
        face = int(0)
        found = wp.mesh_query_ray(
            mesh_id, origin + direction * travelled, direction,
            max_distance - travelled, t, u, v, sign, normal, face,
        )
        if not found:
            return hit_count % 2
        # Float32 hits on an edge, near the origin or on very close layers need
        # the reference float64 test rather than an arbitrary parity decision.
        if t <= step * 8.0 or wp.min(u, wp.min(v, 1.0 - u - v)) < 1e-5:
            return -1
        hit_count += 1
        travelled += t + step
        if travelled >= max_distance:
            return hit_count % 2
    return -1


@wp.func
def _contains_point(
    mesh_id: wp.uint64, point: wp.vec3, lower: wp.vec3, upper: wp.vec3,
    max_distance: float, step: float,
) -> int:
    if (point[0] < lower[0] or point[0] > upper[0]
            or point[1] < lower[1] or point[1] > upper[1]
            or point[2] < lower[2] or point[2] > upper[2]):
        return 0
    direction = wp.normalize(wp.vec3(0.4395064455, 0.617598629942, 0.652231566745))
    forward = _ray_parity(mesh_id, point, direction, max_distance, step)
    backward = _ray_parity(mesh_id, point, -direction, max_distance, step)
    if forward >= 0 and forward == backward:
        return forward
    return -1


@wp.kernel
def _query_surface_sides(
    mesh_id: wp.uint64,
    points: wp.array(dtype=wp.vec3),
    normals: wp.array(dtype=wp.vec3),
    offset: float,
    max_distance: float,
    step: float,
    lower: wp.vec3,
    upper: wp.vec3,
    sides: wp.array(dtype=wp.int32, ndim=2),
):
    index = wp.tid()
    point = points[index]
    normal = normals[index]
    for side in range(2):
        direction = float(1.0)
        if side == 1:
            direction = -1.0
        query = point + normal * (offset * direction)
        sides[index, side] = _contains_point(mesh_id, query, lower, upper, max_distance, step)


class WarpMeshQuery:
    """Own one mesh BVH and query paired offsets on an explicitly chosen device.

    ``cpu`` is supported here for kernel tests; PointMap's CPU mode continues to
    use Trimesh. No CUDA request is ever mapped to a CPU device implicitly.
    """

    def __init__(self, mesh, device="cuda:0"):
        started = time.perf_counter()
        wp.init()
        try:
            self.device = wp.get_device(device)
        except Exception as exc:
            raise RuntimeError(
                f"Warp mesh queries requested on {device}, but that device is unavailable. "
                "Check nvidia-smi, the NVIDIA driver and device visibility."
            ) from exc
        if str(device).startswith("cuda") and not self.device.is_cuda:
            raise RuntimeError(f"Warp did not select the requested CUDA device: {device}")
        self.initialization_seconds = time.perf_counter() - started
        self.device_name = self.device.name

        vertices = np.ascontiguousarray(mesh.vertices, dtype=np.float32)
        faces = np.asarray(mesh.faces)
        if (vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) == 0
                or not np.isfinite(vertices).all()):
            raise ValueError("mesh vertices must be a nonempty finite (N, 3) array")
        if (faces.ndim != 2 or faces.shape[1] != 3 or len(faces) == 0
                or np.min(faces) < 0 or np.max(faces) >= len(vertices)
                or np.max(faces) > np.iinfo(np.int32).max):
            raise ValueError("mesh faces must contain valid int32 triangle indices")
        started = time.perf_counter()
        self.vertices = wp.array(vertices, dtype=wp.vec3, device=self.device)
        self.indices = wp.array(
            np.ascontiguousarray(faces, dtype=np.int32).ravel(), dtype=wp.int32, device=self.device,
        )
        self.mesh = wp.Mesh(points=self.vertices, indices=self.indices)
        wp.synchronize_device(self.device)
        self.bvh_seconds = time.perf_counter() - started
        self.diagonal = float(np.linalg.norm(np.ptp(vertices.astype(np.float64), axis=0)))
        self.lower = wp.vec3(*vertices.min(axis=0))
        self.upper = wp.vec3(*vertices.max(axis=0))
        self.ray_step = float(4 * np.finfo(np.float32).eps * max(1., float(np.abs(vertices).max())))
        self.mesh_buffer_bytes = vertices.nbytes + self.indices.size * 4

        # Compile and execute this same query kernel before expensive sampling.
        started = time.perf_counter()
        face = faces[0]
        center = vertices[face].mean(axis=0, keepdims=True)
        normal = np.asarray(mesh.face_normals[:1], dtype=np.float32)
        _, _, valid = self.query_sides(center, normal, 1e-4)
        if not valid.all():
            raise RuntimeError(f"Warp mesh query preflight failed on {self.device}")
        self.warmup_seconds = time.perf_counter() - started

    def query_sides(self, points, normals, offset):
        """Return (inside_plus, inside_minus, valid_pair), each shaped (N,).

        The caller chooses batch sizes. Disagreeing parity tests or exhausted
        rays are marked invalid for rechecking with the reference CPU backend.
        """
        points = np.ascontiguousarray(points, dtype=np.float32)
        normals = np.ascontiguousarray(normals, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3 or normals.shape != points.shape:
            raise ValueError("points and normals must both have shape (N, 3)")
        if not np.isfinite(points).all() or not np.isfinite(normals).all():
            raise ValueError("points and normals must be finite")
        if not np.isfinite(offset) or offset <= 0:
            raise ValueError("offset must be finite and positive")
        if len(points) == 0:
            empty = np.empty(0, dtype=bool)
            return empty, empty.copy(), empty.copy()
        device_points = wp.array(points, dtype=wp.vec3, device=self.device)
        device_normals = wp.array(normals, dtype=wp.vec3, device=self.device)
        sides = wp.empty((len(points), 2), dtype=wp.int32, device=self.device)
        wp.launch(
            _query_surface_sides, dim=len(points),
            inputs=[self.mesh.id, device_points, device_normals, float(offset),
                    2.0 * self.diagonal + 2.0 * float(offset), self.ray_step,
                    self.lower, self.upper],
            outputs=[sides], device=self.device,
        )
        wp.synchronize_device(self.device)
        result = sides.numpy()
        return result[:, 0] == 1, result[:, 1] == 1, (result >= 0).all(axis=1)
