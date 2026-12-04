#!/usr/bin/env python3
"""Compare STL normal orientation with Trimesh and Warp on identical samples.

Never writes a map cache. The optional report distinguishes CPU kernel testing
from actual CUDA validation and records a sampled GPU memory high-water mark.
"""

import argparse
import ctypes
import json
import os
from pathlib import Path
import resource
import sys
import threading
import time

import numpy as np
import trimesh

from map_robot_voxles.cache_tools import load_config, resolve_path
from map_robot_voxles.point_map import PointMap


class _NvmlProcessInfoV2(ctypes.Structure):
    _fields_ = [("pid", ctypes.c_uint), ("usedGpuMemory", ctypes.c_ulonglong),
                ("gpuInstanceId", ctypes.c_uint), ("computeInstanceId", ctypes.c_uint)]


class GpuMemorySampler:
    """Sample this process's memory through NVML in-process every 100 ms.

    This is a sampled high-water mark, not an allocator-exact peak. It includes
    context/BVH memory as well as query buffers. Never fork subprocesses while
    CUDA/BLAS libraries are active; missing NVML simply leaves memory unknown.
    """

    def __init__(self, device):
        self.peak_mib = None
        self.stop_event = threading.Event()
        self.thread = None
        self.device = device
        self.library = None

    def _sample(self):
        while not self.stop_event.is_set():
            count = ctypes.c_uint(32)
            processes = (_NvmlProcessInfoV2*count.value)()
            code = self.query(self.handle, ctypes.byref(count), processes)
            if code == 7 and count.value <= 4096:  # NVML_ERROR_INSUFFICIENT_SIZE
                processes = (_NvmlProcessInfoV2*count.value)()
                code = self.query(self.handle, ctypes.byref(count), processes)
            if code == 0:
                for process in processes[:count.value]:
                    if process.pid == os.getpid() and process.usedGpuMemory != 2**64-1:
                        used = process.usedGpuMemory/1024**2
                        self.peak_mib = max(self.peak_mib or 0., used)
            self.stop_event.wait(.1)

    def __enter__(self):
        if not self.device.startswith("cuda"):
            return self
        library = None
        initialized = False
        try:
            library = ctypes.CDLL("libnvidia-ml.so.1")
            if library.nvmlInit_v2() != 0:
                return self
            initialized = True
            ordinal = int(self.device.split(":", 1)[1]) if ":" in self.device else 0
            self.handle = ctypes.c_void_p()
            if library.nvmlDeviceGetHandleByIndex_v2(ordinal, ctypes.byref(self.handle)) != 0:
                raise RuntimeError("NVML device unavailable")
            # The v2 entrypoint fixes the process-info ABI independently of the
            # driver's current v3 structure (which contains additional fields).
            self.query = library.nvmlDeviceGetComputeRunningProcesses_v2
            self.query.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint),
                                   ctypes.POINTER(_NvmlProcessInfoV2)]
            self.query.restype = ctypes.c_int
            self.library = library
            self.thread = threading.Thread(target=self._sample, daemon=True)
            self.thread.start()
        except (OSError, AttributeError, ValueError, RuntimeError):
            if initialized:
                library.nvmlShutdown()
        return self

    def __exit__(self, *args):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=3)
        if self.library is not None:
            self.library.nvmlShutdown()


def benchmark(args):
    config = load_config(args.config)
    parameters = config.get("point_map", {})
    # Only the orientation/sampling helpers are used; do not invoke the full
    # PointMap constructor, which would build and save the map.
    point_map = PointMap.__new__(PointMap)
    point_map.verbose = not args.quiet
    point_map.mesh_query_device = "cpu"
    point_map.mesh_query_batch_size = 256
    point_map._mesh_query_backend = None
    point_map._mesh_query_mesh = None
    point_map.mesh_query_stats = {}
    point_map.surface_sample_spacing = float(parameters.get("surface_sample_spacing", .01))
    point_map.mesh_min_thickness = parameters.get("mesh_min_thickness")
    with point_map._Stage("Benchmark: load and repair mesh"):
        mesh = trimesh.load_mesh(str(resolve_path(config, config["source_mesh"])), force="mesh")
        scale = parameters.get("source_scale")
        if scale is None:
            scale = .001 if float(mesh.extents.max()) > 50 else 1.
        mesh.apply_scale(float(scale))
        point_map._RepairMeshForSampling(mesh)
        if not mesh.is_watertight:
            raise ValueError("benchmark requires a watertight mesh")

    import warp as wp
    if args.kernel_cache_dir:
        wp.config.kernel_cache_dir = str(Path(args.kernel_cache_dir).expanduser())
    wp.config.quiet = args.quiet
    from map_robot_voxles.mesh_query_warp import WarpMeshQuery
    # Includes device checks, BVH construction and a real kernel preflight;
    # importantly this happens before any full-resolution surface sampling.
    with point_map._Stage(f"Benchmark: initialize Warp on {args.device}"):
        backend = WarpMeshQuery(mesh, device=args.device)
    if point_map.mesh_min_thickness is None:
        point_map.mesh_min_thickness = point_map._ComputeMeshMinThickness(mesh)
    if args.full:
        points, normals = point_map._SampleMeshSurface(mesh, point_map.surface_sample_spacing)
    else:
        points, faces = trimesh.sample.sample_surface(mesh, args.count, seed=17)
        points = points.astype(np.float32)
        normals = point_map._NormalizeRows(mesh.face_normals[faces].astype(np.float32))
    count = min(args.count, len(points))
    rows = np.linspace(0, len(points)-1, count, dtype=np.int64)
    subset_points, subset_normals = points[rows], normals[rows]
    started = time.perf_counter()
    reference = point_map._OrientMeshNormalsOutward(mesh, subset_points, subset_normals)
    reference_seconds = time.perf_counter() - started
    point_map.mesh_query_batch_size = args.batch_size
    actual = point_map._OrientMeshNormalsWarp(
        mesh, subset_points, point_map._NormalizeRows(subset_normals.astype(np.float32)),
        point_map.mesh_normal_check_offset, backend,
    )
    subset_stats = dict(point_map.mesh_query_stats)
    mismatches = int(np.count_nonzero(np.any(reference != actual, axis=1)))
    full_stats = None
    if args.full:
        point_map._OrientMeshNormalsWarp(
            mesh, points, point_map._NormalizeRows(normals.astype(np.float32)),
            point_map.mesh_normal_check_offset, backend,
        )
        full_stats = dict(point_map.mesh_query_stats)
    return {
        "status": "mismatch" if mismatches else ("cuda_subset_validated" if backend.device.is_cuda else "cpu_kernel_only"),
        "cuda_executed": backend.device.is_cuda,
        "device": str(backend.device), "device_name": backend.device_name,
        "warp_version": wp.config.version,
        "initialization_seconds": backend.initialization_seconds,
        "bvh_seconds": backend.bvh_seconds, "compile_preflight_seconds": backend.warmup_seconds,
        "sampled_points": len(points), "reference_points": count,
        "normal_mismatches": mismatches, "reference_seconds": reference_seconds,
        "warp_subset": subset_stats,
        "warm_speedup": reference_seconds / max(subset_stats["query_seconds"], 1e-12),
        "full_warp": full_stats,
        "peak_host_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024.,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--device", default="cuda:0", help="cuda:0 by default; cpu tests the same kernel without validating CUDA")
    parser.add_argument("--count", type=int, default=4096, help="CPU comparison subset size")
    parser.add_argument("--batch-size", type=int, default=65536)
    parser.add_argument("--full", action="store_true", help="also run Warp on all samples at configured spacing")
    parser.add_argument("--report", type=Path)
    parser.add_argument("--kernel-cache-dir")
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()
    if args.count <= 0 or args.batch_size <= 0:
        parser.error("count and batch-size must be positive")
    with GpuMemorySampler(args.device) as memory:
        try:
            report = benchmark(args)
        except Exception as exc:
            # A later-stage failure may occur after a CUDA launch, so do not
            # assert that no CUDA code ran; only validation is known to fail.
            report = {"status": "error", "cuda_validated": False,
                      "cuda_executed": None, "error": f"{type(exc).__name__}: {exc}"}
    report["gpu_peak_sampled_mib"] = memory.peak_mib
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2))
    return 1 if report["status"] in ("error", "mismatch") else 0


if __name__ == "__main__":
    sys.exit(main())
