"""Simulator sensor calculations, independent of ROS and Isaac Gym imports."""
import numpy as np


def world_adhesion_vectors(local_forces, quaternion_xyzw):
    """Rotate each applied magnetic force into world axes, then sum per leg."""
    forces = np.asarray(local_forces, dtype=float)
    q = np.asarray(quaternion_xyzw, dtype=float)
    if forces.shape[-1] != 3 or q.shape != forces.shape[:-1] + (4,):
        raise ValueError("magnetic force/quaternion shapes do not match")
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    if not np.isfinite(q).all() or not np.isfinite(forces).all() or (norm == 0).any():
        raise ValueError("magnetic forces and orientations must be finite")
    q = q / norm
    uv = 2 * np.cross(q[..., :3], forces)
    return (forces + q[..., 3:] * uv + np.cross(q[..., :3], uv)).sum(axis=-2)


def attachment_ratio(force, maximum):
    """Normalize measured adhesion force; experts own attachment thresholds."""
    return np.clip(np.asarray(force, dtype=float) / maximum, 0.0, 1.0)


def gravity_direction_body(rotation, gravity):
    """Unit physical down direction in body axes, using actual world gravity."""
    gravity = np.asarray(gravity, dtype=float)
    norm = np.linalg.norm(gravity)
    if gravity.shape != (3,) or not np.isfinite(gravity).all() or not np.isfinite(norm) or norm == 0:
        raise ValueError("simulation gravity must be finite and nonzero")
    return np.asarray(rotation).T @ (gravity / norm)
