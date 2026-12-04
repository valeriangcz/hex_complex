"""Lightweight public data contracts for the simulator backend."""

from dataclasses import dataclass

import numpy as np


def _finite_array(value, shape, name, dtype=np.float64):
    array = np.asarray(value, dtype=dtype)
    if array.shape != tuple(shape) or not np.isfinite(array).all():
        raise ValueError(
            "{} must be a finite array with shape {}, got {}".format(
                name, tuple(shape), array.shape
            )
        )
    return array.copy()


def _transform_matrix(value, name="W_T_R"):
    if hasattr(value, "A"):
        value = value.A
    matrix = _finite_array(value, (4, 4), name)
    if not np.allclose(matrix[3], (0.0, 0.0, 0.0, 1.0), atol=1e-9):
        raise ValueError("{} has an invalid homogeneous last row".format(name))
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-7):
        raise ValueError("{} rotation is not orthonormal".format(name))
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-7):
        raise ValueError("{} rotation determinant is not +1".format(name))
    return matrix


@dataclass
class ActuatorCommand:
    """Mutable device commands in named kinematic order."""

    q_des: np.ndarray
    tau_ff: np.ndarray
    adhesions: np.ndarray
    servo_enabled: np.ndarray = None
    motor_velocity: np.ndarray = None
    motor_kp: np.ndarray = None
    motor_kd: np.ndarray = None

    def __post_init__(self):
        n = np.asarray(self.q_des).shape[0]
        if n not in (4, 6):
            raise ValueError("expected four or six legs")
        self.q_des = _finite_array(self.q_des, (n, 4), "q_des")
        self.tau_ff = _finite_array(self.tau_ff, (n, 3), "tau_ff")
        enabled = np.ones(n, dtype=bool) if self.servo_enabled is None else np.asarray(self.servo_enabled)
        if enabled.shape != (n,) or enabled.dtype != np.bool_:
            raise ValueError("servo_enabled must be a boolean array with shape (n,)")
        self.servo_enabled = enabled.copy()
        for name, default in (("motor_velocity", 0.), ("motor_kp", 60.), ("motor_kd", 1.)):
            value = getattr(self, name)
            value = np.full((n, 3), default) if value is None else _finite_array(value, (n, 3), name)
            if name != "motor_velocity" and (value < 0).any():
                raise ValueError("motor gains must be nonnegative")
            setattr(self, name, value)
        adhesions = _finite_array(self.adhesions, (n,), "adhesions")
        self.adhesions = adhesions.astype(bool)


@dataclass(frozen=True)
class InitialState:
    """Root pose and commanded-joint state used by :meth:`reset`."""

    W_T_R: np.ndarray
    q: np.ndarray
    q_dot: np.ndarray = None

    def __post_init__(self):
        object.__setattr__(self, "W_T_R", _transform_matrix(self.W_T_R))
        n = np.asarray(self.q).shape[0]
        if n not in (4, 6):
            raise ValueError("expected four or six legs")
        object.__setattr__(self, "q", _finite_array(self.q, (n, 4), "q"))
        q_dot = np.zeros((n, 4), dtype=np.float64) if self.q_dot is None else self.q_dot
        object.__setattr__(self, "q_dot", _finite_array(q_dot, (n, 4), "q_dot"))


@dataclass(frozen=True)
class RobotState:
    """Feedback returned after reset or one complete expert control period."""

    sim_time: float
    run_elapsed: float
    W_T_R: np.ndarray
    q: np.ndarray
    q_dot: np.ndarray
    q_torque: np.ndarray
    adhesion_force: np.ndarray
    contact_forces: np.ndarray
    linear_velocity: np.ndarray = None
    angular_velocity: np.ndarray = None
    adhesion_vectors_world: np.ndarray = None
    foot_contact_forces_world: np.ndarray = None

    def __post_init__(self):
        for name in ("linear_velocity", "angular_velocity"):
            value = getattr(self, name)
            object.__setattr__(self, name, np.zeros(3) if value is None else _finite_array(value, (3,), name))
        if not np.isfinite(self.sim_time) or not np.isfinite(self.run_elapsed):
            raise ValueError("sim_time and run_elapsed must be finite")
        object.__setattr__(self, "W_T_R", _transform_matrix(self.W_T_R))
        n = np.asarray(self.q).shape[0]
        if n not in (4, 6):
            raise ValueError("expected four or six legs")
        object.__setattr__(self, "q", _finite_array(self.q, (n, 4), "q"))
        object.__setattr__(self, "q_dot", _finite_array(self.q_dot, (n, 4), "q_dot"))
        object.__setattr__(self, "q_torque", _finite_array(self.q_torque, (n, 3), "q_torque"))
        object.__setattr__(self, "adhesion_force", _finite_array(self.adhesion_force, (n,), "adhesion_force"))
        object.__setattr__(self, "contact_forces", _finite_array(self.contact_forces, (n, 3), "contact_forces"))
        for name in ("adhesion_vectors_world", "foot_contact_forces_world"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, _finite_array(value, (n, 3), name))
