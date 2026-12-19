"""Piper flange poses, fixed-axis XYZ increments and bounded numerical IK."""

import threading

import numpy as np

from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta
from pear.deploy.station.control.robots.piper.motion.collision import URDF
from pear.deploy.station.control.robots.yam.motion.kinematics import YAMKinematics


class PiperIKFailure(UnreachablePoseError):
    """Unverified per-arm alternatives, local to the planning process."""

    candidates: list[dict[str, CartesianDelta]]


class PiperKinematics(YAMKinematics):
    """Share bimanual rounding, reach feedback and frame conventions. Use only Pinocchio for the arm model."""

    MAX_WRIST_CHANGE_RAD = 1.9

    def __init__(self, robot_config: PiperConfig):
        import pinocchio as pin

        self.robot_config = robot_config
        geometry = robot_config.geometry
        self.model = pin.buildModelFromUrdf(str(URDF))
        if list(self.model.names)[1:] != [f"joint{i}" for i in range(1, 7)] or self.model.nq != 6:
            raise ValueError("Unexpected joints in the Piper description")
        self.pin = pin
        self._local = threading.local()
        mount = pin.rpy.rpyToMatrix(0.0, 0.0, geometry.flange_roll_offset_rad)
        self.tool = pin.SE3(mount @ self.GRASP_TO_TOOL, np.array([0.0, 0.0, geometry.tcp_z_offset_m]))

    @property
    def data(self):
        # A GUI status request may run concurrently with a call to model_state.
        if not hasattr(self._local, "data"):
            self._local.data = self.model.createData()
        return self._local.data

    def local_pose(self, arm: str, arm_positions: np.ndarray) -> np.ndarray:
        """TCP in this arm's base frame. Can be inspected before measuring the other base."""
        q = np.asarray(arm_positions, dtype=float)[:6]
        if arm not in LAYOUT.arms or q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("Expected six finite Piper joint angles")
        self.pin.forwardKinematics(self.model, self.data, q)
        return (self.data.oMi[6] * self.tool).homogeneous

    def pose(self, arm: str, arm_positions: np.ndarray) -> np.ndarray:
        if self.robot_config.geometry.base_spacing_m is None:
            raise ValueError("Measure geometry.base_spacing_m before computing station poses")
        pose = self.local_pose(arm, arm_positions)
        pose[:3, 3] += self._base(arm)
        return pose

    def arm_view(self, arm, positions):
        """Station-space joint centers and TCP transform, in meters. pose() updates thread-local FK."""
        tcp = self.pose(arm, positions)
        base = self._base(arm)
        points = [base.tolist(), *((base + self.data.oMi[i].translation).tolist() for i in range(1, 7))]
        return {
            "points": points,
            "tcp": tcp.tolist(),
            "joints_rad": list(map(float, positions[:6])),
            "opening_m": float(self._model_positions(arm, positions)[6] * 2),
            "mount_rad": self.robot_config.geometry.flange_roll_offset_rad,
        }

    def target_pose(self, q, delta):
        pose = self.pose(delta.side, q)
        pose[:3, 3] += np.array(delta.delta_position_cm) / 100
        angles = self.matrix_to_rpy(pose[:3, :3]) + np.array(delta.delta_rpy_rad)
        pose[:3, :3] = self.pin.rpy.rpyToMatrix(*angles)
        return pose

    def tilt_adjustment(self, target, solution):
        """Report the requested and planned absolute angles if strict IK tolerance was exceeded."""
        angle = self.rotation_distance(target[:3, :3], solution[:3, :3])
        if angle <= self.robot_config.geometry.rotation_residual_rad:
            return None
        return {
            "requested_rpy_rad": self.matrix_to_rpy(target[:3, :3]).round(5).tolist(),
            "planned_rpy_rad": self.matrix_to_rpy(solution[:3, :3]).round(5).tolist(),
            "angle_rad": round(angle, 6),
        }

    def _model_positions(self, arm, arm_positions):
        half = np.clip(arm_positions[6], 0, 1) * self.robot_config.arms[arm].gripper_max_m / 2
        return np.r_[arm_positions[:6], half, half]

    def _solve_arm(self, joint_positions: np.ndarray, delta: CartesianDelta) -> np.ndarray:
        arm, geometry = delta.side, self.robot_config.geometry
        q = np.asarray(LAYOUT.split(joint_positions)[arm][:6])
        if not (any(delta.delta_position_cm) or any(delta.delta_rpy_rad)):
            return q.copy()
        if np.abs(delta.delta_rpy_rad).max() > geometry.max_rotation_rad:
            raise UnreachablePoseError("Rotation exceeds station limit")
        target = self.target_pose(q, delta)
        position, rotation = target[:3, 3], target[:3, :3]
        if geometry.workspace_z_min_m is None or position[2] < geometry.workspace_z_min_m:
            raise UnreachablePoseError("Pose below the commissioned floor")
        if np.linalg.norm(position - self._base(arm)) > 1.1:
            raise UnreachablePoseError("Pose beyond the arm span")
        return self.solve(arm, q, position, rotation, allow_tilt=any(delta.delta_position_cm))

    def solve(self, arm, q, position, rotation, *, allow_tilt=False):
        """Solve from measured joints first. Trust-region regularization limits steps at a singular wrist."""
        from scipy.optimize import least_squares

        geometry = self.robot_config.geometry
        lo, hi = self.robot_config.arms[arm].task_bounds

        def residual(x):
            pose = self.pose(arm, x)
            return np.r_[10 * (pose[:3, 3] - position), self.pin.log3(pose[:3, :3] @ rotation.T), 1.0e-4 * (x - q)]

        def jacobian(x):
            # Geometric Jacobian at the fingertip, with the SO(3) log derivative for the orientation residual.
            local = self.pin.computeJointJacobian(self.model, self.data, x, 6)
            self.pin.forwardKinematics(self.model, self.data, x)
            axis = self.data.oMi[6].rotation
            point = 10 * axis @ (local[:3] - self.pin.skew(self.tool.translation) @ local[3:])
            error = axis @ self.tool.rotation @ rotation.T
            angular = self.pin.Jlog3(error) @ error.T @ axis @ local[3:]
            return np.vstack([point, angular, 1.0e-4 * np.eye(6)])

        def reached(x):
            e = residual(x)
            return (
                np.linalg.norm(e[:3]) <= 10 * geometry.position_residual_m
                and np.linalg.norm(e[3:6]) <= geometry.rotation_residual_rad
            )

        # Prefer exact zero on a return to the folded pose.
        zero = np.zeros(6)
        if reached(zero) and np.max(np.abs(q[3::2])) <= self.MAX_WRIST_CHANGE_RAD:
            return zero
        solutions, attempts = [], []
        for seed in (q, [q[0], 0.55, -0.5, 0, 0.2, 0], [q[0], 1.4, -1.3, 0, 0.9, 0], [q[0], 1.2, -0.6, 0, -0.7, 0]):
            result = least_squares(
                residual, np.clip(seed, lo, hi), jac=jacobian, bounds=(lo, hi), method="trf", max_nfev=60, gtol=1e-10
            )
            x = result.x
            attempts.append(result)
            if np.max(np.abs(x[3::2] - q[3::2])) > self.MAX_WRIST_CHANGE_RAD or not reached(x):
                continue
            solutions.append(x)
            if np.max(np.abs(x - q)) < 0.8:
                break
        if solutions:
            return min(solutions, key=lambda x: np.linalg.norm(x - q))

        best = min(attempts, key=lambda result: result.cost)
        limits = [
            f"J{i + 1} {end} limit"
            for end, bound in (("lower", lo), ("upper", hi))
            for i in np.flatnonzero(np.abs(best.x - bound) < 1e-5)
        ]
        if np.max(np.abs(best.x[3::2] - q[3::2])) > self.MAX_WRIST_CHANGE_RAD:
            limits.append("J4/J6 step limit")
        reason = "No continuous solution"
        if limits:
            reason += ". Closest strict candidate reached " + ", ".join(limits)
        rejection = UnreachablePoseError(reason)
        if allow_tilt:
            alternative = self._tilt_candidate(arm, q, position, rotation, attempts)
            if alternative is not None:
                adjustment, _, x, increments = alternative
                if geometry.max_tilt_adjustment_rad > 0 and adjustment <= geometry.max_tilt_adjustment_rad:
                    return x
                rejection.tilt_delta = (increments.round(4) + 0.0).tolist()
        raise rejection

    def _tilt_candidate(self, arm, q, position, rotation, attempts):
        """Find an alternative for feedback even when automatic tilt is disabled."""
        from scipy.optimize import least_squares

        geometry = self.robot_config.geometry
        lo, hi = self.robot_config.arms[arm].task_bounds
        lo[3::2] = np.maximum(lo[3::2], q[3::2] - self.MAX_WRIST_CHANGE_RAD)
        hi[3::2] = np.minimum(hi[3::2], q[3::2] + self.MAX_WRIST_CHANGE_RAD)
        target = self.matrix_to_rpy(rotation)
        start = self.matrix_to_rpy(self.pose(arm, q)[:3, :3])

        def difference(a, b):
            return (a - b + np.pi) % (2 * np.pi) - np.pi

        def residual(x):
            pose = self.pose(arm, x)
            angles = difference(self.matrix_to_rpy(pose[:3, :3]), target)
            return np.r_[10 * (pose[:3, 3] - position), angles[2], 0.01 * angles[:2], 1e-4 * (x - q)]

        seeds, candidates = [], []
        for attempt in sorted(attempts, key=lambda result: result.cost):
            seed = np.clip(attempt.x, lo, hi)
            if any(np.linalg.norm(seed - other) < 1e-4 for other in seeds):
                continue
            seeds.append(seed)
            x = least_squares(residual, seed, bounds=(lo, hi), max_nfev=60, gtol=1e-10).x
            pose = self.pose(arm, x)
            angles = self.matrix_to_rpy(pose[:3, :3])
            diff = difference(angles, target)
            increments = difference(angles, start)
            if (
                np.linalg.norm(pose[:3, 3] - position) > geometry.position_residual_m
                or abs(diff[2]) > geometry.rotation_residual_rad
                or np.max(np.abs(increments)) > geometry.max_rotation_rad
            ):
                continue
            angle = self.rotation_distance(pose[:3, :3], rotation)
            adjustment = max(angle, np.linalg.norm(diff[:2]))
            candidates.append((adjustment, np.linalg.norm(x - q), x, increments))

        return min(candidates, key=lambda item: item[:2], default=None)

    @classmethod
    def reachable_fraction(cls, solve):
        """Probe high fractions first. Feasible branches can be separated by gaps."""

        def reaches(percent):
            try:
                solve(percent / 100)
                return True
            except UnreachablePoseError:
                return False

        # The caller already rejected 100%. Refine the highest successful 5% interval.
        coarse = next((p for p in range(95, 0, -5) if reaches(p)), 0)
        return next((p for p in range(coarse + 4, coarse, -1) if reaches(p)), coarse) / 100

    def _unreachable_error(self, failures, errors):
        """Keep candidate increments numeric until the planner checks the complete action."""
        reasons = {arm: str(error) for arm, error in errors.items()}
        parts, tilts, samples = [], {}, {}
        for arm, delta, fraction in failures:
            parts.append(f"{arm}_arm: {reasons[arm]}.")
            if (tilt := getattr(errors[arm], "tilt_delta", None)) is not None:
                tilts[arm] = delta.model_copy(update={"delta_rpy_rad": tilt})
                parts.append("Same XYZ alternative found.")
            if fraction:
                samples[arm] = delta.model_copy(
                    update={
                        "delta_position_cm": [round(fraction * v, 4) for v in delta.delta_position_cm],
                        "delta_rpy_rad": [round(fraction * v, 4) for v in delta.delta_rpy_rad],
                    }
                )
                parts.append(f"IK sample {fraction:.0%}.")
        rejection = PiperIKFailure(" ".join(parts) + " IK only, paths unchecked.")
        rejection.arm_errors = reasons
        # Every failed arm needs a replacement. Prefer keeping XYZ, then try the shorter samples.
        rejection.candidates = []
        if tilts.keys() | samples.keys() == reasons.keys():
            rejection.candidates.append(samples | tilts)
            if tilts.keys() & samples.keys():
                rejection.candidates.append(tilts | samples)
        return rejection
