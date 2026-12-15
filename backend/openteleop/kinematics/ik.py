"""Damped-least-squares inverse kinematics on the MuJoCo model.

Forward kinematics and Jacobians come from MuJoCo (mj_kinematics, mj_comPos,
mj_jacSite) on a *private* MjData, so the solver never touches the live
simulation state.

Algorithm (per iteration):
    e  = [p* - p ; w_r * log(R* R^T)]            (world frame, 3 or 6 rows)
    J  = [Jp ; w_r * Jr][:, arm_dofs]
    dq = J^T (J J^T + lambda^2 I)^-1 e           (DLS / Levenberg-Marquardt step)
    dq <- dq * min(1, max_step / |dq|_inf)
    q  <- clip(q + dq, q_min, q_max)

Optional secondary task (`hold_axis`, for under-actuated position-only arms such as the 5-DOF
SO-101): keep the world-z component of one tool axis (its approach pitch) at a commanded value
(`hold_value` = sin(pitch); default: the seed's, i.e. hold the current pitch),
projected into the null space of the position task so it never costs position accuracy:
    a_z(q)  = (R(q) e_k)_z,     J2_i = (Jr_i x a)_z
    dq2     = N J2^T (J2 N J2^T + mu^2)^-1 (clip(e2) - J2 dq1),   N = I - pinv(J1) J1 (exact)
The position step gets the per-iteration step budget first; the secondary step only the rest,
and if the pitch-holding solve still misses the position (e.g. the pitch pushed a joint into a
limit), the plain position solve is used instead: position accuracy always wins.
Without it the minimum-norm step spreads every translation over all joints, so the gripper's
pitch drifts (measured 15-33 deg per 10 cm drag on the SO-101).

Damping `lambda` grows near singularities (via the manipulability-free heuristic of
scaling with the residual) so steps stay bounded. Joint limits are enforced by
projection (clipping). The previous configuration is used as the seed, which keeps
consecutive solutions on the same IK branch for smooth teleoperation.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import mujoco
import numpy as np
from numpy.typing import NDArray

IkStatus = Literal["converged", "unreachable", "invalid"]

HOLD_TOLERANCE = 1e-4  # |sin(pitch) error| counted as reached: <0.04 deg down to -80 deg (sin flattens near vertical)
HOLD_MAX_ERR = 0.2  # per-iteration clip of the pitch error (sin units)
HOLD_DAMPING = 1e-2  # mu^2: bounds the secondary step where the pitch is barely controllable
HOLD_PATIENCE = 8  # iterations without pitch improvement (position converged) before stopping


@dataclass(frozen=True)
class IkResult:
    status: IkStatus
    q: NDArray[np.float64]  # arm joint solution (best effort when unreachable)
    position_error: float  # [m]   |p* - p(q)|
    orientation_error: float  # [rad] |log(R* R(q)^T)|, 0 when orientation not solved
    iterations: int
    at_joint_limit: bool


@dataclass(frozen=True)
class IkConfig:
    max_iterations: int = 150
    position_tolerance: float = 1e-3  # [m]
    orientation_tolerance: float = 1e-2  # [rad]
    rotation_weight: float = 0.3  # [m/rad] trades orientation vs position error
    damping: float = 1e-3
    max_step: float = 0.2  # [rad] per-iteration joint step cap
    stall_tolerance: float = 1e-7  # stop when |dq| falls below this


class IkSolver:
    def __init__(
        self,
        model: mujoco.MjModel,
        site: str,
        joints: tuple[str, ...],
        config: IkConfig | None = None,
        hold_axis: int | None = None,
        locked: tuple[str, ...] = (),
    ):
        self.model = model
        self.hold_axis = hold_axis  # tool-frame column whose pitch is held in position-only solves
        self.data = mujoco.MjData(model)
        self.cfg = config or IkConfig()
        self.site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site)
        if self.site_id < 0:
            raise ValueError(f"site '{site}' not found")
        jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in joints]
        if any(j < 0 for j in jids):
            raise ValueError(f"joint(s) not found: {[n for n, j in zip(joints, jids) if j < 0]}")
        for name, j in zip(joints, jids):
            if int(model.jnt_type[j]) not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise ValueError(f"IK joint '{name}' must be hinge or slide")
        self.qpos_adr = np.array([model.jnt_qposadr[j] for j in jids])
        self.dof_adr = np.array([model.jnt_dofadr[j] for j in jids])
        self.lower = np.array([model.jnt_range[j][0] if model.jnt_limited[j] else -np.inf for j in jids])
        self.upper = np.array([model.jnt_range[j][1] if model.jnt_limited[j] else np.inf for j in jids])
        unknown = set(locked) - set(joints)
        if unknown:
            raise ValueError(f"locked joint(s) not in the IK chain: {sorted(unknown)}")
        # Locked joints keep their seed value: their Jacobian columns are zeroed (see solve()).
        self.free = np.array([j not in locked for j in joints], dtype=float)
        self._jacp = np.zeros((3, model.nv))
        self._jacr = np.zeros((3, model.nv))

    # ---- forward kinematics -------------------------------------------------
    def set_context(self, qpos_full: NDArray[np.float64]) -> None:
        """Copy the full configuration (incl. non-arm joints) used for FK."""
        self.data.qpos[:] = qpos_full

    def fk(self, q: NDArray[np.float64]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Site position [m] and orientation quaternion (w,x,y,z) in world frame."""
        self.data.qpos[self.qpos_adr] = q
        mujoco.mj_kinematics(self.model, self.data)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, self.data.site_xmat[self.site_id])
        return self.data.site_xpos[self.site_id].copy(), quat

    # ---- inverse kinematics -------------------------------------------------
    def solve(
        self,
        q_seed: NDArray[np.float64],
        target_pos: NDArray[np.float64],
        target_quat: NDArray[np.float64] | None = None,
        hold_value: float | None = None,
    ) -> IkResult:
        cfg = self.cfg
        if not (np.all(np.isfinite(target_pos)) and q_seed.shape == self.lower.shape and np.all(np.isfinite(q_seed))):
            return IkResult("invalid", q_seed.copy(), float("inf"), float("inf"), 0, False)
        use_rot = target_quat is not None
        tq = np.array([1.0, 0.0, 0.0, 0.0])
        if target_quat is not None:
            if not np.all(np.isfinite(target_quat)) or np.linalg.norm(target_quat) < 1e-9:
                return IkResult("invalid", q_seed.copy(), float("inf"), float("inf"), 0, False)
            tq = target_quat / np.linalg.norm(target_quat)

        q = np.clip(q_seed.astype(np.float64), self.lower, self.upper)
        rows = 6 if use_rot else 3
        hold = self.hold_axis if not use_rot else None
        hold_target = 0.0
        if hold is not None:
            if hold_value is not None and np.isfinite(hold_value):
                hold_target = float(np.clip(hold_value, -1.0, 1.0))
            else:
                self.fk(q)
                hold_target = float(self.data.site_xmat[self.site_id].reshape(3, 3)[2, hold])
        err = np.zeros(rows)
        cur_quat = np.empty(4)
        conj = np.empty(4)
        qerr = np.empty(4)
        rot_err = np.zeros(3)
        it = 0
        pos_err_norm = rot_err_norm = float("inf")
        best_hold, since_best = float("inf"), 0
        for it in range(1, cfg.max_iterations + 1):
            self.data.qpos[self.qpos_adr] = q
            mujoco.mj_kinematics(self.model, self.data)
            mujoco.mj_comPos(self.model, self.data)
            err[:3] = target_pos - self.data.site_xpos[self.site_id]
            pos_err_norm = float(np.linalg.norm(err[:3]))
            if use_rot:
                mujoco.mju_mat2Quat(cur_quat, self.data.site_xmat[self.site_id])
                mujoco.mju_negQuat(conj, cur_quat)
                mujoco.mju_mulQuat(qerr, tq, conj)  # world-frame rotation error
                mujoco.mju_quat2Vel(rot_err, qerr, 1.0)
                rot_err_norm = float(np.linalg.norm(rot_err))
                err[3:] = cfg.rotation_weight * rot_err
            else:
                rot_err_norm = 0.0
            hold_err = 0.0
            if hold is not None:
                hold_err = hold_target - float(self.data.site_xmat[self.site_id].reshape(3, 3)[2, hold])
            if (
                pos_err_norm < cfg.position_tolerance
                and rot_err_norm < cfg.orientation_tolerance
                and abs(hold_err) < HOLD_TOLERANCE
            ):
                break
            if hold is not None and pos_err_norm < cfg.position_tolerance:
                # Position reached; stop once the (possibly unachievable) pitch stops improving.
                if abs(hold_err) < best_hold - 1e-5:
                    best_hold, since_best = abs(hold_err), 0
                else:
                    since_best += 1
                    if since_best >= HOLD_PATIENCE:
                        break

            mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, self.site_id)
            if use_rot:
                J = np.vstack([self._jacp[:, self.dof_adr], cfg.rotation_weight * self._jacr[:, self.dof_adr]])
            else:
                J = self._jacp[:, self.dof_adr]
            J = J * self.free
            lam2 = cfg.damping**2 + 1e-2 * float(err @ err)  # Levenberg-style adaptive damping
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(rows), err)
            step = float(np.max(np.abs(dq)))
            if step > cfg.max_step:
                dq *= cfg.max_step / step
            if hold is not None:
                a = self.data.site_xmat[self.site_id].reshape(3, 3)[:, hold]
                J2 = np.cross(self._jacr[:, self.dof_adr].T, a)[:, 2] * self.free  # d(a_z)/dq_i = (jr_i x a)_z
                N = np.eye(len(q)) - np.linalg.pinv(J, rcond=1e-4) @ J  # exact null-space projector
                J2N = N @ J2
                e2 = float(np.clip(hold_err, -HOLD_MAX_ERR, HOLD_MAX_ERR))
                dq2 = J2N * ((e2 - float(J2 @ dq)) / (float(J2 @ J2N) + HOLD_DAMPING))
                budget = cfg.max_step - float(np.max(np.abs(dq)))
                s2 = float(np.max(np.abs(dq2)))
                if s2 > budget:
                    dq2 *= max(budget, 0.0) / s2
                dq = dq + dq2
            q_new = np.clip(q + dq, self.lower, self.upper)
            if float(np.max(np.abs(q_new - q))) < cfg.stall_tolerance:
                q = q_new
                break
            q = q_new

        # Final residual at the returned q.
        p, quat = self.fk(q)
        pos_err_norm = float(np.linalg.norm(target_pos - p))
        if use_rot:
            mujoco.mju_negQuat(conj, quat)
            mujoco.mju_mulQuat(qerr, tq, conj)
            mujoco.mju_quat2Vel(rot_err, qerr, 1.0)
            rot_err_norm = float(np.linalg.norm(rot_err))
        else:
            rot_err_norm = 0.0
        ok = pos_err_norm < cfg.position_tolerance and rot_err_norm < cfg.orientation_tolerance
        if hold is not None and not ok:
            saved, self.hold_axis = self.hold_axis, None
            try:
                # Seeded from the pitch-holding result: keeps the pitch progress it made.
                plain = self.solve(q, target_pos, target_quat)
                if plain.position_error >= cfg.position_tolerance:
                    plain = self.solve(q_seed, target_pos, target_quat)
            finally:
                self.hold_axis = saved
            if plain.position_error < pos_err_norm:
                return plain
        at_limit = bool(np.any(np.isclose(q, self.lower, atol=1e-6) | np.isclose(q, self.upper, atol=1e-6)))
        return IkResult("converged" if ok else "unreachable", q, pos_err_norm, rot_err_norm, it, at_limit)
