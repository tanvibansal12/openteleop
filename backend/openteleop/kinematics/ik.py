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
    def __init__(self, model: mujoco.MjModel, site: str, joints: tuple[str, ...], config: IkConfig | None = None):
        self.model = model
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
        err = np.zeros(rows)
        cur_quat = np.empty(4)
        conj = np.empty(4)
        qerr = np.empty(4)
        rot_err = np.zeros(3)
        it = 0
        pos_err_norm = rot_err_norm = float("inf")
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
            if pos_err_norm < cfg.position_tolerance and rot_err_norm < cfg.orientation_tolerance:
                break

            mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, self.site_id)
            if use_rot:
                J = np.vstack([self._jacp[:, self.dof_adr], cfg.rotation_weight * self._jacr[:, self.dof_adr]])
            else:
                J = self._jacp[:, self.dof_adr]
            lam2 = cfg.damping**2 + 1e-2 * float(err @ err)  # Levenberg-style adaptive damping
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(rows), err)
            step = float(np.max(np.abs(dq)))
            if step > cfg.max_step:
                dq *= cfg.max_step / step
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
        at_limit = bool(np.any(np.isclose(q, self.lower, atol=1e-6) | np.isclose(q, self.upper, atol=1e-6)))
        return IkResult("converged" if ok else "unreachable", q, pos_err_norm, rot_err_norm, it, at_limit)
