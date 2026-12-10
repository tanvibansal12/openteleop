"""Gravity feed-forward for position-controlled arms (a controller feature, not physics).

Problem: a position actuator  tau = gear * (gain * ctrl + b0 + b1 * q)  only produces torque
from tracking error, so a stiff-enough-to-be-safe P gain leaves a static sag under gravity
(ALOHA: ~16 mm at the neutral pose, wrist-angle kp = 37 N*m/rad).

Feed-forward: compute the gravity torque g(q_cmd) the arm needs at the *commanded*
configuration (inverse dynamics with zero velocity and acceleration, robot bodies only) and
choose ctrl so that the actuator produces exactly that torque when q = q_cmd:

    ctrl = (g(q_cmd) / gear - b0 - b1 * q_cmd) / gain      (= q_cmd + g / kp for a plain position servo)

The simulated physics is untouched (gravity still acts on every body); only the setpoint sent
to the actuator changes. Not compensated: payloads held in the gripper (they are separate
bodies), joint friction (leaves a small dead band), and offsets clipped by ctrlrange near joint
limits. On hardware this corresponds to a model-based setpoint offset / current feed-forward and
would need robot-specific validation.
"""

from __future__ import annotations

import mujoco
import numpy as np
from numpy.typing import NDArray


class GravityFeedforward:
    def __init__(
        self, model: mujoco.MjModel, qadr: NDArray[np.int_], dofadr: NDArray[np.int_], actuators: NDArray[np.int_]
    ):
        self.m = model
        self.d = mujoco.MjData(model)  # private: never touches the live simulation state
        self.qadr = qadr
        self.dofadr = dofadr
        self.act = actuators
        for a in actuators:
            if int(model.actuator_dyntype[a]) != int(mujoco.mjtDyn.mjDYN_NONE):
                raise ValueError("gravity feed-forward requires actuators without activation dynamics")
            if int(model.actuator_trntype[a]) != int(mujoco.mjtTrn.mjTRN_JOINT):
                raise ValueError("gravity feed-forward requires joint-transmission actuators")
            if model.actuator_gainprm[a, 0] <= 0 or np.any(model.actuator_gainprm[a, 1:3] != 0):
                raise ValueError("gravity feed-forward requires a constant positive actuator gain")
        self.gain = model.actuator_gainprm[actuators, 0].copy()
        self.b0 = model.actuator_biasprm[actuators, 0].copy()
        self.b1 = model.actuator_biasprm[actuators, 1].copy()
        self.gear = model.actuator_gear[actuators, 0].copy()
        self.last_torque = np.zeros(len(actuators))  # [N*m or N], for telemetry / tests

    def gravity_torque(self, qpos_full: NDArray[np.float64], q_cmd: NDArray[np.float64]) -> NDArray[np.float64]:
        """Generalised gravity force on the arm joints at q_cmd (other joints at their current values)."""
        d = self.d
        d.qpos[:] = qpos_full
        d.qpos[self.qadr] = q_cmd
        d.qvel[:] = 0.0
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)
        out = np.zeros(self.m.nv)
        mujoco.mj_rne(self.m, d, 0, out)  # zero velocity & acceleration -> gravity only
        return np.asarray(out[self.dofadr], dtype=np.float64)

    def ctrl(self, qpos_full: NDArray[np.float64], q_cmd: NDArray[np.float64]) -> NDArray[np.float64]:
        """Actuator ctrl that holds q_cmd against gravity (before ctrlrange clamping by MuJoCo)."""
        tau = self.gravity_torque(qpos_full, q_cmd)
        self.last_torque = tau
        return np.asarray((tau / self.gear - self.b0 - self.b1 * q_cmd) / self.gain, dtype=np.float64)
