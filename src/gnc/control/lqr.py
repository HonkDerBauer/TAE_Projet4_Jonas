"""Constant-gain LQR attitude controller with integral action and an actuator-lag model.

Linearized per-axis model (pitch and yaw are identical for the axisymmetric booster; roll angle
is free and roll rate is damped). Errors relative to the shaped reference:

    x = [ z, eps, eps_dot, a~ ]      z = integral of eps
    eps     = attitude - reference              [rad]
    eps_dot = omega - omega_ref                 [rad/s]
    a~      = delivered angular accel - w_ref_dot  (first-order actuator model, time constant
              tau_a: 2nd-order 6 Hz gimbal servo + one control period of delay)

    z' = eps,  eps' = eps_dot,  eps_dot' = a~ (+ disturbance),  a~' = (u - a~) / tau_a

The angular-acceleration input u is normalized by the current inertia, so ONE constant gain
K = lqr(A, B, Q, R) serves the whole burn although the inertia changes; torque = I(m)(w_ref_dot +
u). The delivered acceleration a~ is not measured: the controller propagates its own actuator
model from the commands it issued (limited to the gimbal authority delta_max * T * arm / I).
The integrator is frozen while the command exceeds that authority (conditional-integration
anti-windup); the command itself is not clipped here (``clip_command``), because the blended
allocation adds fin/RCS authority and saturates the actuators itself.
"""

from __future__ import annotations

import numpy as np
from scipy.linalg import solve_continuous_are

from core.frames import dcm_from_quat
from gnc.control.common import InertiaSchedule, ReferenceShaper, pointing_rotvec_to_axis


def lqr_gain(q_diag, r, tau_a):
    """Continuous LQR gain for the 4-state per-axis model above."""
    A = np.array(
        [
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0, -1.0 / tau_a],
        ]
    )
    B = np.array([[0.0], [0.0], [0.0], [1.0 / tau_a]])
    Q = np.diag(np.asarray(q_diag, float))
    R = np.array([[float(r)]])
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)
    return K.ravel(), A, B


_DEG5 = float(np.deg2rad(5.0))


class LQRController:
    def __init__(self, schedule, K, tau_a, shaper, tvc_max, roll_wn=1.0, roll_zeta=0.7,
                 int_limit=_DEG5, clip_command=False):
        self.schedule = schedule
        self.K = np.asarray(K, float)
        self.tau_a = float(tau_a)
        self.shaper = shaper
        self.tvc_max = float(tvc_max)
        self.roll_kd = 2.0 * roll_zeta * roll_wn
        self.int_limit = float(int_limit)
        # clip_command=True clips the command at the GIMBAL-only authority. With blended
        # allocation the fins/RCS add authority, so clipping here wastes it; by default the
        # allocation saturates the actuators and the estimate only drives the anti-windup.
        self.clip_command = bool(clip_command)

    def initial_memory(self) -> dict:
        return {**ReferenceShaper.initial_memory(), "lqr_t": None, "lqr_z": np.zeros(2),
                "lqr_a": np.zeros(2), "lqr_u": np.zeros(2), "lqr_sat": False}

    def __call__(self, x_hat, command, memory):
        t = getattr(x_hat, "t", None)
        inertia, _, arm = self.schedule(float(x_hat.m))
        axis, w_ref_n, wd_ref_n, mem = self.shaper(command.q_ref, t, memory)
        C = np.asarray(dcm_from_quat(np.asarray(x_hat.q_bn, float)))
        w_ref_b, wd_ref_b = C.T @ w_ref_n, C.T @ wd_ref_n
        w_ref_b[0] = wd_ref_b[0] = 0.0
        e_rot = pointing_rotvec_to_axis(x_hat.q_bn, axis)  # rotation needed: eps = -e_rot
        w = np.asarray(x_hat.w_body, float)

        dt = 0.0 if memory.get("lqr_t") is None or t is None else float(t) - float(memory["lqr_t"])
        z = np.asarray(memory.get("lqr_z", np.zeros(2)), float).copy()
        a = np.asarray(memory.get("lqr_a", np.zeros(2)), float).copy()
        u_prev = np.asarray(memory.get("lqr_u", np.zeros(2)), float)
        if dt > 0.0:
            a = a + (u_prev - a) * min(dt / self.tau_a, 1.0)  # internal actuator model
        eps = -e_rot[1:]
        eps_dot = (w - w_ref_b)[1:]
        if dt > 0.0 and not memory.get("lqr_sat", False):
            z = np.clip(z + eps * dt, -self.int_limit, self.int_limit)

        # torque authority of the gimbal at the commanded thrust (angular accel per axis)
        thrust = float(np.linalg.norm(command.thrust_vector))
        a_max = self.tvc_max * thrust * abs(arm) / np.maximum(inertia[1:], 1.0)
        a_tilde = a - wd_ref_b[1:]
        x = np.stack([z, eps, eps_dot, a_tilde], axis=1)  # (2 axes, 4 states)
        u_fb = -(x @ self.K)
        u_total = wd_ref_b[1:] + u_fb
        if thrust > 1.0:
            sat = bool(np.any(np.abs(u_total) > a_max))
            u_model = np.clip(u_total, -a_max, a_max)  # what the gimbal can deliver
        else:  # engine off: no TVC authority, nothing to wind up
            sat = True
            u_model = np.zeros(2)
        u_cmd = u_model if self.clip_command else u_total
        tau = np.zeros(3)
        tau[1:] = inertia[1:] * u_cmd
        tau[0] = -inertia[0] * self.roll_kd * w[0]
        mem = {**mem, "lqr_t": t, "lqr_z": z, "lqr_a": a, "lqr_u": u_model, "lqr_sat": sat}
        return command.replace(tau_body=tau, w_ref=w_ref_b), mem


def build(ctx):
    cfg = ctx.cfg
    tau_a = float(cfg.get("actuator_tau_s", 0.06))
    K, _, _ = lqr_gain(list(cfg.Q_diag), float(cfg.R), tau_a)
    return LQRController(
        InertiaSchedule(ctx.params, float(cfg.get("inertia_model_scale", 1.0))),
        K,
        tau_a,
        ReferenceShaper(
            tau=float(cfg.get("shaper_tau_s", 0.3)),
            w_max=np.deg2rad(float(cfg.get("shaper_rate_max_dps", 5.0))),
            wdot_max=np.deg2rad(float(cfg.get("shaper_accel_max_dps2", 3.0))),
        ),
        float(ctx.params.actuator.tvc_deflection_max_rad),
        roll_wn=float(cfg.get("roll_wn", 1.0)),
        roll_zeta=float(cfg.get("roll_zeta", 0.7)),
        int_limit=np.deg2rad(float(cfg.get("integral_limit_deg", 5.0))),
        clip_command=bool(cfg.get("clip_command", False)),
    )
