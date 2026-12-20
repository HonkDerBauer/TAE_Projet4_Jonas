"""Classical improvement of the baseline PD: command shaping with rate/acceleration feed-forward.

Differences to :mod:`gnc.control.pd` (everything else, incl. the gains' targets, is identical):

1. Command shaping: the guidance attitude reference arrives without a rate (w_ref = 0), so the
   baseline's damping term resists the very rotation it should follow and leaves a ramp lag of
   about (2 zeta / wn) * omega_ref; and it contains steps the TVC cannot follow. A rate- and
   acceleration-limited prefilter (:class:`~gnc.control.common.ReferenceShaper`) produces a
   smooth reference axis plus its rate and acceleration; the controller tracks that axis, the
   rate enters the damping term and I * w_ref_dot is fed forward as torque.
2. The pointing error is the true rotation vector (theta * axis), not sin(theta/2) * axis, so the
   designed stiffness Kp = I wn^2 is actually achieved.
3. Gain scheduling: Kp and Kd use the inertia at the ESTIMATED mass instead of the wet inertia.

    tau = I(m) [ wn^2 e + 2 zeta wn (w_ref - w) + w_ref_dot ]     (pitch/yaw; roll damped only)
"""

from __future__ import annotations

import numpy as np

from core.frames import dcm_from_quat
from gnc.control.common import (
    InertiaSchedule,
    ReferenceShaper,
    pointing_rotvec,
    pointing_rotvec_to_axis,
)


class PDFeedForwardController:
    def __init__(self, schedule, wn, zeta, shaper, use_ff=True, use_schedule=True):
        self.schedule = schedule
        self.wn = np.asarray(wn, float)
        self.zeta = float(zeta)
        self.shaper = shaper
        self.use_ff = bool(use_ff)
        self.use_schedule = bool(use_schedule)

    def initial_memory(self) -> dict:
        return ReferenceShaper.initial_memory()

    def __call__(self, x_hat, command, memory):
        inertia = (
            self.schedule(float(x_hat.m))[0] if self.use_schedule else self.schedule.I_wet
        )
        w = np.asarray(x_hat.w_body, float)
        w_ref_b = np.zeros(3)
        wd_ref_b = np.zeros(3)
        mem = memory
        if self.use_ff:
            axis, w_ref_n, wd_ref_n, mem = self.shaper(
                command.q_ref, getattr(x_hat, "t", None), memory
            )
            e = pointing_rotvec_to_axis(x_hat.q_bn, axis)  # track the SHAPED reference
            C = np.asarray(dcm_from_quat(np.asarray(x_hat.q_bn, float)))
            w_ref_b, wd_ref_b = C.T @ w_ref_n, C.T @ wd_ref_n
            w_ref_b[0] = wd_ref_b[0] = 0.0  # roll is free
        else:
            e = pointing_rotvec(x_hat.q_bn, command.q_ref)
        kp = inertia * self.wn**2
        kd = 2.0 * self.zeta * inertia * self.wn
        kp[0] = 0.0  # roll angle free; roll rate damped
        tau = kp * e + kd * (w_ref_b - w) + inertia * wd_ref_b
        return command.replace(tau_body=tau, w_ref=w_ref_b), mem


def build(ctx):
    cfg = ctx.cfg
    return PDFeedForwardController(
        InertiaSchedule(ctx.params, float(cfg.get("inertia_model_scale", 1.0))),
        list(cfg.wn_axis),
        float(cfg.zeta),
        ReferenceShaper(
            tau=float(cfg.get("shaper_tau_s", 0.3)),
            w_max=np.deg2rad(float(cfg.get("shaper_rate_max_dps", 5.0))),
            wdot_max=np.deg2rad(float(cfg.get("shaper_accel_max_dps2", 3.0))),
        ),
        use_ff=bool(cfg.get("feedforward", True)),
        use_schedule=bool(cfg.get("gain_schedule", True)),
    )
