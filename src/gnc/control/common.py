"""Shared building blocks for the Project 4 attitude controllers.

* :func:`pointing_rotvec` - pointing error as a true rotation vector (theta * axis). The baseline
  PD uses ``sin(theta/2) * axis``, i.e. half the angle, which halves its effective stiffness.
* :class:`InertiaSchedule` - current principal inertia, CG and TVC lever arm from the estimated
  mass, with the same tank model the plant integrates (nominal parameters, no truth).
* :class:`ReferenceShaper` - command shaping: the guidance sends an attitude reference without a
  rate (``w_ref = 0``); the shaper low-pass filters the reference pointing axis and estimates its
  angular rate and acceleration for feed-forward.
"""

from __future__ import annotations

import numpy as np

from core.frames import dcm_from_quat
from gnc.control.pd import pointing_error
from plant.mass_properties import dual_tank_properties


def pointing_rotvec(q_hat, q_ref):
    """Body-frame rotation vector (theta * axis) that turns body +x onto the reference +x.
    The roll component is zero (axisymmetric vehicle)."""
    v = np.asarray(pointing_error(q_hat, q_ref), float)
    s = float(np.linalg.norm(v))
    if s < 1e-12:
        return np.zeros(3)
    return 2.0 * np.arcsin(min(s, 1.0)) * v / s


class InertiaSchedule:
    """Principal inertia, CG station and TVC lever arm as functions of the (estimated) mass."""

    def __init__(self, params, model_scale=1.0):
        self.scale = float(model_scale)  # controller-side inertia model error (robustness tests)
        self.mass = params.mass
        self.rcs0 = float(params.actuator.rcs_fuel0)
        self.m_dry = float(params.mass.m_dry)
        self.x_eng = float(params.geom.x_eng)
        self.dual = bool(params.mass.dual_tank)
        self.I_wet = np.asarray(params.mass.I_wet, float) * self.scale

    def __call__(self, m):
        m = float(m)
        if not self.dual:
            return self.I_wet.copy(), float(self.mass.x_cg_wet), float(
                self.mass.x_cg_wet
            ) - self.x_eng
        gas = min(self.rcs0, max(m - self.m_dry, 0.0))
        cg, inertia, *_ = dual_tank_properties(m, gas, self.mass)
        return np.asarray(inertia, float) * self.scale, float(cg), float(cg - self.x_eng)


_DEG5, _DEG3 = float(np.deg2rad(5.0)), float(np.deg2rad(3.0))


class ReferenceShaper:
    """Command shaping: a rate- and acceleration-limited prefilter on the reference pointing axis.

    The guidance attitude reference contains steps (at ignition and in the endgame) and arrives
    without a rate. The shaper moves a smoothed axis ``a`` towards the raw reference axis with a
    critically damped second-order law (time constant ``tau``) whose angular acceleration is
    limited to ``wdot_max`` and whose angular rate is limited to ``w_max`` - values the TVC can
    actually follow. The controller tracks the SHAPED axis and uses its rate and acceleration
    (omega = a x a_dot, perpendicular part only: roll is free) as feed-forward, so reference,
    rate and acceleration stay consistent. Returns (axis, omega, omega_dot) in NED.
    """

    def __init__(self, tau=0.3, w_max=_DEG5, wdot_max=_DEG3):
        self.tau, self.w_max, self.wdot_max = float(tau), float(w_max), float(wdot_max)

    @staticmethod
    def initial_memory():
        return {"shp_t": None, "shp_a": None, "shp_w": None}

    def __call__(self, q_ref, t, mem):
        r = np.asarray(dcm_from_quat(np.asarray(q_ref, float)))[:, 0]
        return self.step_axis(r, t, mem)

    def step_axis(self, r, t, mem):
        """Advance the shaped axis towards the unit direction ``r`` (NED)."""
        r = np.asarray(r, float)
        r = r / max(float(np.linalg.norm(r)), 1e-12)
        if mem.get("shp_t") is None or t is None:
            new = {"shp_t": t, "shp_a": r, "shp_w": np.zeros(3)}
            return r, np.zeros(3), np.zeros(3), {**mem, **new}
        dt = float(t) - float(mem["shp_t"])
        a, w = np.asarray(mem["shp_a"], float), np.asarray(mem["shp_w"], float)
        if dt <= 0.0:
            return a, w, np.zeros(3), mem
        wn = 1.0 / self.tau
        # angular error of the shaped axis w.r.t. the raw reference, as a rotation vector
        axis = np.cross(a, r)
        s_, c_ = float(np.linalg.norm(axis)), float(np.clip(a @ r, -1.0, 1.0))
        e = np.zeros(3) if s_ < 1e-12 else np.arctan2(s_, c_) * axis / s_
        w_perp = w - (w @ a) * a
        wd = wn**2 * e - 2.0 * wn * w_perp  # critically damped angular tracking law
        nwd = float(np.linalg.norm(wd))
        if nwd > self.wdot_max:
            wd *= self.wdot_max / nwd
        w_new = w_perp + dt * wd
        nw = float(np.linalg.norm(w_new))
        if nw > self.w_max:
            w_new *= self.w_max / nw
        wd = (w_new - w_perp) / dt
        # rotate the axis by w_new * dt (Rodrigues; w_new is perpendicular to a)
        ang = float(np.linalg.norm(w_new)) * dt
        if ang > 1e-12:
            k = w_new / np.linalg.norm(w_new)
            a = a * np.cos(ang) + np.cross(k, a) * np.sin(ang)
        a = a / max(float(np.linalg.norm(a)), 1e-12)
        return a, w_new, wd, {**mem, "shp_t": float(t), "shp_a": a, "shp_w": w_new}


def pointing_rotvec_to_axis(q_hat, axis_ned):
    """Body-frame rotation vector turning body +x onto the NED direction ``axis_ned``."""
    C = np.asarray(dcm_from_quat(np.asarray(q_hat, float)))
    d = C.T @ np.asarray(axis_ned, float)
    rot = np.array([0.0, -d[2], d[1]])  # cross([1, 0, 0], d)
    s = float(np.linalg.norm(rot))
    if s < 1e-12:
        return np.zeros(3) if d[0] > 0.0 else np.array([0.0, 0.0, np.pi])
    return np.arctan2(s, float(d[0])) * rot / s
