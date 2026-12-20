"""Tracking metrics for the attitude / thrust-direction controller (Project 4).

All errors are evaluated against the TRUE vehicle state (the controller itself only sees the
estimate). The tracking window is the powered phase: from the first thrust-mode command to the
last one with the engine burning.

    pointing error   angle between true body +x and the reference body +x (guidance q_ref)
    thrust error     angle between the commanded NED thrust direction and the realized one
                     (true attitude + true gimbal deflection)
    e_RMS            sqrt( 1/(tf - t0) * integral ||e||^2 dt )
    e_max            max ||e||  (dominated by the guidance step at ignition: reference jumps
                     ~8 deg while the vehicle is upright); also reported after 5 s
    settle / overshoot  ignition-step transient: first time the error falls below 20 % of its
                     initial value, and the largest error in the 5 s after that
    eta_sat          time with the gimbal at its deflection or rate limit / (tf - t0)
    J_u              integral ||delta_cmd||^2 dt   (commanded gimbal angles, rad^2 s)
"""

from __future__ import annotations

import numpy as np

from core.frames import dcm_from_quat


def _axis(q):
    return np.asarray(dcm_from_quat(np.asarray(q, float)))[:, 0]


def _angle(a, b):
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return float(np.arccos(np.clip(a @ b / (na * nb), -1.0, 1.0)))


def gimbal_direction_body(gimbal_pitch, gimbal_yaw):
    """Body-frame thrust direction for a [pitch, yaw] gimbal deflection (allocation convention:
    gimbal_pitch = -asin(d_z), gimbal_yaw = atan2(d_y, d_x))."""
    dz = -np.sin(gimbal_pitch)
    c = np.cos(gimbal_pitch)
    return np.array([c * np.cos(gimbal_yaw), c * np.sin(gimbal_yaw), dz])


def tracking_series(result):
    """Time series on the control-log grid: t, pointing error, thrust error, gimbal cmd/actual."""
    log = result.aux.get("control_log") or []
    if not log:
        raise ValueError("result has no control_log (run with the GNC stack)")
    t_log = np.array([e["t"] for e in log])
    t, q = np.asarray(result.t), np.asarray(result.q_bn)
    tvc = np.asarray(result.tvc)[:, 0, :]
    throttle = np.asarray(result.throttle_act).max(axis=1)
    n = len(log)
    out = {k: np.zeros(n) for k in ("point_err", "thrust_err", "ref_tilt", "true_tilt", "burn")}
    out["gimbal_cmd"] = np.array([e["gimbal_cmd"] for e in log])
    out["gimbal_act"] = np.zeros((n, 2))
    out["tau"] = np.array([e["tau"] for e in log])
    out["mode"] = np.array([e["mode"] for e in log])
    up = np.array([0.0, 0.0, -1.0])
    for k, e in enumerate(log):
        i = min(int(np.searchsorted(t, e["t"], side="right")) - 1, len(t) - 1)
        i = max(i, 0)
        C = np.asarray(dcm_from_quat(q[i]))
        bx, rx = C[:, 0], _axis(e["q_ref"])
        out["point_err"][k] = _angle(bx, rx)
        out["ref_tilt"][k] = _angle(rx, up)
        out["true_tilt"][k] = _angle(bx, up)
        out["gimbal_act"][k] = tvc[i]
        thrust_dir = C @ gimbal_direction_body(*tvc[i])
        out["thrust_err"][k] = _angle(thrust_dir, np.asarray(e["thrust_ned"]))
        out["burn"][k] = float(e["mode"] == 0 and throttle[i] > 0.02)
    out["t"] = t_log
    return out


def tracking_metrics(result, tvc_max, tvc_rate_max, sat_frac=0.98):
    """Brief metrics over the powered window (see module docstring); angles in degrees.

    Errors and control effort use the control-log grid (every control tick). Gimbal rate and
    saturation use the plant log grid, where the REALIZED deflection is sampled: a deflection
    sample counts as saturated when the commanded deflection (latest control tick) is at the
    deflection limit or the realized rate is at the rate limit.
    """
    s = tracking_series(result)
    idx = np.flatnonzero(s["burn"] > 0.5)
    if idx.size < 2:
        raise ValueError("no powered window in this run")
    w = slice(idx[0], idx[-1] + 1)
    t = s["t"][w]
    dt = np.diff(t, append=t[-1])
    span = float(t[-1] - t[0])

    def rms(x):
        return float(np.sqrt(np.sum(x**2 * dt) / span))

    g_cmd = s["gimbal_cmd"][w]
    # realized gimbal on the plant log grid inside the window
    tp = np.asarray(result.t)
    gp = np.asarray(result.tvc)[:, 0, :]
    sel = (tp >= t[0]) & (tp <= t[-1])
    tp, gp = tp[sel], gp[sel]
    rate = np.diff(gp, axis=0) / np.maximum(np.diff(tp), 1e-9)[:, None]
    k = np.clip(np.searchsorted(t, tp[1:], side="right") - 1, 0, len(t) - 1)
    sat = (np.abs(g_cmd[k]).max(axis=1) >= sat_frac * tvc_max) | (
        np.abs(rate).max(axis=1) >= sat_frac * tvc_rate_max
    )
    dtp = np.diff(tp)
    # transient after the ignition step: settling = first time the error falls below 20 % of
    # its initial value; overshoot = largest error in the 5 s after that; post-transient max =
    # largest error from 5 s after ignition on
    e = s["point_err"][w]
    below = np.flatnonzero(e < 0.2 * max(e[0], 1e-9))
    k_set = int(below[0]) if below.size else len(e) - 1
    after = (t >= t[k_set]) & (t <= t[k_set] + 5.0)
    return {
        "settle_s": float(t[k_set] - t[0]),
        "overshoot_deg": float(np.rad2deg(np.max(e[after]))) if after.any() else 0.0,
        "point_max_post_deg": float(np.rad2deg(np.max(e[t >= t[0] + 5.0])))
        if np.any(t >= t[0] + 5.0) else 0.0,
        "t0": float(t[0]),
        "tf": float(t[-1]),
        "point_rms_deg": np.rad2deg(rms(s["point_err"][w])),
        "point_max_deg": float(np.rad2deg(np.max(s["point_err"][w]))),
        "thrust_rms_deg": np.rad2deg(rms(s["thrust_err"][w])),
        "thrust_max_deg": float(np.rad2deg(np.max(s["thrust_err"][w]))),
        "gimbal_max_deg": float(np.rad2deg(np.max(np.abs(g_cmd)))),
        "gimbal_rate_max_dps": float(np.rad2deg(np.max(np.abs(rate)))) if rate.size else 0.0,
        "sat_fraction": float(np.sum(sat * dtp) / max(float(np.sum(dtp)), 1e-9)),
        "effort_J_u": float(np.sum(np.sum(g_cmd**2, axis=1) * dt)),
        "torque_rms_Nm": rms(np.linalg.norm(s["tau"][w], axis=1)),
    }
