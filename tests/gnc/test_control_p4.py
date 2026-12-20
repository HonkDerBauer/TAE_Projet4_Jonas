"""Project 4 attitude controllers, command shaping and terminal-law options."""

from types import SimpleNamespace

import numpy as np
import pytest

from core.frames import dcm_from_quat, quat_from_axis_angle, quat_mul
from gnc.control.common import ReferenceShaper, pointing_rotvec, pointing_rotvec_to_axis
from gnc.control.lqr import LQRController, lqr_gain
from gnc.guidance.base import upright_quat
from gnc.guidance.terminal import TerminalDescent


def _tilted(angle_rad, axis=(0.0, 1.0, 0.0)):
    """Upright attitude tilted by ``angle_rad`` about a NED axis."""
    return quat_mul(quat_from_axis_angle(np.asarray(axis, float), angle_rad), upright_quat())


def test_pointing_rotvec_is_the_full_angle():
    q_ref = _tilted(np.deg2rad(10.0))
    e = pointing_rotvec(upright_quat(), q_ref)
    assert np.linalg.norm(e) == pytest.approx(np.deg2rad(10.0), rel=1e-6)
    assert e[0] == pytest.approx(0.0, abs=1e-12)  # roll free
    axis = np.asarray(dcm_from_quat(q_ref))[:, 0]
    assert np.allclose(pointing_rotvec_to_axis(upright_quat(), axis), e, atol=1e-9)


def test_lqr_gain_is_stabilizing_and_weights_raise_bandwidth():
    slow, A, B = lqr_gain([0.2, 3.0, 0.5, 0.0], 1.0, 0.06)
    fast, _, _ = lqr_gain([5.0, 50.0, 5.0, 0.0], 1.0, 0.06)
    for K in (slow, fast):
        assert np.all(np.linalg.eigvals(A - B @ K[None, :]).real < 0.0)
    # heavier error weighting -> stiffer proportional gain
    assert fast[1] > slow[1]


def test_shaper_respects_rate_and_accel_limits_and_converges():
    shp = ReferenceShaper(tau=0.3, w_max=np.deg2rad(5.0), wdot_max=np.deg2rad(3.0))
    up = np.array([0.0, 0.0, -1.0])
    target = np.asarray(dcm_from_quat(_tilted(np.deg2rad(8.0))))[:, 0]
    mem = {}
    _, _, _, mem = shp.step_axis(up, 0.0, mem)
    dt, rates, accels = 0.02, [], []
    for k in range(1, 800):
        a, w, wd, mem = shp.step_axis(target, k * dt, mem)
        rates.append(np.linalg.norm(w))
        accels.append(np.linalg.norm(wd))
    assert max(rates) <= np.deg2rad(5.0) + 1e-9
    assert max(accels) <= np.deg2rad(3.0) + 1e-6
    assert np.degrees(np.arccos(np.clip(a @ target, -1, 1))) < 0.05


def _lqr():
    K, _, _ = lqr_gain([1.0, 12.0, 2.0, 0.0], 1.0, 0.06)
    sched = lambda m: (np.array([5e4, 4e6, 4e6]), -29.0, 13.0)  # noqa: E731
    sched.I_wet = np.array([5e4, 4e6, 4e6])
    return LQRController(sched, K, 0.06, ReferenceShaper(), tvc_max=0.14)


def _cmd(q_ref, thrust=4e5):
    return SimpleNamespace(
        q_ref=q_ref, thrust_vector=np.array([0.0, 0.0, -thrust]), w_ref=np.zeros(3),
        replace=lambda **kw: SimpleNamespace(**kw),
    )


def test_lqr_torque_turns_towards_reference_and_respects_authority():
    ctl = _lqr()
    x = SimpleNamespace(q_bn=upright_quat(), w_body=np.zeros(3), m=30000.0, t=0.0)
    mem = ctl.initial_memory()
    q_ref = _tilted(np.deg2rad(2.0))
    out, mem = ctl(x, _cmd(q_ref), mem)
    e = pointing_rotvec(upright_quat(), q_ref)
    assert out.tau_body @ e > 0.0  # torque rotates body +x towards the reference
    a_max = 0.14 * 4e5 * 13.0 / 4e6
    assert np.all(np.abs(out.tau_body[1:]) <= 4e6 * a_max + 1e-6)


def test_lqr_integrator_frozen_while_saturated():
    ctl = _lqr()
    mem = ctl.initial_memory()
    q_ref = _tilted(np.deg2rad(40.0))  # far outside the authority -> saturated
    for k in range(50):
        x = SimpleNamespace(q_bn=upright_quat(), w_body=np.zeros(3), m=30000.0, t=0.02 * k)
        _, mem = ctl(x, _cmd(q_ref), mem)
    assert mem["lqr_sat"]
    assert np.all(np.abs(mem["lqr_z"]) < np.deg2rad(1.0))


def _terminal_state(h, v):
    return SimpleNamespace(r_ned=np.array([0.0, 0.0, -h]), v_ned=np.asarray(v, float), m=28000.0)


def test_terminal_lateral_cap_from_min_thrust_gives_more_authority():
    x = _terminal_state(2.0, [2.0, 0.0, 1.6])
    rho_min = 2.9e5
    base = TerminalDescent(1.5, 9.81, lateral_tau_s=3.0, lateral_tilt_max_deg=4.0)
    new = TerminalDescent(1.5, 9.81, lateral_tau_s=3.0, lateral_tilt_max_deg=4.0,
                          lateral_cap_from_min_thrust=True)
    lat = lambda T: np.hypot(T[0], T[1])  # noqa: E731
    assert lat(new.command(x, rho_min, 9e5)) > lat(base.command(x, rho_min, 9e5))


def test_terminal_stop_altitude_holds_min_thrust_above_ground():
    x = _terminal_state(1.0, [0.0, 0.0, 0.1])  # sink below stop_vz, 1 m up
    assert TerminalDescent(1.5, 9.81).command(x, 2.9e5, 9e5) is None  # Project 3: cut
    held = TerminalDescent(1.5, 9.81, stop_alt_m=0.3).command(x, 2.9e5, 9e5)
    assert held is not None and np.linalg.norm(held) == pytest.approx(2.9e5)
    x_low = _terminal_state(0.2, [0.0, 0.0, 0.1])
    assert TerminalDescent(1.5, 9.81, stop_alt_m=0.3).command(x_low, 2.9e5, 9e5) is None
