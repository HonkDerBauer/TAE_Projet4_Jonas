# ruff: noqa: E501  (plotting script: long matplotlib calls are clearer unwrapped)
"""Project 4 figures and tables from the control campaign (scripts/run_control_campaign.py).

Writes into ``report_assets/``:
    control_reference.pdf/png    Fig. 1  reference vs actual tilt (PD baseline vs LQR), trajectory
    control_error.pdf/png        Fig. 2  pointing error over time, baseline vs selected controllers
    control_actuator.pdf/png     Fig. 3  commanded vs realized gimbal (LQR), gimbal rate
    control_limits.pdf/png       Fig. 4  tracking under actuator limitations (rate, deflection)
    control_uncertainty.pdf/png  Fig. 5  tracking under thrust misalignment and inertia error
    control_weights.pdf/png      Fig. 6  LQR Q/R weighting sweep (needs --sweep or cached sweep)
    control_table.tex            comparison table (brief's metrics, mean over seeds)
    control_metrics.json         the same numbers

    python report_assets/generate_control.py                       # figures + table
    python report_assets/generate_control.py --sweep               # also (re)run the Q/R sweep
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src"))

CTRL = {
    "pd": ("PD baseline", "#8a8f98", "-"),
    "pd_ff": ("PD + command shaping", "#257de0", "--"),
    "lqr": ("LQR (selected)", "#00b894", "-"),
}
CASE_LABEL = {
    "nominal": "Nominal",
    "rate_limited": "Gimbal rate 5 deg/s",
    "deflection_limited": "Gimbal deflection 2 deg",
    "fast_reference": "Faster reference (15 deg/s)",
    "tvc_bias": "1.5 deg yaw misalignment",
    "inertia_error": "Inertia model -30 %",
}
SWEEP = [0.01, 0.05, 0.25, 1.0, 4.0, 16.0]  # Q scale factors (R = 1)


def _style(ax):
    ax.grid(True, color="#e3e3e3", lw=0.6)
    ax.spines[["top", "right"]].set_visible(False)


def _save(fig, name):
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(OUT / f"{name}.{ext}", bbox_inches="tight", dpi=200)
    plt.close(fig)


def _series(camp, ctrl, case):
    f = camp / "series" / f"{ctrl}__{case}__s0.npz"
    return dict(np.load(f)) if f.exists() else None


def _burn(s):
    b = s["burn"] > 0.5
    idx = np.flatnonzero(b)
    return slice(idx[0], idx[-1] + 1)


def fig_reference(camp):
    fig, ax = plt.subplots(1, 3, figsize=(7.4, 2.6))
    for k, ctrl in enumerate(("pd", "lqr")):
        s = _series(camp, ctrl, "nominal")
        w = _burn(s)
        t = s["t"][w]
        ax[k].plot(t, np.rad2deg(s["ref_tilt"][w]), color="#e86a1c", lw=1.0, label="reference (guidance)")
        ax[k].plot(t, np.rad2deg(s["true_tilt"][w]), color=CTRL[ctrl][1], lw=1.4, label="actual")
        ax[k].set(title=f"Tilt, {CTRL[ctrl][0]}", xlabel="Time [s]", ylabel="Tilt [deg]")
        _style(ax[k])
    ax[0].legend(frameon=False, fontsize=7)
    for ctrl in CTRL:
        s = _series(camp, ctrl, "nominal")
        r = s["r_ned"]
        ax[2].plot(r[:, 0], -r[:, 2] / 1e3, color=CTRL[ctrl][1], ls=CTRL[ctrl][2], lw=1.2,
                   label=CTRL[ctrl][0])
    ax[2].plot([0], [0], "k^", ms=5)
    ax[2].set(title="Trajectory", xlabel="North [m]", ylabel="Altitude [km]")
    ax[2].legend(frameon=False, fontsize=6.5)
    _style(ax[2])
    _save(fig, "control_reference")


def fig_error(camp):
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 2.7))
    for ctrl, (label, color, ls) in CTRL.items():
        s = _series(camp, ctrl, "nominal")
        w = _burn(s)
        ax[0].plot(s["t"][w], np.rad2deg(s["point_err"][w]), color=color, ls=ls, lw=1.1, label=label)
        ax[1].plot(s["t"][w], np.rad2deg(s["thrust_err"][w]), color=color, ls=ls, lw=1.1)
    ax[0].set(title="Attitude (pointing) error", xlabel="Time [s]", ylabel="[deg]")
    ax[1].set(title="Thrust-direction error", xlabel="Time [s]", ylabel="[deg]")
    for a in ax:
        _style(a)
    ax[0].legend(frameon=False, fontsize=7)
    _save(fig, "control_error")


def fig_actuator(camp):
    s = _series(camp, "lqr", "nominal")
    w = _burn(s)
    t = s["t"][w]
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 2.7))
    for j, (name, c) in enumerate((("pitch", "#00b894"), ("yaw", "#6a4ce2"))):
        ax[0].plot(t, np.rad2deg(s["gimbal_cmd"][w][:, j]), color=c, lw=0.8, alpha=0.6,
                   label=f"{name} commanded")
        tp, g = s["t_plant"], s["tvc"]
        sel = (tp >= t[0]) & (tp <= t[-1])
        ax[0].plot(tp[sel], np.rad2deg(g[sel, j]), color=c, lw=1.5, label=f"{name} realized")
    ax[0].axhline(8, color="#c0392b", lw=0.7, ls="--")
    ax[0].axhline(-8, color="#c0392b", lw=0.7, ls="--")
    ax[0].set(title="Gimbal deflection, LQR (limit 8 deg)", xlabel="Time [s]", ylabel="[deg]")
    for ctrl, (label, color, ls) in CTRL.items():
        s2 = _series(camp, ctrl, "nominal")
        w2 = _burn(s2)
        tp, g = s2["t_plant"], s2["tvc"]
        sel = (tp >= s2["t"][w2][0]) & (tp <= s2["t"][w2][-1])
        rate = np.rad2deg(np.abs(np.diff(g[sel], axis=0)).max(axis=1) / np.diff(tp[sel]))
        ax[1].plot(tp[sel][1:], rate, color=color, ls=ls, lw=0.9, label=label)
    ax[1].axhline(20, color="#c0392b", lw=0.7, ls="--")
    ax[1].set(title="Realized gimbal rate (limit 20 deg/s)", xlabel="Time [s]", ylabel="[deg/s]")
    for a in ax:
        _style(a)
    ax[0].legend(frameon=False, fontsize=6.5, ncol=2)
    ax[1].legend(frameon=False, fontsize=6.5)
    _save(fig, "control_actuator")


def _case_fig(camp, cases, name, summary):
    n = len(cases) + 1
    rows = 1 if n <= 3 else 2
    cols = n if rows == 1 else 2
    fig, ax = plt.subplots(rows, cols, figsize=(7.4, 2.8 * rows))
    ax = np.atleast_1d(ax).ravel()
    for k, case in enumerate(cases):
        for ctrl, (label, color, ls) in CTRL.items():
            s = _series(camp, ctrl, case)
            w = _burn(s)
            ax[k].plot(s["t"][w], np.rad2deg(s["point_err"][w]), color=color, ls=ls, lw=1.0,
                       label=label)
        ax[k].set(title=CASE_LABEL[case], xlabel="Time [s]", ylabel="Pointing error [deg]")
        _style(ax[k])
    ax[0].legend(frameon=False, fontsize=6.5)
    groups = ["nominal", *cases]
    x = np.arange(len(groups))
    for j, ctrl in enumerate(CTRL):
        vals = [summary[f"{ctrl}/{g}"]["point_rms_deg"]["mean"] for g in groups]
        errs = [summary[f"{ctrl}/{g}"]["point_rms_deg"]["std"] for g in groups]
        ax[-1].bar(x + (j - 1) * 0.27, vals, 0.27, yerr=errs, color=CTRL[ctrl][1],
                   label=CTRL[ctrl][0], capsize=2)
    short = {"nominal": "nominal", "rate_limited": "rate 5", "deflection_limited": "defl. 2",
             "fast_reference": "fast ref.", "tvc_bias": "misalign.", "inertia_error": "inertia"}
    ax[-1].set_xticks(x, [short[g] for g in groups], fontsize=7)
    ax[-1].set(title="RMS (5 seeds)", ylabel="[deg]")
    _style(ax[-1])
    _save(fig, name)


def _sweep_run(scale):
    import run_guidance_campaign as C

    from gnc.control.metrics import tracking_metrics
    from sim.run import run_configured

    q = [1.0 * scale, 12.0 * scale, 2.0 * scale, 0.0]
    ov = ["+experiment=_project4_common", "gnc/control=lqr", f"gnc.control.Q_diag=[{','.join(map(str, q))}]",
          "seed=0"]
    _, r = run_configured(C._compose(ov), record_telemetry=False)
    mt = tracking_metrics(r, 0.14, 0.35)
    return scale, {k: mt[k] for k in ("point_rms_deg", "point_max_deg", "point_max_post_deg",
                                      "settle_s", "overshoot_deg", "sat_fraction",
                                      "effort_J_u", "gimbal_max_deg")}


def fig_weights(sweep):
    from gnc.control.lqr import lqr_gain

    s = sorted(sweep.items(), key=lambda kv: float(kv[0]))
    scales = [float(k) for k, _ in s]
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 2.6))
    wn = []
    for sc in scales:
        K, _, _ = lqr_gain([1.0 * sc, 12.0 * sc, 2.0 * sc, 0.0], 1.0, 0.06)
        # equivalent attitude natural frequency: for the double integrator K_e = wn^2
        wn.append(float(np.sqrt(K[1])))
    ax[0].plot(scales, [v["point_rms_deg"] for _, v in s], "o-", color="#00b894", label="RMS error")
    ax[0].plot(scales, [v.get("point_max_post_deg", np.nan) for _, v in s], "s--",
               color="#257de0", label="max error after 5 s")
    ax[0].set(xscale="log", title="Tracking vs state weight", xlabel="Q scale (R = 1)",
              ylabel="Pointing error [deg]")
    ax2 = ax[0].twinx()
    ax2.plot(scales, wn, "^:", color="#8a8f98", label="loop wn")
    ax2.set_ylabel(r"$\sqrt{K_e}$ [rad/s]", color="#8a8f98")
    ax[0].legend(frameon=False, fontsize=7, loc="upper center")
    ax[1].plot(scales, [100 * v["sat_fraction"] for _, v in s], "o-", color="#c0392b",
               label="saturation [%]")
    ax[1].plot(scales, [v["gimbal_max_deg"] for _, v in s], "s--", color="#6a4ce2",
               label="max gimbal [deg]")
    ax[1].set(xscale="log", title="Actuator usage vs state weight", xlabel="Q scale (R = 1)")
    ax[1].legend(frameon=False, fontsize=7)
    for a in ax:
        _style(a)
    _save(fig, "control_weights")


def table(summary):
    def m(ctrl, case, key, f=1.0, nd=2):
        e = summary.get(f"{ctrl}/{case}", {}).get(key)
        return "--" if e is None else f"{f * e['mean']:.{nd}f}"

    rows = [
        ("Nominal RMS pointing error [deg]", "nominal", "point_rms_deg", 1.0, 2),
        ("Maximum pointing error [deg]", "nominal", "point_max_deg", 1.0, 2),
        ("Maximum error after first 5 s [deg]", "nominal", "point_max_post_deg", 1.0, 2),
        ("Settling time, ignition step [s]", "nominal", "settle_s", 1.0, 2),
        ("Overshoot after settling [deg]", "nominal", "overshoot_deg", 1.0, 2),
        ("Nominal RMS thrust-direction error [deg]", "nominal", "thrust_rms_deg", 1.0, 2),
        ("Maximum gimbal deflection [deg]", "nominal", "gimbal_max_deg", 1.0, 2),
        ("Saturation time fraction [\\%]", "nominal", "sat_fraction", 100.0, 1),
        ("Control effort $J_u$ [rad$^2$s]", "nominal", "effort_J_u", 1.0, 4),
        ("RMS error, gimbal rate 5 deg/s [deg]", "rate_limited", "point_rms_deg", 1.0, 2),
        (r"Saturation, gimbal rate 5 deg/s [\%]", "rate_limited", "sat_fraction", 100.0, 1),
        ("RMS error, deflection 2 deg [deg]", "deflection_limited", "point_rms_deg", 1.0, 2),
        ("RMS error, faster reference [deg]", "fast_reference", "point_rms_deg", 1.0, 2),
        ("RMS error, 1.5 deg yaw misalignment [deg]", "tvc_bias", "point_rms_deg", 1.0, 2),
        ("RMS error, inertia model $-$30\\,\\% [deg]", "inertia_error", "point_rms_deg", 1.0, 2),
        ("Landing miss, nominal [m]", "nominal", "miss_m", 1.0, 1),
        ("Touchdown speed, nominal [m/s]", "nominal", "touchdown_speed_mps", 1.0, 2),
    ]
    lines = [r"\begin{tabular}{lccc}", r"\toprule",
             r"Metric (mean of 5 seeds) & PD baseline & PD + shaping & LQR (selected) \\", r"\midrule"]
    for label, case, key, f, nd in rows:
        lines.append(f"{label} & {m('pd', case, key, f, nd)} & {m('pd_ff', case, key, f, nd)} & "
                     f"{m('lqr', case, key, f, nd)} " + r"\\")
    lines += [r"\bottomrule", r"\end{tabular}"]
    (OUT / "control_table.tex").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--campaign", type=Path, default=ROOT / "results" / "control_campaign" / "latest")
    ap.add_argument("--sweep", action="store_true", help="(re)run the LQR Q/R weighting sweep")
    args = ap.parse_args()
    camp = args.campaign
    summary = json.loads((camp / "summary.json").read_text(encoding="utf-8"))
    sweep_file = camp / "weight_sweep.json"
    if args.sweep or not sweep_file.exists():
        with mp.get_context("spawn").Pool(len(SWEEP)) as pool:
            sweep = {str(k): v for k, v in pool.map(_sweep_run, SWEEP)}
        sweep_file.write_text(json.dumps(sweep, indent=2), encoding="utf-8")
    sweep = json.loads(sweep_file.read_text(encoding="utf-8"))
    fig_reference(camp)
    fig_error(camp)
    fig_actuator(camp)
    _case_fig(camp, ["rate_limited", "deflection_limited", "fast_reference"], "control_limits", summary)
    _case_fig(camp, ["tvc_bias", "inertia_error"], "control_uncertainty", summary)
    fig_weights(sweep)
    table(summary)
    (OUT / "control_metrics.json").write_text(
        json.dumps({"summary": summary, "weight_sweep": sweep}, indent=2), encoding="utf-8")
    print("written: control_{reference,error,actuator,limits,uncertainty,weights}, control_table.tex")


if __name__ == "__main__":
    main()
