"""Project 4 control campaign: baseline PD vs PD + command shaping vs LQR on the landing burn.

All runs use ``+experiment=_project4_common`` (1.5 km slanted landing burn, ESKF navigation,
realistic actuators, ZEM/ZEV reference with the guidance-control integration settings). Cases
follow the brief's three required tests:

    Test 1  nominal              nominal conditions
    Test 2  rate_limited         gimbal rate limit 20 -> 5 deg/s (plant only)
            deflection_limited   gimbal deflection limit 8 -> 2 deg (known to allocation/LQR)
            fast_reference       guidance slew limit 5 -> 15 deg/s, 3 -> 12 deg/s^2
    Test 3  tvc_bias             1.5 deg yaw thrust misalignment (constant out-of-plane torque)
            inertia_error        controllers assume 30 % less inertia than the plant has

Each case is flown with several navigation-noise seeds. Writes into ``--out``:

    runs.csv        one row per run: tracking metrics + landing KPIs
    summary.json    mean/std per (controller, case)
    series/<controller>__<case>__s<seed>.npz   tracking time series (seed 0 only)
    manifest.json   overrides, seeds, settings

    python scripts/run_control_campaign.py --out results/control_campaign/latest
    python scripts/run_control_campaign.py --quick          # 2 seeds
"""

from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src"))

BASE = ["+experiment=_project4_common"]
CONTROLLERS = {
    "pd": ["gnc/control=pd"],
    "pd_ff": ["gnc/control=pd_ff"],
    "lqr": ["gnc/control=lqr"],
}
CASES = {
    "nominal": ("Test 1", []),
    "rate_limited": ("Test 2", ["plant.vehicle.actuator.tvc_rate_max_rad_s=0.0873"]),
    "deflection_limited": ("Test 2", ["plant.vehicle.actuator.tvc_deflection_max_rad=0.0349"]),
    "fast_reference": (
        "Test 2",
        [
            "gnc.guidance.zemzev_ref_slew_rate_dps=15.0",
            "gnc.guidance.zemzev_ref_slew_accel_dps2=12.0",
        ],
    ),
    "tvc_bias": ("Test 3", ["fault=tvc_bias", "fault.tvc_bias=[0.0,0.026]"]),
    "inertia_error": ("Test 3", ["gnc.control.inertia_model_scale=0.7"]),
}
TVC_MAX = {"deflection_limited": 0.0349}
TVC_RATE = {"rate_limited": 0.0873}


def _run(job):
    import run_guidance_campaign as C

    from gnc.control.metrics import tracking_metrics, tracking_series
    from sim.run import run_configured

    ctrl, case, seed, out = job
    ov = BASE + CONTROLLERS[ctrl] + CASES[case][1] + [f"seed={seed}"]
    started = time.perf_counter()
    row = {"controller": ctrl, "case": case, "test": CASES[case][0], "seed": seed}
    try:
        _, r = run_configured(C._compose(ov), record_telemetry=False)
        mt = tracking_metrics(r, TVC_MAX.get(case, 0.14), TVC_RATE.get(case, 0.35))
        contact = r.landing_class is not None
        log = r.aux.get("control_log") or []
        row.update(mt)
        row.update(
            landing_class=r.landing_class,
            miss_m=float(r.landing_position_error) if contact else None,
            touchdown_speed_mps=float(r.landing_speed) if contact else None,
            touchdown_vz_mps=float(r.landing_speed_vertical) if contact else None,
            touchdown_vh_mps=float(r.landing_speed_horizontal) if contact else None,
            propellant_left_kg=float(r.fuel_margin),
            ctrl_ms_median=float(np.median([e["ctrl_ms"] for e in log])) if log else None,
            wall_s=time.perf_counter() - started,
            error="",
        )
        if seed == 0:
            s = tracking_series(r)
            np.savez(
                Path(out) / "series" / f"{ctrl}__{case}__s{seed}.npz",
                **{k: np.asarray(v) for k, v in s.items()},
                t_plant=np.asarray(r.t), r_ned=np.asarray(r.r_ned), v_ned=np.asarray(r.v_ned),
                tvc=np.asarray(r.tvc)[:, 0, :],
            )
    except Exception as exc:  # keep the campaign going; record the failure
        row.update(error=f"{type(exc).__name__}: {exc}", wall_s=time.perf_counter() - started)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--controllers", nargs="+", default=list(CONTROLLERS), choices=list(CONTROLLERS)
    )
    ap.add_argument("--cases", nargs="+", default=list(CASES), choices=list(CASES))
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--quick", action="store_true", help="2 seeds")
    ap.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 2) - 1)))
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "control_campaign" / "latest")
    args = ap.parse_args()
    n_seeds = 2 if args.quick else args.seeds
    out = args.out
    (out / "series").mkdir(parents=True, exist_ok=True)
    jobs = [
        (c, k, s, str(out))
        for k in args.cases
        for c in args.controllers
        for s in range(n_seeds)
    ]
    print(f"{len(jobs)} runs on {args.workers} workers", flush=True)
    started = time.perf_counter()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        rows = []
        for i, row in enumerate(pool.imap_unordered(_run, jobs), 1):
            rows.append(row)
            tag = row["error"] or (
                f"pt RMS {row['point_rms_deg']:.2f} deg, {row['landing_class']}"
            )
            print(f"[{i}/{len(jobs)}] {row['controller']} {row['case']} s{row['seed']}: {tag}",
                  flush=True)
    keys = sorted({k for r in rows for k in r})
    with open(out / "runs.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(sorted(rows, key=lambda r: (r["case"], r["controller"], r["seed"])))
    summary = {}
    metrics = ["point_rms_deg", "point_max_deg", "point_max_post_deg", "settle_s",
               "overshoot_deg", "thrust_rms_deg", "thrust_max_deg",
               "gimbal_max_deg", "gimbal_rate_max_dps", "sat_fraction", "effort_J_u",
               "miss_m", "touchdown_speed_mps", "propellant_left_kg", "ctrl_ms_median"]
    for case in args.cases:
        for ctrl in args.controllers:
            mine = [r for r in rows if r["case"] == case and r["controller"] == ctrl]
            rs = [r for r in mine if not r["error"]]
            entry = {"n": len(rs), "failed": sum(
                1 for r in rows if r["case"] == case and r["controller"] == ctrl and r["error"])}
            for m in metrics:
                vals = [r[m] for r in rs if r.get(m) is not None]
                if vals:
                    entry[m] = {"mean": float(np.mean(vals)), "std": float(np.std(vals))}
            entry["classes"] = {c: sum(1 for r in rs if r["landing_class"] == c)
                                for c in ("soft", "hard", "crash")}
            summary[f"{ctrl}/{case}"] = entry
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    (out / "manifest.json").write_text(json.dumps({
        "base": BASE, "controllers": CONTROLLERS, "cases": CASES, "seeds": n_seeds,
        "wall_s": time.perf_counter() - started,
    }, indent=2), encoding="utf-8")
    print(f"done in {time.perf_counter() - started:.0f} s -> {out}")


if __name__ == "__main__":
    main()
