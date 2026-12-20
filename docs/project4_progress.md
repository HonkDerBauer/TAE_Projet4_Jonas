# Project 4 (control) — progress note

Status: 2026-12-09, paused mid-work. Brief: `materials/RSLV_GNC_Project4.pdf` (individual project;
4–5 page report, reproducible code, ~5 figures, one comparison table, 5 discussion questions).

## Decisions taken (with the user)
- Plan: baseline PD → **PD + command shaping** (classical improvement) → **LQR** (selected controller),
  in the existing 6-DOF simulator, landing burn.
- Scenario raised from the P3 300 m pad case to **`scenario=p4_landing`**: 1.5 km, 100 m/s down,
  300 m up-range with 30 m/s along-track, 32 t, starts upright (real attitude manoeuvres, ~30 s burn).
- Endgame: **option 2** — make the guidance reference trackable (not just cut the metric window).
- Reference generator: SCvx was tried and rejected (piecewise-constant ZOH directions, committed plan
  drifts, terminal law breaks); **ZEM/ZEV stays** the reference.

## Done (all uncommitted, local repo has no remote)
- `src/gnc/stack.py`: per-control-tick `control_log` (q_ref, w_ref, q_hat, w_hat, tau, thrust, gimbal);
  `src/sim/loop.py` attaches it as `result.aux["control_log"]`.
- `src/gnc/control/metrics.py`: pointing / thrust-direction error, RMS, max, max after 5 s, settling,
  overshoot, gimbal max/rate, saturation fraction (plant-grid), J_u.
- `src/gnc/control/common.py`: `pointing_rotvec` (true angle; baseline PD uses sin(θ/2) → half
  stiffness), `InertiaSchedule` (dual-tank inertia vs mass, `model_scale` knob), `ReferenceShaper`
  (rate/accel-limited prefilter; `step_axis` for raw directions).
- `src/gnc/control/pd_ff.py` + `configs/gnc/control/pd_ff.yaml`: PD + shaping/feed-forward + schedule.
- `src/gnc/control/lqr.py` + `configs/gnc/control/lqr.yaml`: 4-state per-axis LQR [∫e, e, ė, actuator]
  with τ_a = 0.06 s, Q = diag(1,12,2,0), R = 1, inertia-normalized, authority clip + conditional-
  integration anti-windup, same shaper.
- `inertia_model_scale` knob in pd/pd_ff/lqr configs (default 1).
- Guidance integration options (defaults = P3 behaviour):
  - ZEM/ZEV and convex: `*_ref_slew_rate_dps`, `*_ref_slew_accel_dps2` (thrust-direction slew limit),
    `*_terminal_lateral_tau_s`, `*_terminal_lateral_tilt_deg`,
    `*_terminal_lateral_cap_from_min_thrust`, `*_terminal_stop_alt_m`.
  - `src/gnc/guidance/terminal.py`: matching TerminalDescent options.
- `configs/scenario/p4_landing.yaml`, `configs/experiment/_project4_common.yaml` (ESKF, realistic
  actuators, ZEM/ZEV, slew 5°/s & 3°/s², vnull/terminal τ 3 s, 4° cap, cap-from-min-thrust,
  touchdown sink 1.5 m/s).
- `scripts/run_control_campaign.py` (3 controllers × 6 cases × 5 seeds, ~3 min) →
  `results/control_campaign/latest/{runs.csv,summary.json,series/,weight_sweep.json}`.
- `report_assets/generate_control.py --sweep` → `control_{reference,error,actuator,limits,
  uncertainty,weights}.png/pdf`, `control_table.tex`, `control_metrics.json`.
- Tests: `tests/gnc/test_control_p4.py` (7 pass); `test_zemzev.py`, `test_terminal.py` pass. Ruff clean.

## Key results (5 seeds, mean)
| | PD | PD+shaping | LQR |
|---|---|---|---|
| Nominal RMS pointing | 4.03° | 1.91° | **1.71°** |
| Max error after 5 s | 9.11° | 2.35° | **2.25°** |
| Thrust-direction RMS | 4.56° | 2.78° | **2.36°** |
| Gimbal rate 5°/s | 4.07° (sat 4 %) | 1.99° (11 %) | 1.81° (24 %) |
| Deflection 2° | 4.40° (3 crashes) | **2.70°** | 3.51° (conservative authority clip) |
| Faster reference | 4.11° | 1.93° | **1.73°** |
| 1.5° yaw misalignment | 4.35° (1 crash) | 2.14° | **1.73°** (integral rejects) |
| Inertia model −30 % | 4.47° (5/5 crash) | 2.15° | **1.78°** |
| Landing miss / speed | 6.2 m / 3.95 | 3.4 m / 2.20 | 2.8 m / 2.28 (all "hard") |
Q/R sweep: RMS 2.48° (Q×0.01) → 1.76° (Q×1), then plateau; saturation 0.3 → 3.8 %.

Root-cause findings for the report: baseline lag = no reference rate (w_ref = 0) + half-angle error;
endgame divergence = untrackable guidance steps + no bandwidth separation; landings hard because of
thrust-MAGNITUDE (throttle lag, deep-throttle floor ≈ weight), not attitude control; max error 7.8°
is the ignition step (reference jumps 8° while upright).

## Update 2026-12-17 — essentially complete
- Weights figure fixed (`sqrt(K_e)` instead of a mis-picked pole; "max error after 5 s" instead of the
  ignition-step max); sweep extended to Q x {0.01 ... 16}: knee at Q x 1.
- LQR no longer clips its command at the gimbal-only authority (`clip_command: false`): the blended
  allocation adds fin/RCS authority. 2 deg deflection case 3.51 -> 2.23 deg RMS; LQR now best in every
  case. Final numbers are in `report_assets/control_table.tex`.
- Report written: `project4_report.tex` (compact, ~5 pages: modeling, design, integration, tests,
  table, 6 figures, 5 discussion answers, reused/new code, commands). NOT compiled here (no LaTeX).
- Guides: section 11.15 in `docs/3_project_guide_{en,ko}.md`; `docs/TODO.md` has a Project 4 block.
- Full suite: 516 passed, 5 pre-existing failures (P2 last-digit rounding).

- Proof-read (2026-12-17): fixed 6 corrupted `\num{}` macros (written as backslash + line break);
  static check clean (braces, environments, refs, all 6 figure PDFs present). Limits figure set to
  0.68 textwidth; estimate ~5 pages (~2,350 words + table + 6 figures), unverified until compiled.

## Still open
1. Compile `project4_report.tex` (e.g. Overleaf/MiKTeX) and proof-read; check page count (4-5).
   If over 5 pages: shrink `control_actuator`/`control_weights` to ~0.85 textwidth first.
2. Optional stretch: 12 km whole-flight landing-burn comparison (truth nav).
3. Landings stay "hard" (2.2-2.3 m/s): thrust-magnitude / throttle-lag limited (documented).
4. Nothing committed; commit locally only when the user asks (no GitHub remote).
