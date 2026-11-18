<!--
SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
SPDX-License-Identifier: CC-BY-4.0
-->

# 3D cable, stage S2: static shapes — specification and decision record

## Scope

Fit equivalent parameters of a clamped 3D Newton `SolverVBD` rod (10 mm segments, float32) to
static cantilever shapes of one network cable: relaxed bending rigidity, twist ratio, a
rest-curvature field and per-condition clamp roll corrections. The result is model-specific; it is
not a transferable material constant. Viscoelastic stages (release dynamics, creep) are outside this
case: the pinned Newton has no multi-branch Maxwell rod.

## Facts and assumptions

| Item | Value and source | Consequence |
|---|---|---|
| Cable | 1.405 m, Ø 5.40 mm, 41.82 g (measured) | Linear density 0.02977 kg/m, radius 2.7 mm, fixed |
| Clamp | Horizontal, fixed stand; free span toward −X of the motion-capture frame (experiment card; roll averages of short cantilevers within 0.5° of horizontal) | Clamp pitch and azimuth fixed |
| Roll | Card convention: positive roll is clockwise looking from the tip toward the clamp; the clamp may not hold roll exactly | One roll correction per (length, roll) condition; one fixed to 0 because a common shift equals a change of curvature direction |
| Free end | Always the same tip; arc measured from the tip (card) | Rest curvature is a function of distance from the tip |
| First tracked band | Its distance from the clamp face is unknown | Fitted per length, bounded by free length minus tracked arc |
| Gravity | −Y of the motion-capture frame, 9.81 m/s² | Mocap vertical not independently checked |
| History | Pre-lift windows are not fully settled after previous takes; creep tails last seconds | Shapes carry a history spread of up to ~10 mm at 0.50 m |

## Evidence

- Development: card EXP-01 pre-lift shapes at 0.30 m and 0.50 m, four rolls, three repeats each
  (24 takes). One experiment and acquisition group per take (re-clamped between repeats).
- Observation: tape-band positions relative to the first tracked band, metres, 3 channels per band.
- Scale: 1 mm per coordinate, the measured marker-to-centreline scatter (0.4–1.2 mm). Repeat
  spread underestimates it because the scatter repeats between takes.
- Holdout: card EXP-01 at 0.40 m, sealed by the card for final validation. The Tuning does not
  receive it. The 0.40 m roll 0 take 1 slot is a naming conflict (bytes identical to a 0.50 m
  take) and is excluded; that recording is not in the delivery.
- Processing (chain extraction, ghost-marker rejection, quiet windows) happens outside this
  repository; the factory takes the processed JSON path.

## Model

- Rest strain of joint i: rotation vector k(σ)·lᵢ in the parent frame, k = (k1, k2, 0) linear between
  knots at σ = 0, 0.1, …, 0.5 m from the tip; lᵢ = h/2 for the clamp joint, h otherwise; zero rest twist.
- SolverVBD caches rest bend/twist from the construction pose; the adapter checks that cache against
  the requested rest shape for every cable before use.
- Joint stiffness: bend EI/h, twist GJ/h (doubled at the clamp joint), stretch/shear 1e5 N/m.
- Static equilibrium: initial guess from the measured shape, then relaxation with bend/twist
  damping 2e-4 N m² s/rad and kinetic damping (velocities zeroed every block). A drift check
  (≤ 0.1 mm over the last 0.1 s) rejects unsettled cables.
- All candidates and conditions of one data split share one Newton model (cables do not interact).

## Parameters

Baseline: exploratory fit of an independent float64 reference rod to the same development data.

| Name | Unit | Bounds | Transform |
|---|---|---|---|
| bending_rigidity | N m² | 1e-3 … 1e-2 | log |
| twist_ratio (GJ/EI) | 1 | 0.1 … 3 | log |
| k1_0 … k1_5, k2_0 … k2_5 | 1/m | baseline ± 4 | linear |
| roll_030_{90,180,270}, roll_050_{0,90,180,270} | deg | ± 25 | linear |
| d0_030, d0_050 | m | 0 … free length − tracked arc | linear |

Fixed: linear density, radius, gravity, stretch stiffness, roll_reference_deg = −41.7 (curvature
direction convention from the short cantilevers), roll_030_0 = 0.

## Numerics and qualification

Current settings: dt 0.25 ms, 80 iterations, kinetic-damping blocks of 1000 steps (250 ms), CUDA graphs of
50 steps, settle 9 s, drift gate 0.5 mm over the last block. Setup checks: settling 6 s vs 12 s changed
the equilibrium by ≤ 0.16 mm (0.30 m) and ≤ 0.69 mm (0.50 m).
Against the reference rod at its optimum: 0.25–1.5 mm RMS at 0.30 m; 1.1–3.2 mm at 0.50 m roll 0/270;
a converged 3.3–3.9 mm (max 6 mm) at 0.50 m roll 90/180, attributed to the different bend–twist strain
measures of the two models (DER curvature with transported twist vs rotation vector). Doubling the
iterations changes them by ≤ 0.3 mm; settling time matters. Large steps (≥ 10 ms) lose bending
stiffness and are not usable. Refinements in the Template: dt/2, iterations × 2, segment/2;
tolerance 0.5 mm per coordinate.

## Evaluation and acceptance

- Loss: squared error of normalized band coordinates, equal weight per take.
- Thresholds (approved before any holdout result; never loosened): per take point RMS ≤ 17 mm and
  maximum point error ≤ 32 mm; per condition mean-shape point RMS ≤ 11 mm. Basis: the worst
  development values of the reference-rod fit, rounded up.
- Training gate in the lifecycle uses the per-take limits.
- External holdout validation (`validate_holdout.py`): material and rest-shape parameters frozen;
  clamp distance by the tip-band rule; only the four per-condition roll corrections fitted; then the
  thresholds above.
- With no holdout in the Tuning, the lifecycle reports `unvalidated`; the CLI additionally requires
  the training retest and every numerical retest to pass.

## Budget

CMA-ES population 16, initial sigma 0.1 (normalized), seed 42; up to 60 generations or 5 h.
One generation is one shared Newton solve of 8 conditions × 16 candidates (~2.2 min on one
RTX 5880 Ada at 9 s settling).

## Open items

- The lifecycle's sensitivity anchors put all parameters at 25 % / 75 % of their bounds; an unsettled
  probe stops the run.
- Clamp azimuth and mocap vertical are assumed, not measured.
- Static EI here is the relaxed (long-time) stiffness of a viscoelastic cable; it does not predict
  release frequency or creep.
