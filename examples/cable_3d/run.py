# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""Stage S2: static 3D cable calibration from roll-scan cantilever shapes (factory and CLI).

Construction only, unless --run is given:

    python -m examples.cable_3d.run --dataset DEV.json --baseline BASELINE.json \
        --thresholds THRESHOLDS.json --device cuda:0 [--run]

DEV is a processed dataset JSON with the development takes (0.30/0.50 m). BASELINE holds initial
parameter values, clamp-distance limits and their source. THRESHOLDS holds the approved limits;
there are no defaults. Validation is external (``validate_holdout.py``): the Tuning receives no
holdout data and finishes as ``unvalidated`` when its training-side checks pass.
"""

import argparse
import json
import math
from pathlib import Path

from newton_calibration import (
    CMAES,
    Decision,
    Evaluator,
    Evidence,
    Parameter,
    Parameters,
    Play,
    Rollout,
    Template,
    Tuning,
)

from .evidence import SCALE_M, condition_key, experiments, load_records
from .rod import KNOTS, StaticCableAsset, knot_names
from .validation import ShapeValidator

DEV_LENGTHS = (0.30, 0.50)
ROLLS = (0, 90, 180, 270)

FIXED = {
    "linear_density": 0.04182 / 1.405,  # kg/m, measured 41.82 g over 1.405 m
    "radius": 0.0027,  # m, measured diameter 5.40 mm
    "gravity": 9.81,  # m/s^2
    "stretch_stiffness": 1.0e5,  # N/m per joint; axial strain under self-weight ~1e-6
    "roll_reference_deg": -41.7,  # deg, near-tip curvature direction from EXP-03B (fixed convention)
}

BASE_NUMERIC = {
    "device": "cuda:0",
    "dtype": "float32",
    "dt": 0.00025,
    "iterations": 80,
    "block_steps": 1000,  # 250 ms; kinetic-damping interval and drift window
    "graph_steps": 50,  # steps per captured CUDA graph
    "settle_time_s": 9.0,
    "drift_tolerance_m": 5.0e-4,  # per block; 6 s vs 12 s settling differed by <= 0.69 mm
    "velocity_reset": True,
    "relaxation_damping": 2.0e-4,  # N m^2 s/rad (per joint: / h); numerical, statics only
    "avbd_gamma": 0.999,
    "attachment_linear_ke": 1.0e7,
    "attachment_angular_ke": 1.0e5,
}
DISCRETIZATION = {"segment_length_m": 0.010}


def parameter_space(baseline):
    """Free parameters around the baseline (values from the baseline file, bounds fixed here)."""
    b = baseline["parameters"]
    defs = [
        Parameter("bending_rigidity", (1.0e-3, 1.0e-2), b["bending_rigidity"], "N m^2", "log"),
        Parameter("twist_ratio", (0.1, 3.0), b["twist_ratio"], "1", "log"),
    ]
    for prefix in ("k1", "k2"):
        for name in knot_names(prefix):
            defs.append(Parameter(name, (b[name] - 4.0, b[name] + 4.0), b[name], "1/m"))
    for L in DEV_LENGTHS:
        for r in ROLLS:
            key = f"roll_{condition_key(L, r)}"
            if key == f"roll_{condition_key(DEV_LENGTHS[0], 0)}":
                continue  # common roll shift is degenerate with the curvature direction
            defs.append(Parameter(key, (-25.0, 25.0), min(25.0, max(-25.0, b[key])), "deg"))
    for L, hi in baseline["d0_upper_m"].items():
        defs.append(Parameter(f"d0_{L}", (0.0, float(hi)), min(float(hi), b[f"d0_{L}"]), "m"))
    return Parameters(defs)


def build_tuning(
    *,
    dataset,
    baseline,
    thresholds,
    workspace="workspace/cable-3d",
    device="cuda:0",
    batch_size=16,
    sigma=0.1,
    max_generations=60,
    max_seconds=5 * 3600.0,
):
    base = json.loads(Path(baseline).read_text())
    limits = json.loads(Path(thresholds).read_text())
    if limits.get("approved_by_user") is not True:
        raise ValueError("thresholds file must record approved_by_user: true")
    _, dev = load_records(dataset, card="EXP-01", lengths=DEV_LENGTHS)
    train, settings = experiments(dev, split="development")
    parameters = parameter_space(base)
    fixed = dict(FIXED, roll_030_0=0.0)
    evidence = Evidence(
        train, (), sources={"dataset": Path(dataset).name, "baseline_source": base.get("source", "unspecified")}
    )
    template = Template(
        numeric_settings=dict(BASE_NUMERIC, device=device),
        discretization=DISCRETIZATION,
        fixed_parameters=fixed,
        experiment_settings=settings,
        refinements=(
            {"numeric_settings": {"dt": BASE_NUMERIC["dt"] / 2}},
            {"numeric_settings": {"iterations": 2 * BASE_NUMERIC["iterations"]}},
            {"discretization": {"segment_length_m": DISCRETIZATION["segment_length_m"] / 2}},
        ),
        # 0.5 mm per coordinate, mapped into feature units of the smallest-weight channel
        precision_tolerance=0.5e-3 / SCALE_M * math.sqrt(1.0 / len(train) / max(e.reference.size for e in train)),
    )
    tuning = Tuning(
        evidence=evidence,
        asset=StaticCableAsset(parameters.as_dict(parameters.baseline), config={"knots_m": list(KNOTS)}),
        evaluator=Evaluator(loss="squared_error"),
        parameters=parameters,
        rollout=Rollout(capacity=1, worlds=batch_size, parameter_rtol=2e-5, parameter_atol=1e-9),
        optimizer=CMAES(batch_size=batch_size, sigma=sigma, seed=42),
        decision=Decision(
            max_trials=batch_size * max_generations,
            max_rollouts=10**7,
            max_generations=max_generations,
            max_seconds=max_seconds,
            target=1e-6,
        ),
        validator=ShapeValidator(limits),
        template=template,
        play=Play(),
        workspace=workspace,
    )
    return tuning


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for name in ("dataset", "baseline", "thresholds"):
        ap.add_argument(f"--{name}", required=True)
    ap.add_argument("--workspace", default="workspace/cable-3d")
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--run", action="store_true")
    args = ap.parse_args()
    tuning = build_tuning(
        dataset=args.dataset,
        baseline=args.baseline,
        thresholds=args.thresholds,
        workspace=args.workspace,
        device=args.device,
    )
    print(
        "constructed:",
        len(tuning.evidence.train_data),
        "training experiments,",
        tuning.parameters.dimension,
        "free parameters; validation is external",
    )
    if not args.run:
        return 0
    result = tuning.run()
    print(result.acceptance, result.termination_reason, result.run_directory)
    return 0 if training_side_passed(result) else 1


def training_side_passed(result):
    """True only if the deferred-validation run passed every training-side check.

    With no validation data the core lifecycle reports ``unvalidated`` before it looks at the
    numerical retest, so a failed retest would otherwise be indistinguishable from a pass."""
    if result.acceptance != "unvalidated":
        return False
    state = json.loads((Path(result.run_directory) / "run_state.json").read_text())
    report = state.get("validation_report") or {}
    checks = report.get("numerical_retest") or []
    retest = (state.get("analysis_reports") or {}).get("training_retest") or {}
    ok = bool(checks) and all(c["passed"] for c in checks) and retest.get("passed") is True
    if not ok:
        print("training-side checks failed: numerical retest", checks, "training retest passed:", retest.get("passed"))
    return ok


if __name__ == "__main__":
    raise SystemExit(main())
