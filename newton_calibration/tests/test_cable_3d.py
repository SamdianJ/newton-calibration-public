# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""3D static cable case: geometry, evidence, shared-model rollout and readback (CPU)."""

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from examples.cable_3d.evidence import experiments, load_records
from examples.cable_3d.geometry import chain, clamp_rotation, equal_chords, rest_strains
from examples.cable_3d.validation import ShapeValidator
from newton_calibration import Template

HAS_NEWTON = importlib.util.find_spec("newton") is not None and importlib.util.find_spec("warp") is not None
if HAS_NEWTON:
    from examples.cable_3d.rod import KNOTS, CableModel, StaticCableAsset, knot_names
    from examples.cable_3d.run import BASE_NUMERIC, FIXED


def _record(length, roll, repeat, pts_mm):
    return {
        "card": "EXP-01",
        "condition": f"{length:.2f}m_roll{roll}",
        "repeat": repeat,
        "free_length_m": length,
        "roll_deg": roll,
        "file": "synthetic",
        "pre": {"shape_mm": pts_mm},
    }


class Geometry(unittest.TestCase):
    def test_constant_curvature_is_a_circular_arc(self):
        k, length, n = 5.0, 0.3, 300
        clamp = clamp_rotation([-1.0, 0.0, 0.0], 0.0)
        strains = rest_strains(length, n, [0.0, 1.0], [k, k], [0.0, 0.0])
        _, nodes = chain(clamp, strains, length / n)
        # first joint carries half a segment: the arc starts h/2 after the clamp face
        h = length / n
        phi = k * (np.arange(n + 1) * h - h / 2).clip(min=0)
        dist = np.linalg.norm(nodes - nodes[-1], axis=1)
        chord = 2 / k * np.abs(np.sin((phi[-1] - phi) / 2))
        self.assertLess(np.abs(dist[1:] - chord[1:]).max(), 2e-4)
        self.assertLess(abs(np.linalg.norm(np.diff(nodes, axis=0), axis=1).sum() - length), 1e-12)

    def test_varying_rest_curvature_converges_at_second_order(self):
        # rest curvature varying linearly along the cable: the discrete rest shape must converge at
        # second order in the segment length (sampling the curvature away from the joint gives first order)
        length, knots = 0.5, [0.0, 0.5]
        clamp = clamp_rotation([-1.0, 0.0, 0.0], 30.0)
        nodes = {}
        for n in (25, 50, 100):
            strains = rest_strains(length, n, knots, [2.0, 12.0], [1.0, -3.0])
            nodes[n] = chain(clamp, strains, length / n)[1]
        coarse = np.abs(nodes[25] - nodes[50][::2]).max()
        fine = np.abs(nodes[50] - nodes[100][::2]).max()
        self.assertGreater(coarse / fine, 3.5)

    def test_roll_turns_the_bending_plane(self):
        tips = []
        for roll in (0.0, 90.0):
            clamp = clamp_rotation([-1.0, 0.0, 0.0], roll)
            _, nodes = chain(clamp, rest_strains(0.1, 50, [0.0, 1.0], [3.0, 3.0], [0.0, 0.0]), 0.002)
            tips.append(nodes[-1][1:])
        a, b = tips
        self.assertAlmostEqual(float(np.dot(a, b)), 0.0, places=8)
        self.assertAlmostEqual(np.linalg.norm(a), np.linalg.norm(b), places=10)

    def test_degenerate_clamp_direction_raises(self):
        with self.assertRaises(ValueError):
            clamp_rotation([0.0, 1.0, 0.0], 0.0)

    def test_equal_chords(self):
        s = np.linspace(0, 1, 50)
        pts, _ = equal_chords(np.c_[s, np.sin(3 * s), 0 * s], 20)
        chords = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.assertLess(np.ptp(chords), 1e-9 * chords.mean())


class EvidenceTests(unittest.TestCase):
    def test_experiments_from_records(self):
        recs = [
            _record(0.3, 0, "take1", [[0, 0, 0], [-30, -1, 0], [-60, -3, 0]]),
            _record(0.3, 90, "take1", [[0, 0, 0], [-30, 0, -1], [-60, 0, -3]]),
        ]
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "data.json"
            path.write_text(json.dumps({"records": [*recs, dict(recs[0], exclude=True, repeat="dup")]}))
            _, kept = load_records(path, card="EXP-01", lengths=(0.3,))
        self.assertEqual(len(kept), 2)
        exps, settings = experiments(kept, split="development")
        self.assertEqual({e.group for e in exps}, {e.id for e in exps})
        e = exps[0]
        np.testing.assert_allclose(e.reference, [[-0.030, -0.001, 0.0, -0.060, -0.003, 0.0]])
        s = settings[e.id]
        self.assertEqual((s["split"], s["condition"], s["length_key"]), ("development", "030_0", "030"))
        self.assertAlmostEqual(s["band_arcs_m"][-1], np.hypot(0.030, 0.001) + np.hypot(0.030, 0.002), delta=1e-9)


@unittest.skipUnless(HAS_NEWTON, "Newton not installed")
class NewtonCable(unittest.TestCase):
    def setUp(self):
        self.params = dict(FIXED, bending_rigidity=3e-3, twist_ratio=0.63, roll_080_0=0.0, d0_080=0.0)
        for i, name in enumerate(knot_names("k1")):
            self.params[name] = 4.0
            self.params[knot_names("k2")[i]] = 0.0
        self.assertEqual(len(KNOTS), len(knot_names("k1")))
        bands = [[0, 0, 0], [-0.03, 0, 0], [-0.06, 0, 0]]
        base = {
            "seed": 0,
            "split": "development",
            "free_length_m": 0.08,
            "length_key": "080",
            "roll_deg": 0,
            "condition": "080_0",
            "band_arcs_m": [0.0, 0.03, 0.06],
            "initial_bands_m": bands,
        }
        self.settings = {"a": dict(base), "b": dict(base, seed=1, band_arcs_m=[0.0, 0.02, 0.05])}
        numeric = dict(
            BASE_NUMERIC, device="cpu", settle_time_s=0.3, block_steps=40, graph_steps=20, drift_tolerance_m=1.0
        )
        self.template = Template(
            numeric_settings=numeric,
            discretization={"segment_length_m": 0.01},
            fixed_parameters={},
            experiment_settings=self.settings,
        ).freeze()

    def test_rest_shape_without_gravity_and_readback(self):
        p = dict(self.params, gravity=0.0)
        numeric = dict(self.template.numeric_settings, settle_time_s=1.0)
        template = Template(
            numeric_settings=numeric,
            discretization={"segment_length_m": 0.01},
            fixed_parameters={},
            experiment_settings=self.settings,
        ).freeze()
        # starts from a straight guess; the rest shape deflects ~13 mm at the tip
        model = CableModel(template, [(self.settings["a"], p)])
        applied = model.applied[0]
        for key in ("bending_rigidity", "twist_ratio", "linear_density", "radius", "gravity"):
            self.assertAlmostEqual(applied[key], p[key], delta=2e-5 * max(1.0, abs(p[key])))
        rest = model.rods[0]["nodes"]
        nodes = model.solve(deadline=None)[0]
        self.assertLess(np.abs(nodes - rest).max(), 2e-5)

    def test_conditions_share_one_model(self):
        asset = StaticCableAsset(self.params)
        env_a = asset.create_batch_environment(self.template, [self.params], self.settings["a"])
        env_b = asset.create_batch_environment(self.template, [self.params], self.settings["b"])
        self.assertIs(env_a.model, env_b.model)
        tr_a = env_a.run(np.array([0.0]), seed=0, deadline=None)[0]
        tr_b = env_b.run(np.array([0.0]), seed=1, deadline=None)[0]
        self.assertEqual(tr_a.values.shape, (1, 6))
        # same simulated cable: observed at different arcs, consistent first band
        np.testing.assert_allclose(tr_a.positions[0, 0], tr_b.positions[0, 0], atol=1e-12)


class ValidatorTests(unittest.TestCase):
    def test_validator_requires_positive_limits(self):
        with self.assertRaises(ValueError):
            ShapeValidator({"take_point_rms_m": 0.01})
        v = ShapeValidator({"take_point_rms_m": 0.017, "take_max_point_error_m": 0.032})
        self.assertAlmostEqual(v.max_error, 32.0)


if __name__ == "__main__":
    unittest.main()
