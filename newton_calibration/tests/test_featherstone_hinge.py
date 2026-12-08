# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""Optional Newton integration test for the hinge's Warp adjoint."""

import unittest
from importlib.util import find_spec

import numpy as np

from newton_calibration import TrialBatch
from newton_calibration.tests.unittest_utils import TempPathTestCase


@unittest.skipUnless(find_spec("newton") and find_spec("warp"), "requires the newton extra")
class TestFeatherstoneHinge(TempPathTestCase):
    def test_warp_jacobian_matches_centered_scored_features(self):
        """Compare every Warp residual derivative with centered, batched Featherstone rollouts."""
        import warp as wp

        from examples.featherstone_hinge.__main__ import build_tuning  # noqa: PLC0415
        from examples.featherstone_hinge.model import WarpHingeLM  # noqa: PLC0415

        with wp.ScopedDevice("cpu"):
            lm = WarpHingeLM()
            tuning = build_tuning(self.tmp_path, lm)
            self.addCleanup(tuning.rollout.close)
            tuning.prepare()
            lm.initialize(tuning.parameters)
            train = tuning.evidence.train_data
            base = tuning.evaluate_batch(lm.ask(1), train, "train")
            lm.tell(base)
            x = base.search_values[0]
            h = 1.0e-3
            delta = h * np.eye(len(x))
            probes = TrialBatch(("k+", "d+", "k-", "d-"), np.vstack([x + delta, x - delta]))
            scores = tuning.evaluate_batch(probes, train, "analysis")
            self.assertTrue(scores.valid_mask.all())
            fd = (scores.features[:2] - scores.features[2:]).T / (2 * h)
            relative_error = np.linalg.norm(lm.jacobian - fd, axis=0) / np.linalg.norm(fd, axis=0)
            np.testing.assert_array_less(relative_error, 1.0e-3)
