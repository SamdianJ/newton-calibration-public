# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""Bounded Levenberg-Marquardt as an ask/tell Optimizer member for least-squares features.

The Evaluator's features are scaled residuals whose squared sum is the objective, so the problem is
min_x |f(x)|^2 over the unit search box. Each iteration uses two batches of ``dimension + 1``
candidates through the unchanged ``Tuning.run()`` loop:

1. Jacobian batch: the current point and one forward difference per search coordinate, or a
   backward difference where the forward probe would leave the parameter bounds.
2. Step batch: Marquardt steps (J^T J + lambda diag(J^T J)) d = -J^T f for a geometric grid of lambda.
   Each step is clipped to the search box and then shortened by bisection until it decodes inside
   the physical parameter bounds; the search box of an orthogonalized parameter space is wider than
   those bounds. The best candidate replaces the current point if it lowers the objective; otherwise
   the optimizer reports ``exhausted`` and the Decision stops the search.

Feasibility uses the ``decode`` and ``check_bounds`` of the Parameters passed to ``initialize``, the
same test the Tuning applies before rollout, so no candidate is proposed that would be rejected.

The optimizer never stops the loop itself and keeps no state outside ``state_dict``. It is
deterministic: no random numbers are drawn.
"""

import numpy as np

from newton_calibration import Optimizer


class LevenbergMarquardt(Optimizer):
    full_batch = True

    def __init__(self, *, step=1.0e-3, lambda_range=(1.0e-6, 1.0e3), min_relative_decrease=1.0e-6):
        super().__init__(batch_size=2, seed=0)
        lo, hi = lambda_range
        if not 0 < step < 0.5 or not 0 < lo < hi or not 0 <= min_relative_decrease < 1:
            raise ValueError("invalid Levenberg-Marquardt settings")
        self.step = float(step)
        self.lambda_range = (float(lo), float(hi))
        self.min_relative_decrease = float(min_relative_decrease)

    def initialize(self, parameters):
        super().initialize(parameters)
        if self.dimension < 1:
            raise ValueError("Levenberg-Marquardt needs at least one search coordinate")
        self.batch_size = self.dimension + 1
        self.lambdas = np.geomspace(*self.lambda_range, self.batch_size)
        self.x = np.clip(np.asarray(self.initial, dtype=np.float64), 0.0, 1.0)
        self.f = None
        self.jacobian = None
        self.phase = "jacobian"
        self.exhausted = False
        self.iterations = 0
        self.last = {}
        self._rows = None
        self._space = parameters
        if not self._feasible(self.x[None])[0]:
            raise ValueError("the initial point decodes outside the parameter bounds")

    def _feasible(self, rows):
        return np.asarray(self._space.check_bounds(self._space.decode(np.asarray(rows))), dtype=bool)

    def _inside(self, delta, iterations=40):
        """x + t delta with the largest t in [0, 1] (bisection) that decodes inside the bounds."""
        candidate = np.clip(self.x + delta, 0.0, 1.0)
        if self._feasible(candidate[None])[0]:
            return candidate
        lo, hi = 0.0, 1.0
        for _ in range(iterations):
            mid = 0.5 * (lo + hi)
            if self._feasible(np.clip(self.x + mid * delta, 0.0, 1.0)[None])[0]:
                lo = mid
            else:
                hi = mid
        return np.clip(self.x + lo * delta, 0.0, 1.0)

    def ask(self, batch_size):
        if batch_size != self.batch_size:
            raise ValueError("Levenberg-Marquardt requires a complete batch of dimension + 1 candidates")
        if self.exhausted:
            raise RuntimeError("no further improvement; the Decision should have stopped the search")
        if self.phase == "jacobian":
            eye = np.eye(self.dimension)
            forward = self._feasible(np.clip(self.x + self.step * eye, 0.0, 1.0)) & (self.x + self.step <= 1.0)
            backward = self._feasible(np.clip(self.x - self.step * eye, 0.0, 1.0)) & (self.x - self.step >= 0.0)
            if not (forward | backward).all():
                bad = np.flatnonzero(~(forward | backward)).tolist()
                raise RuntimeError(f"no feasible finite-difference probe for search coordinates {bad}")
            steps = np.where(forward, self.step, -self.step)
            rows = np.vstack([self.x, self.x + np.diag(steps)])
            self._steps = steps
        else:
            jtj = self.jacobian.T @ self.jacobian
            grad = self.jacobian.T @ self.f
            scale = np.maximum(np.diag(jtj), 1e-12 * max(1.0, float(np.max(np.diag(jtj)))))
            rows = []
            for lam in self.lambdas:
                delta = np.linalg.solve(jtj + lam * np.diag(scale), -grad)
                rows.append(self._inside(delta))
            rows = np.array(rows)
        self._rows = rows
        return self._batch(rows)

    def tell(self, result):
        self._accept(result)
        features = np.asarray(result.features, dtype=np.float64)
        valid = np.asarray(result.valid_mask, dtype=bool) & np.isfinite(features).all(axis=1)
        if self.phase == "jacobian":
            if not valid[0]:
                raise RuntimeError("the current point failed to evaluate; it was valid when accepted")
            if not valid[1:].all():
                bad = np.flatnonzero(~valid[1:]).tolist()
                raise RuntimeError(f"finite-difference probes failed for search coordinates {bad}")
            self.f = features[0]
            self.jacobian = (features[1:] - self.f).T / self._steps
            self.phase = "step"
            self.last = {
                "objective": float(self.f @ self.f),
                "gradient_norm": float(np.linalg.norm(self.jacobian.T @ self.f)),
            }
            return
        objectives = np.where(valid, np.sum(features**2, axis=1), np.inf)
        best = int(np.argmin(objectives))
        current = float(self.f @ self.f)
        improved = objectives[best] < current * (1.0 - self.min_relative_decrease)
        self.last.update(
            step_objective=float(objectives[best]),
            step_lambda=float(self.lambdas[best]),
            step_length=float(np.linalg.norm(self._rows[best] - self.x)),
            valid_steps=int(valid.sum()),
            improved=bool(improved),
        )
        if improved:
            self.x = self._rows[best].copy()
            self.iterations += 1
            self.phase = "jacobian"
        else:
            self.exhausted = True

    def diagnostics(self):
        return {
            **super().diagnostics(),
            "exhausted": self.exhausted,
            "phase": self.phase,
            "iterations": self.iterations,
            **self.last,
        }

    def state_dict(self):
        return {
            **super().state_dict(),
            "x": self.x.tolist(),
            "phase": self.phase,
            "iterations": self.iterations,
            "exhausted": self.exhausted,
            "step": self.step,
            "lambdas": self.lambdas.tolist(),
        }
