# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""Static-shape Asset on the float64 reference rod (``refrod``), interchangeable with rod.py.

The rest shape uses the same definition as the Newton adapter (``geometry.rest_strains`` and
``geometry.clamp_rotation``). Static equilibrium is solved exactly; there is no settling or drift
gate. Repeats of one condition share a solve, and each solve starts from the last converged frames
of the same condition and segment count (a warm start, which cannot change a converged answer
beyond the solver tolerance). The applied parameters reported back are those used to build the rod.
"""

import threading
from collections import OrderedDict

import jax.numpy as jnp
import numpy as np

from newton_calibration import Asset, BatchEnvironment, Environment, SimulationError, Trace

from .geometry import CLAMP_TANGENT, KNOTS, chain, clamp_rotation, knot_names, rest_strains
from .refrod import Rod, from_scipy, solve_static

_SHAPE_KEYS = ("bending_rigidity", "twist_ratio", "linear_density", "radius", "gravity", "roll_reference_deg")


class ReferenceCable:
    def __init__(self, segment_length, tolerance):
        self.segment = float(segment_length)
        self.tol = float(tolerance)
        self.cache = OrderedDict()
        self.warm = {}
        self.lock = threading.Lock()  # rollout threads share the cache and warm starts

    def solve(self, settings, p):
        length = float(settings["free_length_m"])
        n = max(8, int(round(length / self.segment)))
        cond = settings["condition"]
        keys = [*_SHAPE_KEYS, *knot_names("k1"), *knot_names("k2"), f"roll_{cond}"]
        key = (cond, n, tuple(float(p[k]) for k in keys))
        with self.lock:
            if key in self.cache:
                return self.cache[key]
            start = self.warm.get((cond, n))
        rod = Rod(n, length, float(p["linear_density"]), float(p["radius"]), float(p["gravity"]))
        roll = -(float(settings["roll_deg"]) + float(p[f"roll_{cond}"])) + float(p["roll_reference_deg"])
        clamp = clamp_rotation(CLAMP_TANGENT, roll)
        u0 = rest_strains(length, n, KNOTS, [p[k] for k in knot_names("k1")], [p[k] for k in knot_names("k2")])
        qc = jnp.asarray(from_scipy(clamp)[0])
        EI = float(p["bending_rigidity"])
        GJ = EI * float(p["twist_ratio"])
        q = None
        if start is not None:
            try:
                q = solve_static(rod, start, qc, jnp.asarray(u0), EI, GJ, steps=1, tol=self.tol)
            except RuntimeError:
                q = None
        if q is None:
            rots, _ = chain(clamp, u0, rod.h)
            try:
                q = solve_static(
                    rod, jnp.asarray(from_scipy(rots)), qc, jnp.asarray(u0), EI, GJ, steps=12, tol=self.tol
                )
            except RuntimeError as error:
                result = SimulationError(f"reference rod: {error}")
                with self.lock:
                    self.cache[key] = result
                return result
        result = (np.asarray(rod.nodes(q)), rod.h, length)
        with self.lock:
            self.warm[(cond, n)] = q
            self.cache[key] = result
            while len(self.cache) > 4096:
                self.cache.popitem(last=False)
        return result


class ReferenceView(BatchEnvironment):
    def __init__(self, solver, members, settings):
        self.solver, self.members, self.settings = solver, [dict(m) for m in members], dict(settings)
        self.applied_parameters = [dict(m) for m in self.members]

    def run(self, times, *, seed, deadline):
        if len(times) != 1 or times[0] != 0.0:
            raise ValueError("static experiments are observed at a single time 0")
        arcs = np.asarray(self.settings["band_arcs_m"], float)
        traces = []
        for p in self.members:
            out = self.solver.solve(self.settings, p)
            if isinstance(out, SimulationError):
                traces.append(out)
                continue
            nodes, h, length = out
            s = float(p[f"d0_{self.settings['length_key']}"]) + arcs
            if s[-1] > length + 1e-9:
                traces.append(SimulationError("observed arc beyond the free length (clamp distance too large)"))
                continue
            arc = np.arange(len(nodes)) * h
            pts = np.column_stack([np.interp(s, arc, nodes[:, c]) for c in range(3)])
            traces.append(Trace(np.array([0.0]), (pts - pts[0])[1:].reshape(1, -1), pts[None]))
        return traces


class SingleReference(Environment):
    def __init__(self, view):
        self.view = view
        self.applied_parameters = view.applied_parameters[0]

    def run(self, times, *, seed, deadline):
        result = self.view.run(times, seed=seed, deadline=deadline)[0]
        if isinstance(result, SimulationError):
            raise result
        return result


class ReferenceCableAsset(Asset):
    """One solver (and cache) per (segment length, tolerance) of the template.

    No batch environment: the core Rollout then runs one episode per thread (``capacity``), which is
    how independent CPU solves are parallelized.
    """

    def __init__(self, baseline_parameters, *, config=None):
        super().__init__(baseline_parameters, config=config)
        self._solvers = {}
        self._lock = threading.Lock()

    def _solver(self, template):
        key = (float(template.discretization["segment_length_m"]), float(template.numeric_settings["solver_tolerance"]))
        with self._lock:
            if key not in self._solvers:
                self._solvers[key] = ReferenceCable(*key)
            return self._solvers[key]

    def create_environment(self, template, parameter_values, experiment_settings):
        return SingleReference(ReferenceView(self._solver(template), [parameter_values], experiment_settings))
