<!--
SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
SPDX-License-Identifier: CC-BY-4.0
-->

# Viewing and maintaining calibration reports

The [case and reproduction guide](../examples/cable_calibration/README.md) links the reports and the evidence used to generate their plots.

## Local preview

Open the [English report](../examples/cable_calibration/reports/cable_calibration_en.html) or [Chinese report](../examples/cable_calibration/reports/cable_calibration_zh.html) directly in a browser. Both pages use the three photographs beside them. Keep the pages and photographs together when copying the directory.

For portable copies with the photographs embedded, run this command from the checkout:

```bash
python -m examples.cable_calibration.export_reports workspace/reports
```

The exported pages switch languages in the output directory. Links to the underlying evidence still require the checkout.

## Update the preview image

The PNG preview is generated from archived values. Regenerate it from the repository root:

```bash
python -m pip install matplotlib
python -m examples.cable_calibration.verify
python -m examples.cable_calibration.render_preview
```

Matplotlib is a preview-generation dependency, not a core runtime dependency. The renderer
reads processed observations, archived traces, and expected metrics. It plots the no-plug
coordinate RMSE for B* and C and the measured and predicted z position at 150 mm using the scoring mask.
Both models were fitted to the same no-plug release recording. Use the common objective for the B* to C comparison.
Git tracks report revisions. Keep historical run and original evidence fingerprints in
`examples/cable_calibration/archive/provenance.json` unchanged when editing reports.
Check links and run the archive verifier before submitting the change.
