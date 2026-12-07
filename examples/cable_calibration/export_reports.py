# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

"""Export the two cable reports with their photographs embedded."""

import argparse
import base64
import os
import re
from pathlib import Path

REPORTS = Path(__file__).parent / "reports"


def export_reports(output: Path) -> None:
    output = output.resolve()
    if output == REPORTS.resolve():
        raise ValueError("choose an output directory outside the report templates")
    output.mkdir(parents=True, exist_ok=True)

    def embed_photo(match: re.Match[str]) -> str:
        photo = (REPORTS / match[1]).read_bytes()
        return f'src="data:image/png;base64,{base64.b64encode(photo).decode("ascii")}"'

    def relocate_link(match: re.Match[str]) -> str:
        path, marker, fragment = match[1].partition("#")
        relative = Path(os.path.relpath(REPORTS / path, output)).as_posix()
        return f'href="{relative}{marker}{fragment}"'

    for template in REPORTS.glob("cable_calibration_*.html"):
        html = re.sub(r'src="(noplug-[a-z]+\.png)"', embed_photo, template.read_text(encoding="utf-8"))
        html = re.sub(r'href="(\.\./[^"]+)"', relocate_link, html)
        (output / template.name).write_text(html, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    export_reports(parser.parse_args().output)
