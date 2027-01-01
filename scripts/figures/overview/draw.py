"""Typeset the overview figure of the README -> docs/assets/overview.pdf and overview.png

python scripts/figures/overview/draw.py

This needs lualatex with TikZ, unicode-math and the STIX Two fonts (on CTAN: stix2-otf), and PyMuPDF. The numbers and
pictures are in this folder. To make them again, run record_push.py, render_scene.py and write_numbers.py before.
"""

from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

import pymupdf

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parents[2] / "docs/assets"


def main() -> None:
    with tempfile.TemporaryDirectory() as folder:
        command = [
            "lualatex",
            "-interaction=nonstopmode",
            "-halt-on-error",
            f"-output-directory={folder}",
            "overview.tex",
        ]
        run = subprocess.run(command, cwd=HERE, capture_output=True, text=True)
        if run.returncode:
            raise SystemExit(run.stdout[run.stdout.find("\n!") :][:1500])
        pdf = (Path(folder) / "overview.pdf").read_bytes()
    (ASSETS / "overview.pdf").write_bytes(pdf)
    pymupdf.open(stream=pdf)[0].get_pixmap(dpi=330).save(ASSETS / "overview.png")


if __name__ == "__main__":
    main()
