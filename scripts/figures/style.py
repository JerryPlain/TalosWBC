"""The look of the README figures: Source Serif 4 (in ``fonts/``, SIL Open Font License), warm greys, three colours."""

from __future__ import annotations

import logging
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch

FONTS = Path(__file__).resolve().parent / "fonts"
ASSETS = Path(__file__).resolve().parents[2] / "docs" / "assets"
WIDTH = 8.4  # inches; about 2.2 times the README column at 220 dpi

INK, TEXT, MUTED, RULE, PALE = "#2a211a", "#5a4e45", "#8a7d70", "#e6dfd8", "#d9d1c8"
LEAST, MORE, ALL = "#d4566a", "#dd9a14", "#2f6db0"  # ankles, + hips, + step; also: fixed, moving, moving and hurrying


def use_style() -> None:
    logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
    for file in sorted(FONTS.glob("*.ttf")):
        font_manager.fontManager.addfont(str(file))
    mpl.rcParams.update({
        "font.family": "Source Serif 4", "font.size": 10.5, "pdf.fonttype": 42, "savefig.facecolor": "white",
        "text.color": INK, "axes.labelcolor": TEXT, "xtick.color": MUTED, "ytick.color": MUTED,
        "xtick.labelcolor": TEXT, "ytick.labelcolor": TEXT, "axes.edgecolor": PALE, "axes.linewidth": 0.8,
        "xtick.major.size": 3, "ytick.major.size": 0, "grid.color": RULE, "grid.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False, "axes.axisbelow": True,
        "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round", "legend.frameon": False,
        "mathtext.fontset": "custom", "mathtext.rm": "Source Serif 4", "mathtext.it": "Source Serif 4:italic",
        "mathtext.bf": "Source Serif 4:bold",
    })  # fmt: skip


def save(figure, name: str) -> None:
    ASSETS.mkdir(parents=True, exist_ok=True)
    for extension in ("png", "pdf"):
        figure.savefig(ASSETS / f"{name}.{extension}", dpi=220)
    plt.close(figure)


def title(figure, x: float, y: float, letter: str, words: str) -> None:
    """Panel title: a bold letter and a few words. ``x`` and ``y`` are figure fractions."""
    label = figure.text(x, y, letter, weight="bold", fontsize=11.5, va="baseline")
    figure.canvas.draw()
    end = label.get_window_extent().x1 / figure.bbox.width
    figure.text(end + 0.009, y, words, fontsize=11.5, va="baseline")


def arrow(axes, start, end, colour: str = MUTED, width: float = 1.3, bend: str = "arc3,rad=0") -> None:
    axes.add_patch(
        FancyArrowPatch(
            start,
            end,
            arrowstyle="-|>,head_length=5,head_width=3",
            connectionstyle=bend,
            color=colour,
            lw=width,
            shrinkA=0,
            shrinkB=0,
            mutation_scale=1,
            zorder=3,
        )
    )
