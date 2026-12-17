"""Shared figure style so every figure in the report looks the same.

- Full-width figures: 6.5 in x about 3 in, two panels side by side.
- Font sizes at final size: axis labels 13 pt, ticks 11 pt, legend 10.5 pt, panel titles 12 pt.
- Line width 2, marker size 6, light grid, no top/right spines.
- One fixed colour + marker per method (Okabe-Ito colour-blind-safe palette), so methods are
  told apart by marker as well as colour. Reference = black dashed line.
- One shared legend above the panels, so it never covers data.

Dependencies: none (matplotlib only).
"""
import os

import matplotlib

matplotlib.use("Agg")  # figures are only saved to files, never shown
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import NullFormatter  # noqa: E402,F401  (used by experiments to hide crowded minor tick labels)

METHOD_STYLE = {
    "euler":          dict(color="#D55E00", marker="o", label="Forward Euler"),
    "ballistic":      dict(color="#E69F00", marker="s", label="Ballistic"),
    "heun":           dict(color="#009E73", marker="^", label="Heun"),
    "rk4":            dict(color="#0072B2", marker="D", label="RK4"),
    "backward_euler": dict(color="#CC79A7", marker="v", label="Backward Euler"),
}
REFERENCE_STYLE = dict(color="black", linestyle="--", linewidth=1.5, label="Reference")
GUIDE_STYLE = dict(color="0.6", linewidth=1.0, linestyle="-")

plt.rcParams.update({
    "font.size": 11,
    "axes.labelsize": 13,
    "axes.titlesize": 12,
    "xtick.labelsize": 11,
    "ytick.labelsize": 11,
    "legend.fontsize": 10.5,
    "lines.linewidth": 2.0,
    "lines.markersize": 6,
    "axes.grid": True,
    "grid.alpha": 0.3,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "pdf.fonttype": 42,  # embed real fonts so text stays editable/searchable in the PDF
})


def two_panels(sharey=False, nrows=1, height=3.2, sharex=False):
    """Return a full-width figure with two side-by-side panels (or nrows rows of two)."""
    return plt.subplots(nrows, 2, figsize=(6.5, height), layout="constrained", sharey=sharey, sharex=sharex)


def legend_above(fig, axes, ncol=3):
    """Draw one legend above the panels with each label once."""
    seen = {}
    for ax in axes:
        for handle, label in zip(*ax.get_legend_handles_labels()):
            seen.setdefault(label, handle)
    fig.legend(seen.values(), seen.keys(), loc="outside upper center", ncol=ncol, frameon=False)


def save(fig, path):
    """Save the figure as a vector PDF (creating the folder) and close it."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path)
    plt.close(fig)
