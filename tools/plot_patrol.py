"""Plot accepted Level 4 states directly, with independently audited dwell windows."""

import argparse
import csv
import hashlib
import json
import sys
import uuid
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, required=True)
    args = parser.parse_args()
    suite = json.loads(args.suite.read_text())
    assert suite["status"] == "PASS"
    output = ROOT / "results/autonomy/forest_level4" / ("figures-" + uuid.uuid4().hex)
    output.mkdir()
    flights = {}
    provenance = []
    for r in suite["flights"]:
        p = Path(r["manifest"])
        assert sha(p) == r["audit"]["source_manifest_sha256"]
        with p.with_name("trajectory.csv").open(newline="") as f:
            rows = np.array(
                [
                    [
                        float(row[key])
                        for key in (
                            "position_x_world_m",
                            "position_y_world_m",
                            "reference_position_x_world_m",
                            "reference_position_y_world_m",
                        )
                    ]
                    for row in csv.DictReader(f)
                ]
            )
        flights[r["feedback_source"]] = (r, p, rows)
        provenance.append(
            {
                "feedback": r["feedback_source"],
                "manifest": str(p),
                "manifest_sha256": sha(p),
                "csv": str(p.with_name("trajectory.csv")),
                "csv_sha256": sha(p.with_name("trajectory.csv")),
                "source_rows": len(rows),
            }
        )
    r, p, rows = flights["ESTIMATED"]
    spec = suite["spec"]
    audit = r["audit"]
    with plt.rc_context(
        {
            "font.family": "DejaVu Sans",
            "font.size": 10,
            "svg.fonttype": "none",
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    ):
        fig, (ax, detail) = plt.subplots(
            1, 2, figsize=(11, 5.4), gridspec_kw={"width_ratios": [1.35, 1]}
        )
        fig.subplots_adjust(left=0.065, right=0.98, top=0.83, bottom=0.23, wspace=0.28)
        for b in spec["obstacles"]:
            low, high = b["min_enu_m"], b["max_enu_m"]
            if low[2] <= 2.5 <= high[2]:
                ax.add_patch(
                    Rectangle(
                        low[:2],
                        high[0] - low[0],
                        high[1] - low[1],
                        color="#52795a",
                        linewidth=0,
                        zorder=3,
                    )
                )
        truth = flights["IDEAL_BENCHMARK"][2]
        xy = truth[:, :2]
        ax.plot(*xy.T, lw=3, color="#afbbc5", label="Truth-feedback plant", zorder=4)
        xy = rows[:, :2]
        ax.plot(*xy.T, lw=1.8, color="#2166ac", label="Estimated-feedback plant", zorder=5)
        reference = rows[:, 2:]
        ax.plot(*reference.T, lw=0.9, ls="--", color="#db8d22", label="Reference", zorder=6)
        for i, target in enumerate(spec["patrol"]["targets"]):
            x, y = target["position_enu_m"][:2]
            ax.scatter(x, y, s=45, facecolor="white", edgecolor="#222222", zorder=8)
            label = f"{i + 1}" if i < 3 else "H"
            ax.annotate(
                label,
                (x, y),
                xytext=((-12, 10), (12, 10), (12, -16), (-12, -16))[i],
                textcoords="offset points",
                ha="center",
                fontweight="bold",
            )
        ax.set(xlim=(-8, 8), ylim=(-7, 6), xlabel="East (m)", ylabel="North (m)", aspect="equal")
        ax.grid(alpha=0.14)
        ax.set_axisbelow(True)
        ax.set_title("Takeoff H  /  1 > 2 > 3  /  return H", loc="left", fontsize=11)
        handles, labels = ax.get_legend_handles_labels()
        fig.legend(
            handles,
            labels,
            loc="lower left",
            bbox_to_anchor=(0.065, 0.115),
            ncol=3,
            fontsize=7.5,
            frameon=False,
            columnspacing=0.8,
        )
        detail.axis("off")
        detail.set_title("Estimated-feedback physical record", loc="left", fontsize=11)
        detail.text(
            0,
            0.89,
            "Target       Dwell interval (s)       Max error",
            fontweight="bold",
            fontsize=9,
        )
        for i, w in enumerate(audit["dwell_windows"]):
            name = f"Point {i + 1}" if i < 3 else "Home"
            detail.text(
                0,
                0.77 - i * 0.12,
                f"{name:<10} {w['start_s']:>7.2f} - {w['end_s']:<7.2f}   "
                f"{w['maximum_physical_error_m'] * 100:>4.2f} cm",
                fontfamily="DejaVu Sans Mono",
                fontsize=9,
            )
        m = json.loads(p.read_text())
        detail.text(
            0,
            0.26,
            f"All four dwells: 3.00 s, within 3 cm / 0.02 m/s\n"
            f"Reference route: {audit['cumulative_reference_length_m']:.3f} m\n"
            f"Terminal: COMPLETED at {m['sample_count'] * m['dt_physics_s']:.3f} s\n"
            "Landing contact and motor decay verified",
            fontsize=9,
            linespacing=1.7,
            va="top",
        )
        fig.suptitle("Level 4  |  Three inspections and return-home landing", fontsize=14, y=0.97)
        fig.text(
            0.5,
            0.055,
            "Recorded Python plant states, XY projection. Static trees and ideal aiding/depth.\n"
            "No smoothing or fitted route; hover inspections do not perform image recognition.",
            ha="center",
            fontsize=8.5,
            color="#444444",
            linespacing=1.5,
        )
        for ext in ("png", "svg"):
            fig.savefig(output / ("forest-level4-patrol." + ext), dpi=300, facecolor="white")
        plt.close(fig)
    (output / "provenance.json").write_text(
        json.dumps(
            {
                "suite": str(args.suite.resolve()),
                "suite_sha256": sha(args.suite),
                "producer": str(Path(__file__).resolve()),
                "producer_sha256": sha(Path(__file__)),
                "runtime": {
                    "python": sys.version,
                    "executable": sys.executable,
                    "matplotlib": matplotlib.__version__,
                    "numpy": np.__version__,
                    "matplotlib_path": matplotlib.__file__,
                },
                "cases": provenance,
                "projection": "ENU_XY_METRES",
                "smoothing": False,
            },
            indent=2,
        )
    )
    print(json.dumps({"output": str(output)}))


if __name__ == "__main__":
    main()
