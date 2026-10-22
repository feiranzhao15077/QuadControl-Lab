"""Recorded estimated-feedback trajectories in plan view; no simulated or fitted paths."""

import argparse
import csv
import hashlib
import json
import sys
import uuid
from itertools import pairwise
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, required=True)
    args = parser.parse_args()
    suite = json.loads(args.suite.read_text())
    assert suite["status"] == "PASS"
    output = ROOT / "results/autonomy/forest_level3" / ("figures-" + uuid.uuid4().hex)
    output.mkdir()
    actual_color, reference_color, tree_color = "#2166ac", "#db8d22", "#4f7658"
    titles = ("A  Opposing turns", "B  Retreat and detour", "C  Sealed: hover and terminate")
    evidence = []
    with plt.rc_context(
        {
            "font.family": "DejaVu Sans",
            "font.size": 10,
            "svg.fonttype": "none",
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    ):
        fig, axes = plt.subplots(1, 3, figsize=(12.8, 5.4))
        fig.subplots_adjust(left=0.055, right=0.99, bottom=0.23, top=0.80, wspace=0.18)
        for ax, case_id, title in zip(axes, ("slalom", "dead_end", "sealed"), titles, strict=True):
            result = next(
                r
                for r in suite["flights"]
                if r["case_id"] == case_id and r["feedback_source"] == "ESTIMATED"
            )
            manifest_path = Path(result["manifest"])
            assert sha(manifest_path) == result["audit"]["source_manifest_sha256"]
            manifest = json.loads(manifest_path.read_text())
            source = manifest_path.with_name("trajectory.csv")
            with source.open(newline="") as f:
                rows = list(csv.DictReader(f))
            actual = np.array([[float(r[f"position_{a}_world_m"]) for a in "xy"] for r in rows])
            reference = np.array(
                [[float(r[f"reference_position_{a}_world_m"]) for a in "xy"] for r in rows]
            )
            case = next(c for c in suite["catalog"]["cases"] if c["id"] == case_id)
            for box in case["obstacles"]:
                low, high = box["min_enu_m"], box["max_enu_m"]
                if low[2] <= 2.5 <= high[2]:
                    ax.add_patch(
                        Rectangle(
                            low[:2],
                            high[0] - low[0],
                            high[1] - low[1],
                            color=tree_color,
                            linewidth=0,
                            zorder=3,
                        )
                    )
            ax.plot(actual[:, 0], actual[:, 1], color=actual_color, lw=2, zorder=4)
            ax.plot(
                reference[:, 0],
                reference[:, 1],
                color=reference_color,
                lw=0.9,
                linestyle=(0, (3, 3)),
                zorder=5,
            )
            start, goal = case["start_m"], case["goal_m"]
            ax.scatter(*start[:2], s=32, facecolor="white", edgecolor="#222222", zorder=7)
            ax.scatter(*goal[:2], marker="x", s=48, color="#a33b31", linewidth=1.6, zorder=7)
            with manifest_path.with_name("scenes.jsonl").open() as f:
                last = None
                for line in f:
                    last = json.loads(line)
            points = [r["position_enu_m"] for r in json.loads(last["json"])["planned_path"]]
            if case_id == "dead_end":
                a, b = next((a, b) for a, b in pairwise(points) if a[0] - b[0] > 0.6)
                ax.annotate(
                    "",
                    xy=(b[0], b[1] + 0.28),
                    xytext=(a[0], a[1] + 0.28),
                    arrowprops={"arrowstyle": "->", "color": "#7a3e80", "lw": 1.5},
                )
                ax.text((a[0] + b[0]) / 2, 0.8, "retreat", color="#7a3e80", ha="center", fontsize=8)
            elif case_id == "sealed":
                ax.scatter(
                    actual[-1, 0], actual[-1, 1], marker="D", s=38, color=actual_color, zorder=8
                )
                ax.text(0, -1.2, "hover / terminate", ha="center", fontsize=8, color=actual_color)
            duration = manifest["sample_count"] * 0.001
            state = "FAILED (expected)" if case_id == "sealed" else "COMPLETED"
            ax.set_title(
                title + f"\n{duration:.2f} s  |  {state}", fontsize=10.5, loc="left", pad=9
            )
            ax.set(xlim=(-10, 10), ylim=(-10, 10), xlabel="East (m)", aspect="equal")
            ax.set_xticks([-10, -5, 0, 5, 10])
            ax.set_yticks([-10, -5, 0, 5, 10])
            ax.grid(alpha=0.14, linewidth=0.6)
            ax.set_axisbelow(True)
            evidence.append(
                {
                    "case": case_id,
                    "csv": str(source),
                    "csv_sha256": sha(source),
                    "manifest": str(manifest_path),
                    "manifest_sha256": sha(manifest_path),
                    "source_rows": len(rows),
                    "terminal_mission_state": rows[-1]["mission_state"],
                }
            )
        axes[0].set_ylabel("North (m)")
        fig.suptitle(
            "Level 3  |  Recorded trajectories with estimated feedback", fontsize=14, y=0.98
        )
        handles = [
            Line2D([], [], color=actual_color, lw=2, label="Plant trajectory"),
            Line2D([], [], color=reference_color, lw=1, ls="--", label="Reference"),
            Rectangle((0, 0), 1, 1, color=tree_color, label="Trunk at cruise height"),
            Line2D(
                [],
                [],
                marker="o",
                color="none",
                markerfacecolor="white",
                markeredgecolor="#222222",
                label="Start",
            ),
            Line2D([], [], marker="x", color="#a33b31", ls="none", label="Goal"),
        ]
        fig.legend(
            handles=handles,
            loc="lower center",
            bbox_to_anchor=(0.5, 0.10),
            ncol=5,
            frameon=False,
            fontsize=9,
        )
        fig.text(
            0.5,
            0.035,
            "XY projection of formal Python states. Cruise height 2.5 m; "
            "static trees and ideal sensor conditions. No route fitting or smoothing.",
            ha="center",
            fontsize=8.5,
            color="#444444",
        )
        for extension in ("png", "svg"):
            fig.savefig(
                output / ("forest-level3-trajectories." + extension), dpi=300, facecolor="white"
            )
        plt.close(fig)
    (output / "provenance.json").write_text(
        json.dumps(
            {
                "suite": str(args.suite.resolve()),
                "suite_sha256": sha(args.suite),
                "producer": str(Path(__file__).resolve()),
                "producer_sha256": sha(Path(__file__)),
                "presentation_runtime": {
                    "python": sys.version,
                    "executable": sys.executable,
                    "matplotlib": matplotlib.__version__,
                    "numpy": np.__version__,
                    "matplotlib_path": matplotlib.__file__,
                },
                "cases": evidence,
                "coordinate_frame": "ENU_METRES",
                "projection": "XY",
            },
            indent=2,
        )
    )
    print(
        json.dumps({"output": str(output), "png": str(output / "forest-level3-trajectories.png")})
    )


if __name__ == "__main__":
    main()
