"""All 80 predeclared outcomes and physical metrics, without excluding unsuccessful tasks."""

import argparse
import hashlib
import json
import sys
import uuid
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

ROOT = Path(__file__).resolve().parents[1]
GROUPS = ("known_truth", "known_estimated", "observed_truth", "observed_estimated")
LABELS = ("Known / truth", "Known / estimated", "Observed / truth", "Observed / estimated")
COLORS = ("#2675a8", "#d1802f", "#37886d", "#92558d")


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True)
    args = parser.parse_args()
    m = json.loads(args.campaign.read_text())
    assert m["status"] in {"PASS", "FAILED"} and m["summary"]["primary_finished"] == 80
    output = ROOT / "results/autonomy/phase7" / ("figures-" + uuid.uuid4().hex)
    output.mkdir()
    matrix = np.full((20, 4), np.nan)
    tracking = matrix.copy()
    clearance = matrix.copy()
    duration = matrix.copy()
    evidence = []
    for result in m["results"]:
        if result["task"]["role"] != "primary":
            continue
        g = GROUPS.index(result["task"]["group"])
        index = int(result["task"]["case_id"].rsplit("_", 1)[-1]) - 1
        matrix[index, g] = float(result["status"] == "PASS")
        p = result.get("result", {}).get("physical_manifest")
        if p and Path(p).exists():
            p = Path(p)
            flight = json.loads(p.read_text())
            tracking[index, g] = flight.get("metrics", {}).get("tracking_max_m", np.nan)
            clearance[index, g] = flight.get("continuous_audit", {}).get(
                "minimum_surface_clearance_lower_bound_m", np.nan
            )
            duration[index, g] = flight["sample_count"] * flight["dt_physics_s"]
            evidence.append(
                {"case_id": result["task"]["case_id"], "manifest": str(p), "sha256": sha(p)}
            )
    assert not np.any(np.isnan(matrix))
    with plt.rc_context(
        {
            "font.family": "DejaVu Sans",
            "font.size": 9,
            "svg.fonttype": "none",
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    ):
        fig, axes = plt.subplots(2, 2, figsize=(11.6, 8.0))
        fig.subplots_adjust(left=0.075, right=0.97, bottom=0.19, top=0.86, hspace=0.44, wspace=0.31)
        ax = axes[0, 0]
        ax.imshow(
            matrix,
            cmap=ListedColormap(["#bc6256", "#4e8b74"]),
            vmin=0,
            vmax=1,
            aspect="auto",
            interpolation="nearest",
        )
        ax.set_xticks(
            range(4),
            [
                f"{x}\n{int(sum(matrix[:, g]))}/20"
                for g, x in enumerate(
                    ("Known\ntruth", "Known\nestimated", "Observed\ntruth", "Observed\nestimated")
                )
            ],
            fontsize=8,
        )
        ax.set_yticks(range(0, 20, 2), range(1, 21, 2))
        ax.set_ylabel("Frozen task index")
        ax.set_title("A  All predeclared outcomes (green PASS / red FAIL)", loc="left", fontsize=10)
        x = np.arange(1, 21)
        for ax, values, title, ylabel, limit in (
            (axes[0, 1], tracking * 100, "B  Maximum trajectory tracking error", "cm", 10.0),
            (axes[1, 0], clearance, "C  Minimum obstacle surface clearance", "m", 0.25),
            (axes[1, 1], duration, "D  Recorded physical task duration", "s", 450.0),
        ):
            for g in range(4):
                ax.plot(x, values[:, g], color=COLORS[g], lw=0.8, marker="o", ms=3, label=LABELS[g])
                failed = matrix[:, g] == 0
                ax.scatter(
                    x[failed], values[failed, g], marker="x", s=28, color="#aa3329", zorder=6
                )
            ax.axhline(limit, color="#555555", lw=0.9, ls="--")
            ax.set(title=title, xlabel="Frozen task index", ylabel=ylabel, xlim=(0.5, 20.5))
            ax.set_xticks([1, 4, 8, 12, 16, 20])
            ax.grid(alpha=0.13)
            ax.set_ylim(bottom=0)
        handles, labels = axes[1, 1].get_legend_handles_labels()
        fig.legend(
            handles, labels, loc="lower center", bbox_to_anchor=(0.5, 0.09), ncol=4, frameon=False
        )
        total = m["summary"]["primary_passed"]
        fig.suptitle(f"Phase 7  |  Frozen held-out tasks: {total}/80 pass", fontsize=15, y=0.97)
        fig.text(
            0.5,
            0.025,
            "All 80 primary tasks are retained. Four repeat diagnostics are separate. "
            "Dashed lines: frozen limits.\n"
            "Static-box, ideal aided/depth conditions only. Missing physical data remain "
            "missing; failed tasks are never replaced.",
            ha="center",
            fontsize=8.5,
            color="#444444",
            linespacing=1.5,
        )
        for ext in ("png", "svg"):
            fig.savefig(output / ("phase7-outcomes." + ext), dpi=250, facecolor="white")
        plt.close(fig)
    (output / "provenance.json").write_text(
        json.dumps(
            {
                "campaign": str(args.campaign.resolve()),
                "campaign_sha256": sha(args.campaign),
                "producer": str(Path(__file__).resolve()),
                "producer_sha256": sha(Path(__file__)),
                "runtime": {
                    "python": sys.version,
                    "matplotlib": matplotlib.__version__,
                    "numpy": np.__version__,
                    "matplotlib_path": matplotlib.__file__,
                },
                "primary_tasks": 80,
                "included_failed_tasks": True,
                "physical_manifest_sources": evidence,
                "repeats_excluded_from_primary_denominator": 4,
            },
            indent=2,
        )
    )
    print(json.dumps({"figures": str(output)}))


if __name__ == "__main__":
    main()
