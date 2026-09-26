"""Render frozen QuadControl Figure 1-5 from verified external artifacts only.

No simulation, estimator, controller, network, smoothing, or data exclusion occurs here.
Run ``--audit-only`` before rendering; source hashes are always checked first.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import FancyArrowPatch, Rectangle

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from core.state.quaternion import euler_zyx_from_quaternion  # noqa: E402
from experiments.simulation.layer_a_result_writer import validate_published_layer_a  # noqa: E402
from experiments.simulation.layer_b_writer import validate_published_layer_b  # noqa: E402

FREEZE = ROOT / "docs/experiments/phase3_7_10_final_result_freeze.md"
IDEAL = "#38434D"
ESTIMATED = "#287D79"
REFERENCE = "#9A724D"
LIGHT = "#D8DFDF"
TEXT = "#26343A"
FIGURES = (
    "figure_01_paired_architecture",
    "figure_02_formal_closed_loop_response",
    "figure_03_divergence_timeline",
    "figure_04_layer_a_mechanism",
    "figure_05_layer_b_roll_error_budget",
)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def catalog() -> dict[str, tuple[str, str]]:
    text = FREEZE.read_text(encoding="utf-8")
    entries = re.findall(
        r"^\| ([PAB]-[MIE12XRD]) \| `[^/]+/([^`]+)` \| `([0-9a-f]{64})` \|$",
        text, re.MULTILINE,
    )
    result = {key: (filename, digest) for key, filename, digest in entries}
    if len(result) != 11 or len(entries) != 11:
        raise ValueError("final freeze artifact catalog is incomplete")
    return result


def load_verified(
    parent_dir: Path, layer_a_dir: Path, layer_b_dir: Path,
) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any], dict[str, Any]]:
    roots = {"P": parent_dir, "A": layer_a_dir, "B": layer_b_dir}
    for key, (filename, expected) in catalog().items():
        path = roots[key[0]] / filename
        if not path.is_file() or sha256(path) != expected:
            raise ValueError(f"frozen source hash mismatch: {key} {path}")
    ideal = json.loads((parent_dir / "IDEAL_BENCHMARK.json").read_text(encoding="utf-8"))
    estimated = json.loads(
        (parent_dir / "ESTIMATED_ATTITUDE_LOOP.json").read_text(encoding="utf-8")
    )
    parent_manifest = json.loads((parent_dir / "manifest.json").read_text(encoding="utf-8"))
    if (
        parent_manifest["status"] != "SUCCEEDED"
        or ideal["audit"]["status"] != "SUCCEEDED"
        or estimated["audit"]["status"] != "SUCCEEDED"
        or len(ideal["trajectory"]) != 10000
        or len(estimated["trajectory"]) != 10000
    ):
        raise ValueError("parent pair is not an admitted frozen result")
    layer_a = validate_published_layer_a(layer_a_dir)
    layer_b = validate_published_layer_b(layer_b_dir)
    if (
        layer_a["analysis"]["criterion_evaluation"]["final_status"] != "SUPPORTED"
        or layer_b["final_status"] != "SUPPORTED"
        or not layer_b["replay_equivalence"]["passed"]
    ):
        raise ValueError("frozen mechanism artifact status mismatch")
    for key in ("P", "A", "B"):
        print(f"SOURCE_HASH_PASS {key}")
    return ideal, estimated, layer_a, layer_b


def q_distance(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """Frozen pointwise geodesic distance, with no interpolation or smoothing."""
    if left.shape != right.shape or left.ndim != 2 or left.shape[1] != 4:
        raise ValueError("paired quaternion arrays differ")
    if not np.all(np.isfinite(left)) or not np.all(np.isfinite(right)):
        raise ValueError("nonfinite quaternion source")
    ln = np.linalg.norm(left, axis=1)
    rn = np.linalg.norm(right, axis=1)
    if np.any(ln <= 0) or np.any(rn <= 0):
        raise ValueError("zero-norm quaternion source")
    dot = np.abs(np.sum((left / ln[:, None]) * (right / rn[:, None]), axis=1))
    return 2.0 * np.arccos(np.clip(dot, 0.0, 1.0))


def roll_deg(quaternions: np.ndarray) -> np.ndarray:
    """Display ZYX roll from the project's frozen quaternion convention."""
    if quaternions.ndim != 2 or quaternions.shape[1] != 4:
        raise ValueError("roll source must be quaternions")
    return np.degrees(np.array([
        euler_zyx_from_quaternion(row)[0] for row in quaternions
    ], dtype=float))


def paired_rows(
    ideal: dict[str, Any], estimated: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    left, right = ideal["trajectory"], estimated["trajectory"]
    if len(left) != 10000 or len(right) != 10000:
        raise ValueError("formal trajectory count differs")
    for i, (a, b) in enumerate(zip(left, right, strict=True), 1):
        if (
            a["state_index"] != b["state_index"] or a["state_index"] != i
            or a["timestamp"] != b["timestamp"]
        ):
            raise ValueError(f"paired truth alignment differs at state {i}")
    return left, right


def paired_controls(
    left: list[dict[str, Any]], right: list[dict[str, Any]],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    a = [row for row in left if row["controller_output"] is not None]
    b = [row for row in right if row["controller_output"] is not None]
    if len(a) != 1000 or len(b) != 1000 or any(
        x["step_index"] != y["step_index"] for x, y in zip(a, b, strict=True)
    ):
        raise ValueError("paired controller event alignment differs")
    time = np.asarray([row["time"] for row in a], dtype=float)
    torque_a = np.asarray([
        row["controller_output"]["wrench"]["torque_body_Nm"] for row in a
    ], dtype=float)
    torque_b = np.asarray([
        row["controller_output"]["wrench"]["torque_body_Nm"] for row in b
    ], dtype=float)
    return time, torque_a, torque_b


def style() -> None:
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 9.5,
        "axes.titlesize": 11, "axes.labelsize": 9.5,
        "xtick.labelsize": 8.5, "ytick.labelsize": 8.5,
        "legend.fontsize": 8.5, "axes.spines.top": False,
        "axes.spines.right": False, "axes.edgecolor": LIGHT,
        "axes.labelcolor": TEXT, "text.color": TEXT,
        "xtick.color": TEXT, "ytick.color": TEXT,
        "figure.facecolor": "white", "axes.facecolor": "white",
        "svg.fonttype": "none", "svg.hashsalt": "quadcontrol-phase3-7-10b-v1",
        "savefig.facecolor": "white", "savefig.transparent": False,
    })


def panel(ax: Axes, letter: str, title: str) -> None:
    ax.set_title(f"({letter})  {title}", loc="left", pad=16)
    ax.grid(axis="y", color=LIGHT, linewidth=0.45)
    ax.set_axisbelow(True)


def box(ax: Axes, x: float, y: float, w: float, h: float,
        text: str, *, edge: str = LIGHT, fontsize: float = 10) -> None:
    ax.add_patch(Rectangle((x-w/2, y-h/2), w, h,
                           facecolor="white", edgecolor=edge, linewidth=1.1))
    ax.text(x, y, text, ha="center", va="center", fontsize=fontsize, color=TEXT)


def arrow(ax: Axes, start: tuple[float, float], end: tuple[float, float],
          *, color: str = LIGHT) -> None:
    ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>",
                                 mutation_scale=11, linewidth=1.1, color=color))


def figure_01() -> Figure:
    fig, ax = plt.subplots(figsize=(10.8, 6.1), layout="constrained")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    ax.text(0.5, 0.965, "PAIRED OBSERVATION-SOURCE EXPERIMENT",
            ha="center", fontsize=14, fontweight="bold")
    ax.text(0.5, 0.92, "Matched plant · controller · mixer · actuator · RK4 · initial state",
            ha="center", fontsize=10, color=TEXT)
    box(ax, 0.5, 0.82, 0.28, 0.075, "Committed plant state", edge=TEXT)
    ax.text(0.25, 0.735, "IDEAL_BENCHMARK", color=IDEAL, ha="center", fontweight="bold")
    ax.text(0.75, 0.735, "ESTIMATED_ATTITUDE_LOOP", color=ESTIMATED,
            ha="center", fontweight="bold")
    box(ax, 0.25, 0.59, 0.29, 0.09, "Truth observation", edge=IDEAL)
    box(ax, 0.75, 0.67, 0.29, 0.075, "Ideal IMU", edge=ESTIMATED)
    box(ax, 0.75, 0.57, 0.29, 0.075, "MinimalAttitudeEstimator", edge=ESTIMATED,
        fontsize=9)
    box(ax, 0.75, 0.47, 0.29, 0.075, "Consumer adapter", edge=ESTIMATED)
    arrow(ax, (0.44, 0.785), (0.25, 0.645), color=IDEAL)
    arrow(ax, (0.56, 0.785), (0.75, 0.708), color=ESTIMATED)
    arrow(ax, (0.75, 0.63), (0.75, 0.61), color=ESTIMATED)
    arrow(ax, (0.75, 0.53), (0.75, 0.51), color=ESTIMATED)
    box(ax, 0.5, 0.32, 0.24, 0.075, "Same controller", edge=TEXT)
    arrow(ax, (0.25, 0.545), (0.42, 0.335), color=IDEAL)
    arrow(ax, (0.75, 0.43), (0.58, 0.335), color=ESTIMATED)
    for x, label in ((0.26, "Mixer"), (0.5, "Actuator"), (0.74, "Plant / RK4")):
        box(ax, x, 0.19, 0.19, 0.07, label, edge=TEXT)
    arrow(ax, (0.5, 0.28), (0.26, 0.225))
    arrow(ax, (0.36, 0.19), (0.405, 0.19))
    arrow(ax, (0.595, 0.19), (0.645, 0.19))
    ax.text(0.5, 0.085, "ONLY OBSERVATION SOURCE DIFFERS", ha="center",
            fontweight="bold", fontsize=11)
    ax.text(0.5, 0.045, "Synthetic simulation · no measured hardware · no real flight",
            ha="center", fontsize=8.7, color="#66747A")
    return fig


def figure_02(ideal: dict[str, Any], estimated: dict[str, Any]) -> Figure:
    left, right = paired_rows(ideal, estimated)
    t = np.asarray([r["timestamp"] for r in left], dtype=float)
    q_i = np.asarray([r["attitude_truth"] for r in left], dtype=float)
    q_e = np.asarray([r["attitude_truth"] for r in right], dtype=float)
    roll_i, roll_e = roll_deg(q_i), roll_deg(q_e)
    rate_i = np.asarray([r["angular_velocity_truth"][0] for r in left], dtype=float)
    rate_e = np.asarray([r["angular_velocity_truth"][0] for r in right], dtype=float)
    control_t, torque_i, torque_e = paired_controls(left, right)
    fig, axes = plt.subplots(3, 1, figsize=(10.2, 8.2), sharex=True, layout="constrained")
    panel(axes[0], "a", "True roll attitude")
    axes[0].plot(t, roll_i, color=IDEAL, linewidth=1.15, label="IDEAL_BENCHMARK")
    axes[0].plot(t, roll_e, color=ESTIMATED, linewidth=1.15,
                 linestyle=(0, (5, 2.5)), label="ESTIMATED_ATTITUDE_LOOP")
    axes[0].axhline(10, color=REFERENCE, linewidth=0.8, linestyle=":",
                    label="+10° roll reference")
    axes[0].set_ylabel("True roll (deg)")
    axes[0].legend(loc="upper left", frameon=False, ncol=3, bbox_to_anchor=(0.0, 1.01))
    axes[0].text(0.99, 0.02, "Paired attitude RMS: 1.096029 rad", transform=axes[0].transAxes,
                 ha="right", va="bottom", fontsize=8.3)
    panel(axes[1], "b", "True body roll rate")
    axes[1].plot(t, rate_i, color=IDEAL, linewidth=1.15)
    axes[1].plot(t, rate_e, color=ESTIMATED, linewidth=1.15, linestyle=(0, (5, 2.5)))
    axes[1].set_ylabel("Body roll rate (rad/s)")
    axes[1].text(0.99, 0.88, "Paired rate RMS: 0.201693 rad/s", transform=axes[1].transAxes,
                 ha="right", va="bottom", fontsize=8.3)
    panel(axes[2], "c", "Roll torque command")
    axes[2].plot(control_t, torque_i[:, 0], color=IDEAL, linewidth=1.15)
    axes[2].plot(control_t, torque_e[:, 0], color=ESTIMATED, linewidth=1.15,
                 linestyle=(0, (5, 2.5)))
    axes[2].set_ylabel("Roll torque (N·m)")
    axes[2].set_xlabel("Time (s)")
    axes[2].text(0.99, 0.88, "Paired torque-vector RMS: 0.000441743 N·m",
                 transform=axes[2].transAxes, ha="right", va="bottom", fontsize=8.3)
    for ax in axes:
        ax.set_xlim(0, 10)
    fig.suptitle("Formal paired closed-loop response · seed 0", fontsize=13, fontweight="bold")
    return fig


def figure_03(ideal: dict[str, Any], estimated: dict[str, Any]) -> Figure:
    left, right = paired_rows(ideal, estimated)
    truth_by_state = {row["state_index"]: row for row in right}
    consumed = [row for row in right if row["controller_output"] is not None]
    if len(consumed) != 1000:
        raise ValueError("estimated controller event count differs")
    selected = [row for row in consumed if row["sample_index"] > 0]
    if len(selected) != 999:
        raise ValueError("same-side observation alignment differs")
    obs_t = np.asarray([row["observation_timestamp"] for row in selected], dtype=float)
    q_obs = np.asarray([row["attitude"] for row in selected], dtype=float)
    q_truth_same = np.asarray([
        truth_by_state[row["sample_index"]]["attitude_truth"] for row in selected
    ], dtype=float)
    obs_error = q_distance(q_obs, q_truth_same)
    paired_truth = q_distance(
        np.asarray([row["attitude_truth"] for row in left], dtype=float),
        np.asarray([row["attitude_truth"] for row in right], dtype=float),
    )
    control_t, torque_i, torque_e = paired_controls(left, right)
    torque_distance = np.linalg.norm(torque_i - torque_e, axis=1)
    t_truth = np.asarray([row["timestamp"] for row in left], dtype=float)
    fig, axes = plt.subplots(4, 1, figsize=(10.2, 9.2), sharex=True, layout="constrained")
    panel(axes[0], "a", "ESTIMATED-side observed and true roll")
    axes[0].plot(obs_t, roll_deg(q_obs), color=ESTIMATED, linewidth=1.05,
                 linestyle=(0, (5, 2.5)), label="Observation")
    axes[0].plot(obs_t, roll_deg(q_truth_same), color=IDEAL, linewidth=1.05,
                 label="Same-side truth at sample")
    axes[0].set_ylabel("Roll (deg)")
    axes[0].legend(loc="upper left", frameon=False, ncol=2)
    panel(axes[1], "b", "Observation-to-truth attitude angular distance")
    axes[1].plot(obs_t, obs_error, color=ESTIMATED, linewidth=1.05)
    axes[1].set_ylabel("Angular distance (rad)")
    panel(axes[2], "c", "Paired controller torque-command distance")
    axes[2].plot(control_t, torque_distance, color=TEXT, linewidth=1.05)
    axes[2].set_ylabel("Torque distance (N·m)")
    panel(axes[3], "d", "Paired true-attitude angular distance")
    axes[3].plot(t_truth, paired_truth, color=TEXT, linewidth=1.05)
    axes[3].set_ylabel("Angular distance (rad)")
    axes[3].set_xlabel("Time (s)")
    for ax in axes:
        ax.set_xlim(0, 10)
    fig.suptitle("Recorded observation, command, and state separation",
                 fontsize=13, fontweight="bold")
    return fig


def figure_04(layer_a: dict[str, Any]) -> Figure:
    results = layer_a["analysis"]["case_results"]
    a1 = results["LAYER_A1_GRAVITY_CONSISTENT"]["frozen_outputs"]
    a2 = results["LAYER_A2_BODY_Z_DIRECTION"]["frozen_outputs"]
    corrections = [a1["signed_cumulative_correction_roll_rad"],
                   a2["signed_cumulative_correction_roll_rad"]]
    errors = [a1["terminal_roll_error_rad"], a2["terminal_roll_error_rad"]]
    fig, axes = plt.subplots(1, 3, figsize=(12.3, 4.5), layout="constrained")
    ax = axes[0]
    panel(ax, "a", "Controlled specific-force direction")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    box(ax, 0.5, 0.75, 0.86, 0.22, "A1  ·  g R(q_truth)ᵀ e_z", edge=IDEAL)
    box(ax, 0.5, 0.43, 0.86, 0.22, "A2  ·  g e_z (body)", edge=ESTIMATED)
    ax.text(0.5, 0.13, "Same gyro · |specific force|\nSame initialization · same timing",
            ha="center", va="center", fontsize=8.8)
    labels = ["A1\ngravity consistent", "A2\nbody-z direction"]
    for ax, letter, title, values, ylabel in (
        (axes[1], "b", "Signed cumulative roll correction", corrections, "Correction (rad)"),
        (axes[2], "c", "Terminal estimator roll error", errors, "Roll error (rad)"),
    ):
        panel(ax, letter, title)
        for i, (value, color) in enumerate(zip(values, (IDEAL, ESTIMATED), strict=True)):
            ax.bar(i, value, width=0.52, color=color, edgecolor=color,
                   hatch=None if i == 0 else "///", linewidth=0.6)
        ax.axhline(0, color=TEXT, linewidth=0.65)
        ax.set_xticks([0, 1], labels)
        ax.set_ylabel(ylabel)
        ax.set_xlim(-0.5, 1.5)
        ax.set_ylim(min(values[1] * 1.18, -0.1), 0.075)
        ax.text(0, 0.82, f"A1  {values[0]:+.3g}", transform=ax.get_xaxis_transform(),
                ha="center", fontsize=8.4)
        ax.text(1, 0.09, f"A2  {values[1]:+.6f}", transform=ax.get_xaxis_transform(),
                ha="center", fontsize=8.4)
    fig.suptitle("Layer A · controlled estimator-input mechanism", fontsize=13,
                 fontweight="bold")
    return fig


def figure_05(layer_b: dict[str, Any]) -> Figure:
    result = layer_b["B3_result"]
    b1, b2 = layer_b["B1_result"], layer_b["B2_result"]
    t0 = layer_b["diagnostic_events"][0]
    from experiments.simulation.layer_b_analysis import _pure_roll

    after = _pure_roll(np.asarray(t0["q_after_correction_wb"], dtype=float))
    truth = _pure_roll(np.asarray(t0["truth_q_wb"], dtype=float))
    if after is None or truth is None:
        raise ValueError("t0 roll cannot be reconstructed")
    e0 = after - truth
    terminal_change = result["terminal_roll_error"] - e0
    values = [result["S_P"], result["S_C"], terminal_change]
    fig, axes = plt.subplots(1, 2, figsize=(11.4, 4.8),
                             gridspec_kw={"width_ratios": [2.2, 1]}, layout="constrained")
    ax = axes[0]
    panel(ax, "a", "Signed net estimator roll-error budget")
    labels = ["Propagation  S_P", "Correction  S_C", "Net change  E_n - E_0"]
    y = np.arange(3)
    ax.barh(y, values, color=[IDEAL, ESTIMATED, "#ADB9B7"], height=0.54)
    ax.set_yticks(y, labels)
    ax.invert_yaxis()
    ax.axvline(0, color=TEXT, linewidth=0.7)
    ax.set_xlim(-2.3, 0.35)
    ax.set_xlabel("Signed roll-error change (rad)")
    ax.grid(axis="x", color=LIGHT, linewidth=0.45)
    ax.grid(axis="y", visible=False)
    for i, value in enumerate(values):
        if value >= 0:
            ax.text(0.045, i, f"{value:+.6f}", va="center", ha="left", fontsize=8.5)
        else:
            ax.text(value / 2, i, f"{value:+.6f}", va="center", ha="center",
                    fontsize=8.5, color="white" if i == 1 else TEXT)
    right = axes[1]
    panel(right, "b", "Frozen supporting checks")
    right.set_xlim(0, 1)
    right.set_ylim(0, 1)
    right.axis("off")
    right.text(
        0.05, 0.77,
        f"B-1   {b1['simultaneous_pass_count']} / {b1['eligible_count']} eligible",
        fontsize=10.2,
    )
    right.text(0.05, 0.60, f"B-2   {b2['prefix_violation_count']} prefix violations",
               fontsize=10.2)
    right.text(0.05, 0.43, f"R_C   {result['R_C']:.6f}", fontsize=10.2)
    right.text(0.05, 0.26, f"Closure   {result['closure_residual']:.1f} rad", fontsize=10.2)
    right.text(
        0.05, 0.08,
        "R_C compares two net budget terms.\n"
        "It is not a vehicle-trajectory causal fraction.",
        fontsize=8.4, color="#64747A", va="bottom",
    )
    fig.suptitle("Layer B · full-loop estimator roll-error budget", fontsize=13,
                 fontweight="bold")
    return fig


def save(fig: Figure, destination: Path, *, overwrite: bool) -> tuple[Path, Path]:
    svg = destination.with_suffix(".svg")
    png = destination.with_suffix(".png")
    if not overwrite and (svg.exists() or png.exists()):
        raise FileExistsError(f"figure output already exists: {destination}")
    fig.savefig(svg, format="svg", bbox_inches="tight", facecolor="white",
                transparent=False, metadata={"Date": None})
    # Matplotlib emits path-data lines with trailing spaces. Normalize those and
    # write CRLF so Windows Git checkout and fresh render have identical bytes.
    svg.write_bytes(
        b"\r\n".join(line.rstrip(b" \t\r") for line in svg.read_bytes().split(b"\n"))
    )
    fig.savefig(png, format="png", dpi=360, bbox_inches="tight", facecolor="white",
                transparent=False, metadata={"Software": "QuadControl-Lab Phase 3.7.10b"})
    plt.close(fig)
    return svg, png


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sibling = ROOT.parent
    parser.add_argument("--parent-dir", type=Path, default=sibling /
                        "QuadControl-Lab-v2-phase3-7-2-artifacts-cf13a88" /
                        "phase3-paired-attitude_step-f10822c4aecb")
    parser.add_argument("--layer-a-dir", type=Path, default=sibling /
                        "QuadControl-Lab-v2-layer-a-results-7652b18" /
                        "phase3-layer-a-6de46f1badbadf8e")
    parser.add_argument("--layer-b-dir", type=Path, default=sibling /
                        "QuadControl-Lab-v2-layer-b-results-e065ac7" /
                        "phase3-layer-b-6f94328e3370c73d")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/figures/final")
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()
    ideal, estimated, layer_a, layer_b = load_verified(
        args.parent_dir, args.layer_a_dir, args.layer_b_dir,
    )
    print("FIGURE_SOURCE_AUDIT figure_01 frozen protocols")
    print("FIGURE_SOURCE_AUDIT figure_02 P-I/P-E")
    print("FIGURE_SOURCE_AUDIT figure_03 P-I/P-E")
    print("FIGURE_SOURCE_AUDIT figure_04 A-1/A-2/A-X")
    print("FIGURE_SOURCE_AUDIT figure_05 B-D/B-X")
    if args.audit_only:
        return
    if not args.overwrite and any(
        (args.output / name).with_suffix(ext).exists()
        for name in FIGURES for ext in (".svg", ".png")
    ):
        raise FileExistsError("one or more final figure outputs already exist")
    args.output.mkdir(parents=True, exist_ok=True)
    style()
    renderers = (
        lambda: figure_01(),
        lambda: figure_02(ideal, estimated),
        lambda: figure_03(ideal, estimated),
        lambda: figure_04(layer_a),
        lambda: figure_05(layer_b),
    )
    for name, render in zip(FIGURES, renderers, strict=True):
        svg, png = save(render(), args.output / name, overwrite=args.overwrite)
        print(f"OUTPUT {name} svg_sha256={sha256(svg)} png_sha256={sha256(png)}")


if __name__ == "__main__":
    main()
