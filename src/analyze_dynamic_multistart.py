"""Analyze only the two justified follow-up flights, preserving earlier analysis."""
import hashlib
import json
from pathlib import Path

from analyze_dynamic_allocation import analyze_case
from analyze_passive import differences, read_json, write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/dynamic_multistart_highJ_v1"
OUT = ROOT / "runs/dynamic_multistart_highJ_analysis_v1"


def main():
    assert read_json(DATA / "manifest.json")["status"] == "completed"
    OUT.mkdir(exist_ok=False)
    rows, audits, comparisons = [], [], []
    for summary in read_json(DATA / "summary.json"):
        folder = DATA / summary["id"]
        row, audit = analyze_case(folder, summary)
        calls = [json.loads(l) for l in (folder / "allocation.jsonl").read_text().splitlines()]
        row["nonwarm_seed_selected"] = sum(r["selected_seed"] != 0 for r in calls)
        row["trial_solves"] = sum(len(r["trials"]) for r in calls)
        row["unsuccessful_trial_solves"] = sum(not t["success"] for r in calls for t in r["trials"])
        rows.append(row)
        audits.append(audit)
        compare = differences(ROOT / "runs/dynamic_allocation_v1" / summary["id"] / "physics.npz", folder / "physics.npz")
        compare["id"] = summary["id"]
        comparisons.append(compare)
    write_json(OUT / "summary.json", rows)
    write_json(OUT / "validation.json", dict(audits=audits, all_passed=all(all(a["checks"].values()) for a in audits)))
    write_json(OUT / "single_vs_multi.json", comparisons)
    files = [p for p in DATA.rglob("*") if p.is_file()] + [Path(__file__)]
    write_json(OUT / "provenance.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
    print(json.dumps(dict(rows=rows, comparisons=comparisons), indent=2))


if __name__ == "__main__":
    main()
