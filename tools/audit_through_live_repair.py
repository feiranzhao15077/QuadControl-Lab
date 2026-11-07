"""Supplemental re-audit of unchanged flights after the fault-summary parser repair."""

import argparse
import hashlib
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_through_live import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_live_audit_v2.json"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    spec = read(SPEC)
    original = Path(spec["original_experiment"])
    assert sha(original / "protocol.json") == spec["original_protocol_sha256"]
    assert sha(original / "result.json") == spec["original_result_sha256"]
    snapshot = read(original / "source.json")
    with zipfile.ZipFile(original / "source.zip") as archive:
        for name, digest in snapshot["source_sha256"].items():
            assert hashlib.sha256(archive.read(name)).hexdigest() == digest
            if name == "tools/audit_through_live.py":
                assert sha(ROOT / name) == spec["replacement_auditor_sha256"]
            else:
                assert sha(ROOT / name) == digest, name
    for path, digest in spec["raw_files_sha256"].items():
        assert sha(Path(path)) == digest
    output = args.output_root / ("through-live-audit-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results = []
    try:
        for role in read(original / "protocol.json")["roles"]:
            (path,) = (original / role / "flight").glob("*/manifest.json")
            result = audit(path, read(original / "protocol.json"), role)
            results.append({"role": role, **result})
            write(output / (role + ".json"), result)
            print(json.dumps(results[-1]), flush=True)
        for path, digest in spec["raw_files_sha256"].items():
            assert sha(Path(path)) == digest
        source_check(output)
        write(output / "result.json", {"status": "PASS_SUPPLEMENTAL_AUDIT_ONLY",
                                        "results": results, "new_flights": 0,
                                        "original_matrix_status":
                                            read(original / "result.json")["status"],
                                        "unchanged_recorded_data": True})
    except BaseException:
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        write(output / "result.json", {"status": "FAIL", "completed": results})
        raise


if __name__ == "__main__":
    main()
