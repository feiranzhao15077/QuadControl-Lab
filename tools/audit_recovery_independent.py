"""Audit held-out recovery cases with the frozen revision evidence checks."""

import argparse
import json
from pathlib import Path

from navigation.recovery_independent import configuration, specification_path
from tools.audit_recovery_revision import audit as revision_audit


def audit(path):
    result = revision_audit(path, configure=configuration, protocol_path=specification_path)
    assert result["prefix_intervals_compared"] == 0
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = audit(args.manifest)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
