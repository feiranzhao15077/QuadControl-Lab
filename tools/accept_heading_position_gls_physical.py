"""Run the separately frozen correlated-initializer physical holdout once."""

import argparse
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_position_holdout import run

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(
        parser.parse_args().output_root,
        spec_path=ROOT / "configs/autonomy/heading_position_gls_physical_v1.json",
    )
