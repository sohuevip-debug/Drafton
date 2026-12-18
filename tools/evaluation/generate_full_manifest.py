"""Generate the full three-format regression manifest from the rvm corpus.

Usage:
    python tools/evaluation/generate_full_manifest.py \
        --rvm D:/navifuse/rvm \
        --output tools/evaluation/manifests/full.json \
        --manifest-dir tools/evaluation/manifests

Every STEP/STP, Inventor IPT/IAM and SolidWorks SLDPRT/SLDASM file below the
corpus root becomes one case. Paths in the manifest are relative to the
manifest directory, matching the Drafton --evaluate-batch contract.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

EXTENSIONS = {
    ".step": "step",
    ".stp": "step",
    ".ipt": "inv",
    ".iam": "inv",
    ".sldprt": "sw",
    ".sldasm": "sw",
}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rvm", type=Path, default=Path("D:/navifuse/rvm"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--manifest-dir", type=Path, required=True)
    args = parser.parse_args()

    counter = {"step": 0, "inv": 0, "sw": 0}
    cases = []
    for path in sorted(args.rvm.rglob("*")):
        if not path.is_file():
            continue
        family = EXTENSIONS.get(path.suffix.lower())
        if family is None:
            continue
        counter[family] += 1
        relative = os.path.relpath(path, args.manifest_dir.resolve()).replace("\\", "/")
        if not relative.startswith("../"):
            relative = "./" + relative
        cases.append(
            {
                "case_id": f"{family}-{counter[family]:04d}",
                "path": relative,
                "source_format": family,
                "source_file": path.name,
            }
        )

    payload = {
        "schema": "drafton.regression-manifest.v1",
        "tier": "full",
        "counts": dict(counter),
        "cases": cases,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"generated {len(cases)} cases: {dict(counter)} -> {args.output}")


if __name__ == "__main__":
    main()
