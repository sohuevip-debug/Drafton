#!/usr/bin/env python3
"""Prepare an end-to-end MFInstSeg evaluation run from generator outputs.

Run after applying the AAGNet generator patch and generating samples:
  python tools/evaluation/prepare_mfinstseg_batch.py DATASET_DIR
Then run Drafton's --evaluate-batch against DATASET_DIR/generation-plan.json.
"""
import argparse
import json
from pathlib import Path

from convert_mfinstseg import convert


def prepare(dataset: Path, class_map_path=None) -> dict:
    dataset = dataset.resolve()
    plan_path = dataset / "generation-plan.json"
    if not plan_path.is_file():
        raise ValueError(f"missing generator plan: {plan_path}")
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    cases = plan.get("cases")
    if not isinstance(cases, list) or not cases:
        raise ValueError("generation plan has no cases")

    ids = []
    seen = set()
    for row in cases:
        case_id = row.get("case_id") if isinstance(row, dict) else None
        if not isinstance(case_id, str) or not case_id or any(
            not (c.isascii() and (c.isalnum() or c in "-_")) for c in case_id
        ):
            raise ValueError("invalid case_id in generation plan")
        if case_id.lower() in seen:
            raise ValueError(f"duplicate case_id: {case_id}")
        seen.add(case_id.lower())
        ids.append(case_id)

    truth_dir = dataset / "truth"
    truth_dir.mkdir(parents=True, exist_ok=True)
    converted = 0
    missing = []
    invalid = []
    for case_id in ids:
        source = dataset / "labels" / f"{case_id}.json"
        target = truth_dir / f"{case_id}.json"
        if target.exists():
            target.unlink()
        if not source.is_file():
            missing.append(case_id)
            continue
        try:
            truth = convert(json.loads(source.read_text(encoding="utf-8-sig")), case_id)
            target.write_text(json.dumps(truth, ensure_ascii=False, indent=2, allow_nan=False),
                              encoding="utf-8")
            converted += 1
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            invalid.append({"case_id": case_id, "error": str(error)})

    class_map = {}
    if class_map_path is not None:
        class_map = json.loads(class_map_path.read_text(encoding="utf-8"))
        if not isinstance(class_map, dict) or any(
            not isinstance(k, str) or not isinstance(v, str) for k, v in class_map.items()
        ):
            raise ValueError("class map must be a JSON object of string-to-string mappings")
        valid_truth_families = {f"mfinstseg:{index:02d}" for index in range(24)}
        if any(value not in valid_truth_families for value in class_map.values()):
            raise ValueError("class map targets must be original MFInstSeg families mfinstseg:00..23")

    manifest = {
        "batch_plan": "generation-plan.json",
        "truth_dir": "truth",
        "class_map": class_map,
    }
    manifest_path = dataset / "evaluation-manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                             encoding="utf-8")
    return {
        "planned_cases": len(ids),
        "truth_converted": converted,
        "missing_label_files": missing,
        "invalid_label_files": invalid,
        "manifest": str(manifest_path),
        "batch_plan": str(plan_path),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--class-map", type=Path,
                        help="JSON mapping from Drafton native feature families to MFInstSeg families")
    args = parser.parse_args()
    result = prepare(args.dataset, args.class_map)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
