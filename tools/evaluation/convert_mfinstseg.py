#!/usr/bin/env python3
"""Convert original full-class MFInstSeg JSON labels, preserving source face order."""
import argparse
import json
from pathlib import Path
from evaluate_features import require, load

STOCK = 24


def convert(data, expected_case=None):
    require(isinstance(data, list) and len(data) == 1 and isinstance(data[0], list)
            and len(data[0]) == 2, "expected exactly one MFInstSeg sample")
    case, labels = data[0]
    require(isinstance(case, str) and bool(case) and isinstance(labels, dict), "invalid sample")
    require(expected_case is None or expected_case == case, "case ID mismatch")
    seg, inst, bottom = (labels[k] for k in ("seg", "inst", "bottom"))
    require(isinstance(seg, dict) and isinstance(bottom, dict) and isinstance(inst, list),
            "invalid label containers")
    n = len(seg)
    keys = {str(i) for i in range(n)}
    require(n > 0 and set(seg) == set(bottom) == keys and len(inst) == n,
            "incomplete or noncontiguous face labels")
    classes = [seg[str(i)] for i in range(n)]
    bottoms = [bottom[str(i)] for i in range(n)]
    require(all(type(v) is int and 0 <= v <= STOCK for v in classes),
            "invalid original semantic class")
    require(all(type(v) is int and v in (0, 1) for v in bottoms), "invalid bottom label")
    rows = []
    for i, row in enumerate(inst):
        require(isinstance(row, list) and len(row) == n and
                all(type(v) is int and v in (0, 1) for v in row), "invalid binary matrix")
        members = frozenset(j for j, v in enumerate(row) if v)
        if classes[i] == STOCK:
            require(not members and bottoms[i] == 0, "stock face has feature or bottom label")
        else:
            require(i in members, "feature face lacks instance diagonal")
        rows.append(members)
    # Every instance is a disjoint equivalence class (clique). Reject
    # asymmetric, overlapping, or non-transitive labels, never repair them.
    groups = []
    seen = set()
    for i, members in enumerate(rows):
        if not members or i in seen:
            continue
        require(not (seen & members) and all(rows[j] == members for j in members),
                "ambiguous or inconsistent instance matrix")
        require(all(classes[j] == classes[i] for j in members),
                "instance spans multiple semantic classes")
        seen.update(members)
        groups.append(dict(id=len(groups), family=f"mfinstseg:{classes[i]:02d}",
                           class_id=classes[i], faces=sorted(members),
                           bottom=sorted(j for j in members if bottoms[j])))
    require(seen == {i for i, c in enumerate(classes) if c != STOCK},
            "unassigned feature faces")
    return dict(schema="drafton.feature-truth.v1", case_id=case, face_ids=list(range(n)),
                dataset="MFInstSeg", label_space="original-25", instances=groups,
                stock_faces=[i for i,c in enumerate(classes) if c == STOCK],
                bottom_faces=[i for i,v in enumerate(bottoms) if v])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("labels", type=Path)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    truth = convert(load(args.labels), args.labels.stem)
    args.output.write_text(json.dumps(truth, ensure_ascii=False, indent=2, allow_nan=False),
                           encoding="utf-8")


if __name__ == "__main__":
    main()
