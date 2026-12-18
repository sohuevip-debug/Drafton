#!/usr/bin/env python3
"""Prepare and validate an end-to-end MFInstSeg evaluation batch."""
import argparse
import json
import math
from pathlib import Path

from convert_mfinstseg import convert


def _planned_path(dataset: Path, raw_path, field: str, case_id: str) -> Path:
    if not isinstance(raw_path, str) or not raw_path:
        raise ValueError(f"{field} path missing for {case_id}")
    relative = Path(raw_path)
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(f"{field} path escapes dataset directory for {case_id}")
    resolved = (dataset / relative).resolve()
    if dataset != resolved and dataset not in resolved.parents:
        raise ValueError(f"{field} path escapes dataset directory for {case_id}")
    return resolved


def validate_signatures(data, case_id: str, expected_faces: int) -> None:
    if not isinstance(data, dict):
        raise ValueError("signature sidecar must be a JSON object")
    if data.get("schema") != "drafton.label-face-signatures.v1":
        raise ValueError("unsupported signature schema")
    if data.get("case_id") != case_id or data.get("units") != "mm":
        raise ValueError("signature case ID or units mismatch")
    faces = data.get("faces")
    if not isinstance(faces, list) or len(faces) != expected_faces or not faces:
        raise ValueError("signature face count does not match source labels")

    adjacency = []
    for index, face in enumerate(faces):
        if not isinstance(face, dict) or type(face.get("face_id")) is not int or face["face_id"] != index:
            raise ValueError(f"signature face IDs must be contiguous at {index}")
        area = face.get("area_mm2")
        center = face.get("center_mm")
        if type(area) not in (int, float) or not math.isfinite(area) or area <= 0:
            raise ValueError(f"invalid signature area at face {index}")
        if not isinstance(center, list) or len(center) != 3 or any(
            type(value) not in (int, float) or not math.isfinite(value) for value in center
        ):
            raise ValueError(f"invalid signature center at face {index}")
        if not isinstance(face.get("surface_kind"), str) or not face["surface_kind"]:
            raise ValueError(f"invalid surface kind at face {index}")
        edge_count = face.get("edge_count")
        if type(edge_count) is not int or edge_count <= 0:
            raise ValueError(f"invalid edge count at face {index}")
        neighbours = face.get("neighbours")
        if not isinstance(neighbours, list):
            raise ValueError(f"invalid neighbours at face {index}")
        row = {}
        for pair in neighbours:
            if not isinstance(pair, list) or len(pair) != 2:
                raise ValueError(f"invalid neighbour pair at face {index}")
            neighbour, shared_edges = pair
            if type(neighbour) is not int or not 0 <= neighbour < expected_faces or neighbour == index:
                raise ValueError(f"invalid neighbour face ID at face {index}")
            if type(shared_edges) is not int or shared_edges <= 0 or neighbour in row:
                raise ValueError(f"invalid shared-edge count at face {index}")
            row[neighbour] = shared_edges
        if sum(row.values()) > edge_count:
            raise ValueError(f"shared-edge incidence exceeds edge count at face {index}")
        adjacency.append(row)

    for face_id, row in enumerate(adjacency):
        for neighbour, shared_edges in row.items():
            if adjacency[neighbour].get(face_id) != shared_edges:
                raise ValueError(f"asymmetric neighbour relation between faces {face_id} and {neighbour}")


def prepare(dataset: Path, class_map_path=None) -> dict:
    dataset = dataset.resolve()
    plan_path = dataset / "generation-plan.json"
    if not plan_path.is_file():
        raise ValueError(f"missing generator plan: {plan_path}")
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    cases = plan.get("cases")
    if not isinstance(cases, list) or not cases:
        raise ValueError("generation plan has no cases")

    rows = []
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
        rows.append((case_id, row))

    truth_dir = dataset / "truth"
    truth_dir.mkdir(parents=True, exist_ok=True)
    converted = 0
    missing_labels = []
    invalid_labels = []
    missing_steps = []
    missing_signatures = []
    invalid_signatures = []
    complete_triplets = 0
    complete_triplet_case_ids = []

    for case_id, row in rows:
        target = truth_dir / f"{case_id}.json"
        if target.exists():
            target.unlink()

        step_path = _planned_path(dataset, row.get("step"), "STEP", case_id)
        signature_path = _planned_path(dataset, row.get("face_signatures"),
                                        "signature", case_id)
        label_path = _planned_path(dataset, f"labels/{case_id}.json", "label", case_id)

        if not step_path.is_file() or step_path.stat().st_size == 0:
            missing_steps.append(case_id)
        if not signature_path.is_file():
            missing_signatures.append(case_id)
        if not label_path.is_file():
            missing_labels.append(case_id)
            continue

        try:
            truth = convert(json.loads(label_path.read_text(encoding="utf-8-sig")), case_id)
            target.write_text(json.dumps(truth, ensure_ascii=False, indent=2, allow_nan=False),
                              encoding="utf-8")
            converted += 1
        except (ValueError, KeyError, TypeError, OverflowError, json.JSONDecodeError) as error:
            invalid_labels.append({"case_id": case_id, "error": str(error)})
            continue

        if signature_path.is_file():
            try:
                validate_signatures(
                    json.loads(signature_path.read_text(encoding="utf-8-sig")),
                    case_id, len(truth["face_ids"])
                )
            except (ValueError, KeyError, TypeError, OverflowError, json.JSONDecodeError) as error:
                invalid_signatures.append({"case_id": case_id, "error": str(error)})
                continue
            if step_path.is_file() and step_path.stat().st_size > 0:
                complete_triplets += 1
                complete_triplet_case_ids.append(case_id)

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
    result = {
        "planned_cases": len(rows),
        "truth_converted": converted,
        "complete_triplets": complete_triplets,
        "complete_triplet_rate": complete_triplets / len(rows),
        "complete_triplet_case_ids": complete_triplet_case_ids,
        "planned_case_ids": [case_id for case_id, _ in rows],
        "missing_step_files": missing_steps,
        "missing_label_files": missing_labels,
        "invalid_label_files": invalid_labels,
        "missing_signature_files": missing_signatures,
        "invalid_signature_files": invalid_signatures,
        "manifest": str(manifest_path),
        "batch_plan": str(plan_path),
        "preparation_report": str(dataset / "preparation-report.json"),
    }
    (dataset / "preparation-report.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8"
    )
    return result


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
