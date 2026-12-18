#!/usr/bin/env python3
"""Evaluate definition-local Drafton inventory against explicitly aligned truth."""
import argparse
from collections import defaultdict, deque
from fractions import Fraction
import json
from pathlib import Path


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def face_set(values):
    require(isinstance(values, list) and all(type(x) is int and x >= 0 for x in values),
            "face IDs must be nonnegative integers")
    require(len(set(values)) == len(values) and values, "empty or duplicate face set")
    return set(values)


def metrics(tp, fp, fn):
    return dict(tp=tp, fp=fp, fn=fn,
                precision=tp / (tp + fp) if tp + fp else None,
                recall=tp / (tp + fn) if tp + fn else None,
                f1=2 * tp / (2 * tp + fp + fn) if 2 * tp + fp + fn else None)


def match(pred, truth, threshold):
    # Maximum cardinality bipartite matching, deterministic IoU-first traversal.
    # Not maximum-total-IoU assignment. No duplicate predictions can reuse truth.
    adj = []
    for p in pred:
        choices = []
        for j, t in enumerate(truth):
            if p["family"] != t["family"]:
                continue
            iou = Fraction(len(p["faces"] & t["faces"]), len(p["faces"] | t["faces"]))
            if iou >= threshold:
                choices.append((j, iou))
        adj.append(sorted(choices, key=lambda x: (-x[1], x[0])))
    right = {}
    left = {}
    for start in range(len(pred)):
        queue, visited, prev = deque([start]), {start}, {}
        end = None
        while queue and end is None:
            i = queue.popleft()
            for j, _ in adj[i]:
                if j in prev:
                    continue
                prev[j] = i
                if j not in right:
                    end = j
                    break
                k = right[j]
                if k not in visited:
                    visited.add(k)
                    queue.append(k)
        while end is not None:
            i = prev[end]
            old = left.get(i)
            left[i] = end
            right[end] = i
            end = old
    return [(i, j, float(dict(adj[i])[j])) for i, j in sorted(left.items())]


def binary_scores(pred, truth, universe_size):
    tp, fp, fn = len(pred & truth), len(pred - truth), len(truth - pred)
    union = tp + fp + fn
    return dict(**metrics(tp, fp, fn), iou=tp / union if union else None,
                tn=universe_size-union, total=universe_size,
                accuracy=(universe_size-fp-fn)/universe_size if universe_size else None)


def optional_faces(values, universe):
    if values == []:
        return set()
    f = face_set(values)
    require(f <= universe, "bottom outside owned face set")
    return f


def evaluate(inventory, truth, alignment, class_map, mode, threshold, allow_incomplete=False):
    require(inventory["schema"] == "drafton.feature-inventory.v1", "unsupported inventory schema")
    require(truth["schema"] == "drafton.feature-truth.v1", "unsupported truth schema")
    require(alignment["schema"] == "drafton.face-alignment.v1", "unsupported alignment schema")
    require(inventory["geometry_id"] == alignment["geometry_id"], "geometry mismatch")
    require(truth["case_id"] == alignment["case_id"], "case mismatch")
    if "case_id" in inventory:
        require(inventory["case_id"] == truth["case_id"], "inventory case mismatch")
    # Dataset scoring needs geometry-verified evidence bound to this inventory.
    # A complete ID bijection alone cannot establish that the faces correspond.
    dataset = truth.get("dataset") == "MFInstSeg" or truth.get("label_space") == "original-25"
    if dataset or inventory.get("dataset_face_alignment_verified") is True:
        require(inventory.get("dataset_face_alignment_verified") is True,
                "dataset face alignment is not verified")
        require(inventory.get("case_id") == truth["case_id"], "dataset inventory case mismatch")
        require(alignment.get("method") == "independent_geometry_and_shared_edge_adjacency"
                and inventory.get("dataset_face_alignment") == alignment,
                "alignment does not match verified inventory evidence")
    complete = inventory["complete"] is True and inventory.get("batch_case_complete", True) is True
    require(complete or allow_incomplete, "incomplete inventory; use explicit override for diagnostics")
    source = face_set([v["id"] for v in inventory["faces"]])
    target = face_set(truth["face_ids"])
    rows = alignment["pairs"]
    require(all(isinstance(p, list) and len(p) == 2 and all(type(x) is int for x in p) for p in rows),
            "invalid face alignment pair")
    require(len(rows) == len(source) == len(target) and {p[0] for p in rows} == source
            and {p[1] for p in rows} == target, "face alignment must be a complete bijection")
    mapping = dict(rows)
    pred, actual = [], []
    excluded = defaultdict(int)
    for v in inventory["instances"]:
        f = face_set(v["faces"])
        require(f <= source, "prediction outside source face universe")
        if mode == "primary" and (v["disposition"] != "primary" or v["grade"] != "candidate"):
            excluded[v["grade"] + "/" + v["disposition"]] += 1
            continue
        family = class_map.get(v["family"], "unmapped:" + v["family"])
        require(isinstance(family, str) and family, "invalid mapped class")
        bottom = optional_faces(v.get("bottom", []), f)
        pred.append(dict(id=v["id"], family=family, faces={mapping[i] for i in f},
                         bottom={mapping[i] for i in bottom}))
    for t in truth["instances"]:
        f = face_set(t["faces"])
        require(f <= target, "truth outside target face universe")
        require(isinstance(t["family"], str) and t["family"], "invalid truth class")
        actual.append(dict(id=t["id"], family=t["family"], faces=f,
                           bottom=optional_faces(t.get("bottom", []), f)))
    for rows in (pred, actual):
        require(len({r["id"] for r in rows}) == len(rows), "duplicate instance ID")
    hits = match(pred, actual, threshold)
    pi, ti = {i for i, _, _ in hits}, {j for _, j, _ in hits}
    classes = sorted({r["family"] for r in pred + actual})
    per_class = {}
    for c in classes:
        tp = sum(pred[i]["family"] == c for i, _, _ in hits)
        np = sum(r["family"] == c for r in pred)
        nt = sum(r["family"] == c for r in actual)
        pf = set().union(*(r["faces"] for r in pred if r["family"] == c))
        tf = set().union(*(r["faces"] for r in actual if r["family"] == c))
        per_class[c] = dict(**metrics(tp, np-tp, nt-tp),
                            face_intersection=len(pf & tf), face_union=len(pf | tf),
                            face_iou=len(pf & tf)/len(pf | tf) if pf | tf else None)
    # Bottom scores are only available when the truth explicitly supplies
    # complete bottom annotation. Unmatched predictions also count.
    bottom_scores = None
    if "bottom_faces" in truth:
        tb = optional_faces(truth["bottom_faces"], target)
        require(tb == set().union(*(r["bottom"] for r in actual)), "inconsistent truth bottom labels")
        pb = set().union(*(r["bottom"] for r in pred))
        bottom_scores = binary_scores(pb, tb, len(target))
    # MFInstSeg has a single semantic label per face. Treat ambiguous
    # predicted classes as incorrect, never choose one using truth.
    semantic = None
    if "stock_faces" in truth:
        stock = optional_faces(truth["stock_faces"], target)
        expected = {i: "stock" for i in stock}
        for r in actual:
            for i in r["faces"]:
                require(i not in expected, "overlapping semantic truth")
                expected[i] = r["family"]
        require(set(expected) == target, "incomplete semantic truth")
        claimed = defaultdict(set)
        for r in pred:
            require(r["family"] != "stock", "feature prediction cannot map to stock")
            for i in r["faces"]:
                claimed[i].add(r["family"])
        chosen = {i: (next(iter(claimed[i])) if len(claimed[i]) == 1 else
                      "ambiguous" if claimed[i] else "stock") for i in target}
        confusion = defaultdict(lambda: defaultdict(int))
        for i in target:
            confusion[expected[i]][chosen[i]] += 1
        semantic = dict(correct=sum(chosen[i] == expected[i] for i in target), total=len(target),
                        accuracy=sum(chosen[i] == expected[i] for i in target)/len(target),
                        ambiguous=sum(v == "ambiguous" for v in chosen.values()),
                        confusion={k:dict(v) for k,v in sorted(confusion.items())})
    return dict(case_id=truth["case_id"], mode=mode, complete=complete,
                bottom=bottom_scores, semantic=semantic,
                threshold=float(threshold), excluded=dict(excluded),
                overall=metrics(len(hits), len(pred)-len(hits), len(actual)-len(hits)),
                per_class=per_class,
                matches=[dict(prediction=pred[i]["id"], truth=actual[j]["id"], iou=s) for i,j,s in hits],
                false_positives=[dict(id=r["id"], family=r["family"], faces=sorted(r["faces"])) for i,r in enumerate(pred) if i not in pi],
                false_negatives=[dict(id=r["id"], family=r["family"], faces=sorted(r["faces"])) for j,r in enumerate(actual) if j not in ti])


def evaluate_batch_report(batch, batch_dir, plan, truth_dir, class_map, mode, threshold):
    """Score verified cases and report sample- and face-level alignment coverage."""
    require(batch.get("schema") == "drafton.batch-recognition.v1", "unsupported batch schema")
    planned = plan.get("cases")
    require(isinstance(planned, list) and planned, "empty batch plan")
    ids = [row["case_id"] for row in planned]
    require(all(isinstance(i, str) and i and all(c.isascii() and (c.isalnum() or c in "-_") for c in i)
                for i in ids), "invalid planned case ID")
    require(len({i.lower() for i in ids}) == len(ids), "duplicate planned cases")
    rows = batch.get("cases")
    require(isinstance(rows, list), "invalid batch rows")
    by_id = {row["case_id"]: row for row in rows}
    require(len(by_id) == len(rows) and set(by_id) <= set(ids), "duplicate or unexpected batch cases")

    reports, failures, mapping_failures = [], [], []
    mapping_success_cases = 0
    mapped_label_faces = 0
    total_label_faces = 0
    face_count_known_cases = 0
    for case in planned:
        case_id = case["case_id"]
        truth_path = truth_dir / (case_id + ".json")
        signature_name = case.get("face_signatures")
        signature_path = batch_dir.parent / signature_name if isinstance(signature_name, str) else batch_dir.parent / "__missing_signature__"
        face_count = None
        try:
            if truth_path.is_file():
                candidate_truth = load(truth_path)
                if candidate_truth.get("case_id") == case_id:
                    face_ids = candidate_truth.get("face_ids")
                    if isinstance(face_ids, list) and all(type(value) is int for value in face_ids):
                        face_count = len(face_ids)
            if face_count is None and signature_path.is_file():
                signatures = load(signature_path)
                if signatures.get("case_id") == case_id and isinstance(signatures.get("faces"), list):
                    face_count = len(signatures["faces"])
        except (ValueError, KeyError, TypeError, OSError):
            face_count = None
        if face_count is not None and face_count > 0:
            face_count_known_cases += 1
            total_label_faces += face_count

        row = by_id.get(case_id)
        mapping_ok = False
        mapping_error = "missing batch result"
        try:
            require(row is not None, "missing batch result")
            require(row.get("dataset_face_alignment_verified") is True,
                    row.get("alignment_error") or row.get("error") or "independent face alignment not verified")
            require(row.get("inventory") == case_id + ".inventory.json"
                    and row.get("alignment") == case_id + ".alignment.json", "unexpected batch artifact name")
            inv = load(batch_dir / row["inventory"])
            truth = load(truth_path)
            alignment = load(batch_dir / row["alignment"])
            require(truth.get("case_id") == case_id and inv.get("case_id") == case_id,
                    "batch case identity mismatch")
            require(truth.get("dataset") == "MFInstSeg", "expected MFInstSeg truth")
            source = face_set([value["id"] for value in inv["faces"]])
            target = face_set(truth["face_ids"])
            pairs = alignment.get("pairs")
            require(alignment.get("method") == "independent_geometry_and_shared_edge_adjacency",
                    "alignment method is not independently geometry-verified")
            require(inv.get("dataset_face_alignment") == alignment,
                    "alignment sidecar is not bound to inventory evidence")
            require(isinstance(pairs, list)
                    and all(isinstance(pair, list) and len(pair) == 2
                            and all(type(value) is int for value in pair) for pair in pairs),
                    "invalid face alignment pairs")
            require(len(pairs) == len(source) == len(target)
                    and {pair[0] for pair in pairs} == source
                    and {pair[1] for pair in pairs} == target
                    and len({pair[0] for pair in pairs}) == len(pairs)
                    and len({pair[1] for pair in pairs}) == len(pairs),
                    "independent face mapping is not a complete bijection")
            mapping_ok = True
            mapping_error = None
            reports.append(evaluate(inv, truth, alignment, class_map, mode, threshold))
        except (ValueError, KeyError, TypeError, OSError) as error:
            mapping_error = str(error)
            failures.append(dict(case_id=case_id, error=mapping_error))
        if mapping_ok:
            mapping_success_cases += 1
            mapped_label_faces += len(target)
        else:
            mapping_failures.append(dict(case_id=case_id, error=mapping_error))

    planned_count = len(ids)
    preparation_path = batch_dir.parent / "preparation-report.json"
    preparation = load(preparation_path) if preparation_path.is_file() else {}
    coverage = dict(
        planned_cases=planned_count,
        complete_triplet_cases=preparation.get("complete_triplets"),
        complete_triplet_rate=preparation.get("complete_triplet_rate"),
        complete_triplet_case_ids=preparation.get("complete_triplet_case_ids", []),
        triplet_case_ids_match_plan=(set(preparation.get("planned_case_ids", [])) == set(ids) and set(preparation.get("complete_triplet_case_ids", [])) == set(ids)),
        scored_cases=len(reports),
        failed_cases=len(failures),
        fraction=len(reports)/planned_count,
        full_coverage=not failures and batch.get("all_complete") is True,
        face_mapping_success_cases=mapping_success_cases,
        face_mapping_success_rate=mapping_success_cases/planned_count,
        label_faces_total=total_label_faces,
        label_faces_mapped=mapped_label_faces,
        face_mapping_coverage=(mapped_label_faces/total_label_faces if total_label_faces else None),
        face_mapping_full_coverage=(mapping_success_cases == planned_count and face_count_known_cases == planned_count and mapped_label_faces == total_label_faces and total_label_faces > 0),
        face_count_known_cases=face_count_known_cases,
        face_count_unknown_cases=planned_count-face_count_known_cases,
        mapping_failures=mapping_failures,
        failures=failures,
    )
    return reports, coverage


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("--mode", choices=["raw", "primary"], default="primary")
    p.add_argument("--iou", type=Fraction, default=Fraction(1, 2))
    p.add_argument("--allow-incomplete", action="store_true")
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--batch-report", type=Path, help="Rust batch-report.json; manifest must specify batch_plan and truth_dir")
    args = p.parse_args()
    require(0 < args.iou <= 1, "IoU threshold must be in (0,1]")
    doc = load(args.manifest)
    base = args.manifest.parent
    reports = []
    coverage = None
    if args.batch_report:
        require(not args.allow_incomplete, "batch coverage mode does not permit incomplete scoring")
        reports, coverage = evaluate_batch_report(
            load(args.batch_report), args.batch_report.parent, load(base/doc["batch_plan"]),
            base/doc["truth_dir"], doc["class_map"], args.mode, args.iou)
    else:
        for case in doc["cases"]:
            reports.append(evaluate(load(base/case["inventory"]), load(base/case["truth"]),
                                    load(base/case["alignment"]), doc["class_map"], args.mode,
                                    args.iou, args.allow_incomplete))
        require(reports and len({r["case_id"] for r in reports}) == len(reports), "empty or duplicate evaluation cases")
    counts = [sum(r["overall"][k] for r in reports) for k in ("tp","fp","fn")]
    aggregate = {}
    for name in ("bottom", "semantic"):
        rows = [r[name] for r in reports if r[name] is not None]
        if not rows:
            aggregate[name] = None
        elif name == "bottom":
            tp, fp, fn, tn = (sum(r[k] for r in rows) for k in ("tp","fp","fn","tn"))
            total = tp+fp+fn+tn
            aggregate[name] = dict(**metrics(tp,fp,fn), tn=tn, total=total,
                iou=tp/(tp+fp+fn) if tp+fp+fn else None,
                accuracy=(tp+tn)/total if total else None, annotated_cases=len(rows))
        else:
            correct, total, ambiguous = (sum(r[k] for r in rows) for k in ("correct","total","ambiguous"))
            confusion = defaultdict(lambda: defaultdict(int))
            for row in rows:
                for expected, counts_by_prediction in row["confusion"].items():
                    for prediction, count in counts_by_prediction.items():
                        confusion[expected][prediction] += count
            aggregate[name] = dict(correct=correct,total=total,ambiguous=ambiguous,
                accuracy=correct/total if total else None, annotated_cases=len(rows),
                confusion={k:dict(v) for k,v in sorted(confusion.items())})
    per_class = {}
    for family in sorted({c for r in reports for c in r["per_class"]}):
        rows = [r["per_class"][family] for r in reports if family in r["per_class"]]
        tp, fp, fn, intersection, union = (
            sum(row[k] for row in rows)
            for k in ("tp", "fp", "fn", "face_intersection", "face_union"))
        per_class[family] = dict(**metrics(tp, fp, fn),
                                 face_intersection=intersection, face_union=union,
                                 face_iou=intersection/union if union else None,
                                 represented_cases=len(rows))
    sample_count_pass = coverage is not None and coverage.get("planned_cases") == 100
    triplets_complete = coverage is not None and coverage.get("complete_triplet_cases") == 100 and coverage.get("triplet_case_ids_match_plan") is True
    mapping_complete = coverage is not None and coverage.get("face_mapping_full_coverage") is True
    result = dict(schema="drafton.feature-evaluation.v1", mode=args.mode,
                  per_class=per_class, evaluated_cases=len(reports),
                  bottom=aggregate["bottom"], semantic=aggregate["semantic"],
                  threshold=float(args.iou), all_complete=all(r["complete"] for r in reports),
                  overall=metrics(*counts), cases=reports, coverage=coverage,
                  acceptance_ready=(sample_count_pass and triplets_complete and mapping_complete),
                  acceptance_gate=dict(required_samples=100,
                                       planned_samples=coverage.get("planned_cases") if coverage else None,
                                       sample_count_pass=sample_count_pass,
                                       triplets_pass=triplets_complete,
                                       independent_face_mapping_pass=mapping_complete,
                                       accuracy_gate_separate=True))
    if coverage is not None:
        result["all_complete"] = coverage["full_coverage"]
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    if coverage is not None and not result["acceptance_ready"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
