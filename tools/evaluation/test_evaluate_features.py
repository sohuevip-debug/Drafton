import unittest
from fractions import Fraction
from evaluate_features import evaluate, match, evaluate_batch_report


class EvaluationTests(unittest.TestCase):
    def test_augmenting_path_beats_greedy(self):
        p = [dict(family="h", faces={1,2,3}), dict(family="h", faces={1,2})]
        t = [dict(family="h", faces={1,2}), dict(family="h", faces={3})]
        self.assertEqual(len(match(p,t,Fraction(1,3))),2)

    def test_alignment_modes_and_duplicate_predictions(self):
        inv = dict(schema="drafton.feature-inventory.v1", geometry_id=1, complete=True,
                   faces=[dict(id=i) for i in (10,20,30)],
                   instances=[dict(id=i, family=f, faces=faces, disposition=d, grade=g)
                              for i,f,faces,d,g in [(0,"bore",[10,20],"primary","candidate"),
                              (1,"bore",[10,20],"component","candidate"),
                              (2,"other",[30],"primary","candidate")]])
        truth = dict(schema="drafton.feature-truth.v1", case_id="sample", face_ids=[0,1,2],
                     instances=[dict(id=0, family="hole", faces=[0,1]),
                                dict(id=1, family="slot", faces=[2])])
        alignment = dict(schema="drafton.face-alignment.v1", geometry_id=1, case_id="sample",
                         pairs=[[10,0],[20,1],[30,2]])
        args = (inv,truth,alignment,{"bore":"hole"})
        raw = evaluate(*args,"raw",Fraction(1,2))
        self.assertEqual((raw["overall"]["tp"],raw["overall"]["fp"],raw["overall"]["fn"]),(1,2,1))
        primary = evaluate(*args,"primary",Fraction(1,2))
        self.assertEqual((primary["overall"]["tp"],primary["overall"]["fp"],primary["overall"]["fn"]),(1,1,1))
        self.assertEqual(primary["per_class"]["hole"]["face_iou"],1)
        self.assertEqual(primary["false_positives"][0]["family"],"unmapped:other")
        alignment["pairs"][2][1]=1
        with self.assertRaises(ValueError):
            evaluate(*args,"raw",Fraction(1,2))
        alignment["pairs"][2][1]=2
        inv["complete"]=False
        with self.assertRaises(ValueError):
            evaluate(*args,"raw",Fraction(1,2))
        self.assertFalse(evaluate(*args,"raw",Fraction(1,2),True)["complete"])

    def test_dataset_alignment_must_be_bound_to_inventory(self):
        from copy import deepcopy
        inv = dict(schema="drafton.feature-inventory.v1", geometry_id=1,
                   case_id="sample", complete=True, batch_case_complete=True,
                   faces=[dict(id=10), dict(id=20)], instances=[])
        truth = dict(schema="drafton.feature-truth.v1", case_id="sample",
                     dataset="MFInstSeg", face_ids=[0,1], instances=[])
        alignment = dict(schema="drafton.face-alignment.v1", geometry_id=1,
                         case_id="sample", pairs=[[10,0],[20,1]],
                         method="independent_geometry_and_shared_edge_adjacency")
        def score():
            return evaluate(inv, truth, alignment, {}, "primary", Fraction(1,2))
        with self.assertRaisesRegex(ValueError, "not verified"):
            score()
        inv["dataset_face_alignment_verified"] = True
        inv["dataset_face_alignment"] = deepcopy(alignment)
        self.assertTrue(score()["complete"])
        alignment["pairs"] = [[10,1],[20,0]]
        with self.assertRaisesRegex(ValueError, "verified inventory evidence"):
            score()
        alignment["pairs"] = [[10,0],[20,1]]
        inv["case_id"] = "other"
        with self.assertRaisesRegex(ValueError, "inventory case mismatch"):
            score()
        inv["case_id"] = "sample"
        inv["batch_case_complete"] = False
        with self.assertRaisesRegex(ValueError, "incomplete inventory"):
            score()

    def test_batch_coverage_retains_missing_and_failed_cases(self):
        from pathlib import Path
        plan = {"cases": [{"case_id": "missing"}, {"case_id": "failed"}]}
        batch = dict(schema="drafton.batch-recognition.v1", all_complete=False,
                     cases=[dict(case_id="failed", complete=False, error="unsupported carrier")])
        reports, coverage = evaluate_batch_report(batch, Path("."), plan, Path("."),
                                                  {}, "primary", Fraction(1,2))
        self.assertEqual(reports, [])
        self.assertEqual(coverage["planned_cases"], 2)
        self.assertEqual(coverage["failed_cases"], 2)
        self.assertEqual(coverage["fraction"], 0)
        self.assertEqual(coverage["face_mapping_success_cases"], 0)
        self.assertEqual(coverage["face_mapping_success_rate"], 0)
        self.assertEqual(coverage["label_faces_mapped"], 0)
        self.assertEqual(coverage["face_count_unknown_cases"], 2)
        self.assertFalse(coverage["full_coverage"])
        self.assertEqual([r["error"] for r in coverage["failures"]],
                         ["missing batch result", "unsupported carrier"])
        batch["cases"].append(dict(case_id="unexpected", complete=False))
        with self.assertRaisesRegex(ValueError, "unexpected batch cases"):
            evaluate_batch_report(batch, Path("."), plan, Path("."), {}, "primary", Fraction(1,2))

    def test_batch_coverage_counts_verified_case(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            base = Path(folder)
            alignment = dict(schema="drafton.face-alignment.v1", geometry_id=1,
                             case_id="part", pairs=[[10,0]],
                             method="independent_geometry_and_shared_edge_adjacency")
            inv = dict(schema="drafton.feature-inventory.v1", geometry_id=1, case_id="part",
                       complete=True, batch_case_complete=True, faces=[dict(id=10)], instances=[],
                       dataset_face_alignment_verified=True, dataset_face_alignment=alignment)
            truth = dict(schema="drafton.feature-truth.v1", dataset="MFInstSeg",
                         case_id="part", face_ids=[0], instances=[])
            for name, doc in [("part.inventory.json",inv), ("part.alignment.json",alignment), ("part.json",truth)]:
                (base/name).write_text(json.dumps(doc), encoding="utf-8")
            plan = {"cases":[{"case_id":"part"}]}
            batch = dict(schema="drafton.batch-recognition.v1", all_complete=True,
                         cases=[dict(case_id="part", complete=True, dataset_face_alignment_verified=True,
                                     inventory="part.inventory.json", alignment="part.alignment.json")])
            reports, coverage = evaluate_batch_report(batch, base, plan, base, {}, "primary", Fraction(1,2))
            self.assertEqual(len(reports), 1)
            self.assertTrue(coverage["full_coverage"])
            self.assertEqual(coverage["face_mapping_success_cases"], 1)
            self.assertEqual(coverage["face_mapping_success_rate"], 1)
            self.assertEqual(coverage["label_faces_total"], 1)
            self.assertEqual(coverage["label_faces_mapped"], 1)
            self.assertEqual(coverage["face_mapping_coverage"], 1)
            (base/"part.alignment.json").unlink()
            reports, coverage = evaluate_batch_report(batch, base, plan, base, {}, "primary", Fraction(1,2))
            self.assertFalse(coverage["full_coverage"])
            self.assertEqual(coverage["failed_cases"], 1)

    def test_face_mapping_gate_is_independent_of_recognition_completeness(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            base = Path(folder)
            alignment = dict(schema="drafton.face-alignment.v1", geometry_id=1,
                             case_id="part", pairs=[[10,0]],
                             method="independent_geometry_and_shared_edge_adjacency")
            inv = dict(schema="drafton.feature-inventory.v1", geometry_id=1, case_id="part",
                       complete=False, batch_case_complete=False, faces=[dict(id=10)], instances=[],
                       dataset_face_alignment_verified=True, dataset_face_alignment=alignment)
            truth = dict(schema="drafton.feature-truth.v1", dataset="MFInstSeg",
                         case_id="part", face_ids=[0], instances=[])
            for name, doc in [("part.inventory.json", inv), ("part.alignment.json", alignment),
                              ("part.json", truth)]:
                (base/name).write_text(json.dumps(doc), encoding="utf-8")
            batch = dict(schema="drafton.batch-recognition.v1", all_complete=False,
                         cases=[dict(case_id="part", complete=False, recognition_complete=False,
                                     dataset_face_alignment_verified=True,
                                     inventory="part.inventory.json", alignment="part.alignment.json")])
            reports, coverage = evaluate_batch_report(batch, base,
                {"cases": [{"case_id": "part"}]}, base, {}, "primary", Fraction(1,2))
            self.assertEqual(reports, [])
            self.assertEqual(coverage["face_mapping_success_cases"], 1)
            self.assertTrue(coverage["face_mapping_full_coverage"])
            self.assertEqual(coverage["face_mapping_coverage"], 1)
            self.assertFalse(coverage["full_coverage"])


if __name__ == "__main__":
    unittest.main()
