import json
import tempfile
import unittest
from pathlib import Path

from prepare_mfinstseg_batch import prepare


class PrepareMfinstsegBatchTests(unittest.TestCase):
    def test_validates_complete_triplets_and_preserves_failures(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ("labels", "steps", "signatures", "truth"):
                (root / name).mkdir()
            plan = {
                "cases": [
                    {"case_id": "sample_ok", "step": "steps/sample_ok.step",
                     "face_signatures": "signatures/sample_ok.json"},
                    {"case_id": "sample_failed", "step": "steps/sample_failed.step",
                     "face_signatures": "signatures/sample_failed.json"},
                    {"case_id": "sample_invalid_label", "step": "steps/sample_invalid_label.step",
                     "face_signatures": "signatures/sample_invalid_label.json"},
                    {"case_id": "sample_invalid_signature", "step": "steps/sample_invalid_signature.step",
                     "face_signatures": "signatures/sample_invalid_signature.json"},
                ]
            }
            (root / "generation-plan.json").write_text(json.dumps(plan), encoding="utf-8")

            def write_label(case_id):
                label = [[case_id, {
                    "seg": {"0": 24}, "inst": [[0]], "bottom": {"0": 0}
                }]]
                (root / "labels" / f"{case_id}.json").write_text(json.dumps(label), encoding="utf-8")

            def write_signature(case_id, payload=None):
                signature = payload or {
                    "schema": "drafton.label-face-signatures.v1",
                    "case_id": case_id,
                    "units": "mm",
                    "faces": [{
                        "face_id": 0, "area_mm2": 1.0, "center_mm": [0.0, 0.0, 0.0],
                        "surface_kind": "plane", "edge_count": 4, "neighbours": []
                    }]
                }
                (root / "signatures" / f"{case_id}.json").write_text(
                    json.dumps(signature), encoding="utf-8"
                )

            write_label("sample_ok")
            (root / "steps" / "sample_ok.step").write_text("ISO-10303-21;", encoding="utf-8")
            write_signature("sample_ok")

            write_label("sample_invalid_label")
            (root / "labels" / "sample_invalid_label.json").write_text("not-json", encoding="utf-8")
            (root / "steps" / "sample_invalid_label.step").write_text("ISO-10303-21;", encoding="utf-8")
            write_signature("sample_invalid_label")

            write_label("sample_invalid_signature")
            (root / "steps" / "sample_invalid_signature.step").write_text("ISO-10303-21;", encoding="utf-8")
            write_signature("sample_invalid_signature", {"schema": "wrong", "case_id": "sample_invalid_signature"})

            (root / "truth" / "sample_failed.json").write_text("{}", encoding="utf-8")
            result = prepare(root)

            self.assertEqual(result["planned_cases"], 4)
            self.assertEqual(result["truth_converted"], 2)
            self.assertEqual(result["complete_triplets"], 1)
            self.assertEqual(result["complete_triplet_rate"], 0.25)
            self.assertEqual(result["complete_triplet_case_ids"], ["sample_ok"])
            self.assertEqual(len(result["planned_case_ids"]), 4)
            self.assertTrue((root / "preparation-report.json").is_file())
            self.assertEqual(result["missing_step_files"], ["sample_failed"])
            self.assertEqual(result["missing_label_files"], ["sample_failed"])
            self.assertEqual(result["invalid_label_files"][0]["case_id"], "sample_invalid_label")
            self.assertEqual(result["missing_signature_files"], ["sample_failed"])
            self.assertEqual(result["invalid_signature_files"][0]["case_id"], "sample_invalid_signature")
            self.assertTrue((root / "truth" / "sample_ok.json").is_file())
            self.assertFalse((root / "truth" / "sample_failed.json").exists())
            self.assertFalse((root / "truth" / "sample_invalid_label.json").exists())
            manifest = json.loads((root / "evaluation-manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["batch_plan"], "generation-plan.json")
            self.assertEqual(manifest["truth_dir"], "truth")

    def test_rejects_duplicate_case_ids(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "generation-plan.json").write_text(json.dumps({
                "cases": [{"case_id": "same"}, {"case_id": "SAME"}]
            }), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "duplicate"):
                prepare(root)

    def test_rejects_signature_neighbour_asymmetry(self):
        from prepare_mfinstseg_batch import validate_signatures

        signature = {
            "schema": "drafton.label-face-signatures.v1",
            "case_id": "asymmetric",
            "units": "mm",
            "faces": [
                {"face_id": 0, "area_mm2": 1.0, "center_mm": [0, 0, 0],
                 "surface_kind": "plane", "edge_count": 1, "neighbours": [[1, 1]]},
                {"face_id": 1, "area_mm2": 1.0, "center_mm": [1, 0, 0],
                 "surface_kind": "plane", "edge_count": 1, "neighbours": []},
            ],
        }
        with self.assertRaisesRegex(ValueError, "asymmetric"):
            validate_signatures(signature, "asymmetric", 2)


if __name__ == "__main__":
    unittest.main()
