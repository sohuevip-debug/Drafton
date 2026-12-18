import json
import tempfile
import unittest
from pathlib import Path

from prepare_mfinstseg_batch import prepare


class PrepareMfinstsegBatchTests(unittest.TestCase):
    def test_preserves_failed_plan_rows_and_removes_stale_truth(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "labels").mkdir()
            (root / "truth").mkdir()
            plan = {
                "cases": [
                    {"case_id": "sample_ok", "step": "steps/sample_ok.step",
                     "face_signatures": "signatures/sample_ok.json"},
                    {"case_id": "sample_failed", "step": "steps/sample_failed.step",
                     "face_signatures": "signatures/sample_failed.json"},
                    {"case_id": "sample_invalid", "step": "steps/sample_invalid.step",
                     "face_signatures": "signatures/sample_invalid.json"},
                ]
            }
            (root / "generation-plan.json").write_text(json.dumps(plan), encoding="utf-8")
            label = [["sample_ok", {
                "seg": {"0": 24}, "inst": [[0]], "bottom": {"0": 0}
            }]]
            (root / "labels" / "sample_ok.json").write_text(json.dumps(label), encoding="utf-8")
            (root / "labels" / "sample_invalid.json").write_text("not-json", encoding="utf-8")
            (root / "truth" / "sample_failed.json").write_text("{}", encoding="utf-8")
            (root / "truth" / "sample_invalid.json").write_text("{}", encoding="utf-8")

            result = prepare(root)

            self.assertEqual(result["planned_cases"], 3)
            self.assertEqual(result["truth_converted"], 1)
            self.assertEqual(result["missing_label_files"], ["sample_failed"])
            self.assertEqual(result["invalid_label_files"][0]["case_id"], "sample_invalid")
            self.assertTrue((root / "truth" / "sample_ok.json").is_file())
            self.assertFalse((root / "truth" / "sample_failed.json").exists())
            self.assertFalse((root / "truth" / "sample_invalid.json").exists())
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


if __name__ == "__main__":
    unittest.main()
