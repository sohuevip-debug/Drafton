# Independent B-Rep/AAG acceptance

The application accepts STEP/STP through the OCCT XDE reader and SLDPRT/SLDASM/Inventor IPT/IAM through CAD-IR's format-native adapters. The audit is headless: it does not open the viewport, recognize triangles, invoke HLR or use Quiddity as native manufacturing truth.

Run this manually after building Drafton:

```powershell
.\target\release\drafton.exe --audit-aag .\cases.json .\audit-report.json
```

`audit-report.json` must not already exist. Relative case paths resolve from the manifest directory. Example manifest:
```json
{
  "cases": [
    {"case_id":"cabinet-3","path":"models/Cabinet 3 step.STEP"},
    {"case_id":"n1303","path":"models/N1303-TE112BFC.stp"},
    {"case_id":"n1316","path":"models/N1316-NH14PS.stp"},
    {"case_id":"n1329","path":"models/N1329-N13PS.stp"}
  ]
}
```

Place the actual local native SolidWorks models in the suite and add their paths to the manifest. For Inventor include both IPT and IAM, retaining all referenced child files in their expected directories. The adjacent CAD-IR repository has existing IPT/IAM assembly fixtures under `tests/fixtures/inventor/cad-convert`; these provide native parsing/placement coverage, not recognition labels.

For every input and geometry the report retains import failures, structural failures (including offending IDs), explicit UV coverage and strict-validation findings. Successful AAG rows contain source face/edge IDs, manifold pair/edge IDs, component count and unresolved manifold dihedral IDs. Native OCCT face/edge identities require a complete bijection; unavailable recovery remains distinct from a valid structural graph. STEP enumerates XDE definition solids rather than counting repeated occurrences as new geometry.

Topology feature records (`topology_recognition`) and native manufacturing evidence (`machining_recognition`) are independent outputs. The latter is null if exact native identity, units, or adjacency evidence is unavailable. An incomplete inventory is not a completed prediction. The command exits nonzero if any case fails structural validation or native adjacency coverage is incomplete; the report distinguishes these outcomes. Unknown dihedrals are explicitly enumerated even when every edge was inspected.

Accuracy metrics remain null until there is a verified independently annotated ground truth for the corresponding task and exact face/edge label alignment. In particular, recognizing an unlabelled model is not a Precision/Recall/F1 or face-IoU test. Use the existing STEP-only `--evaluate-batch` and label-alignment workflow for MFInstSeg cases; this audit does not replace it.
