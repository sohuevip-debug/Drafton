"""Optional MFInstSeg generator-side verification helper (not Drafton runtime code).

Call with the exact faces_list used for seg/inst/bottom labels BEFORE STEP
export. Do not reconstruct that list from an existing STEP file.
Coordinates of the original generator are in millimetres.
"""
import json
import math
from pathlib import Path


def capture_label_signatures(case_id, faces_list):
    """Capture geometry only, preserving the original label numbering."""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
    from OCC.Core.BRepGProp import brepgprop_SurfaceProperties
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.GeomAbs import (
        GeomAbs_Plane, GeomAbs_Cylinder, GeomAbs_Cone, GeomAbs_Sphere,
        GeomAbs_Torus, GeomAbs_BSplineSurface,
    )
    from OCC.Core.TopTools import TopTools_IndexedMapOfShape
    from OCC.Extend.TopologyUtils import TopologyExplorer

    if not isinstance(case_id, str) or not case_id:
        raise ValueError("invalid case_id")
    faces = list(faces_list)
    if not faces:
        raise ValueError("empty label face list")
    kinds = {
        GeomAbs_Plane: "plane", GeomAbs_Cylinder: "cylinder",
        GeomAbs_Cone: "cone", GeomAbs_Sphere: "sphere",
        GeomAbs_Torus: "torus", GeomAbs_BSplineSurface: "bspline",
    }
    face_map = TopTools_IndexedMapOfShape()
    edge_map = TopTools_IndexedMapOfShape()
    incidence = {}
    rows = []
    for i, face in enumerate(faces):
        if face.IsNull() or face_map.Add(face) != i + 1:
            raise ValueError(f"null or duplicate label face {i}")
        props = GProp_GProps()
        brepgprop_SurfaceProperties(face, props)
        area = float(props.Mass())
        center = [float(x) for x in props.CentreOfMass().Coord()]
        if not math.isfinite(area) or area <= 0 or not all(map(math.isfinite, center)):
            raise ValueError(f"invalid geometry on face {i}")
        # OCCT indexed maps compare topology identity, not numeric geometry.
        # A seam used twice by the same face is one unique edge.
        edge_ids = {
            edge_map.Add(edge)
            for edge in TopologyExplorer(face, ignore_orientation=True).edges()
        }
        if not edge_ids:
            raise ValueError(f"empty edge incidence on face {i}")
        for edge_id in edge_ids:
            incidence.setdefault(edge_id, set()).add(i)
        rows.append({
            "face_id": i, "area_mm2": area, "center_mm": center,
            "surface_kind": kinds.get(BRepAdaptor_Surface(face).GetType(), "other"),
            "edge_count": len(edge_ids), "neighbours": [],
        })

    neighbours = [{} for _ in faces]
    for owners in incidence.values():
        if len(owners) > 2:
            raise ValueError("nonmanifold shared edge")
        if len(owners) == 2:
            a, b = sorted(owners)
            neighbours[a][b] = neighbours[a].get(b, 0) + 1
            neighbours[b][a] = neighbours[b].get(a, 0) + 1
    for i, row in enumerate(rows):
        row["neighbours"] = [[j, n] for j, n in sorted(neighbours[i].items())]
    return {
        "schema": "drafton.label-face-signatures.v1",
        "case_id": case_id, "units": "mm", "faces": rows,
    }


def write_label_signatures(path, case_id, faces_list):
    """Write a new sidecar only; never overwrite earlier reference evidence."""
    result = capture_label_signatures(case_id, faces_list)
    with Path(path).open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
