#include "occt_hlr/src/lib.rs.h"
#include "hlr.h"

#include <BinTools.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Wire.hxx>
#include <TopAbs_State.hxx>
#include <gp_Pln.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <gp_Lin.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Cone.hxx>
#include <gp_Torus.hxx>
#include <TopoDS_Vertex.hxx>
#include <Geom2d_Curve.hxx>
#include <TopAbs_Orientation.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <gp_Elips.hxx>
#include <gp_Sphere.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <BRep_Builder.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <Standard_Failure.hxx>
#include <Precision.hxx>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace drafton_hlr {

static void append_extracted(
    rust::Vec<double>& out,
    const TopoDS_Shape& extracted,
    uint8_t source_kind,
    size_t source_index,
    uint8_t curve_class,
    const gp_Ax2& frame,
    double chord_tolerance,
    double angular_tolerance)
{
    if (extracted.IsNull()) return;
    TopoDS_Shape shape = extracted;
    try { BRepLib::BuildCurves3d(shape, Precision::Confusion()); }
    catch (const Standard_Failure&) { /* Existing 3D curves may already be present. */ }

    for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
        const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
        try {
            BRepAdaptor_Curve adaptor(edge);
            GCPnts_TangentialDeflection samples(adaptor, angular_tolerance, chord_tolerance);
            const int count = samples.NbPoints();
            if (count < 2) continue;
            std::vector<double> coords;
            coords.reserve(static_cast<size_t>(count) * 2);
            for (int i = 1; i <= count; ++i) {
                const gp_Pnt point = samples.Value(i);
                const gp_Vec delta(frame.Location(), point);
                const double x = delta.Dot(gp_Vec(frame.XDirection()));
                const double y = delta.Dot(gp_Vec(frame.YDirection()));
                if (!std::isfinite(x) || !std::isfinite(y)) {
                    coords.clear();
                    break;
                }
                coords.push_back(x);
                coords.push_back(y);
            }
            if (coords.size() < 4) continue;
            out.push_back(static_cast<double>(source_kind));
            out.push_back(static_cast<double>(source_index));
            out.push_back(static_cast<double>(curve_class));
            out.push_back(static_cast<double>(coords.size() / 2));
            for (double value : coords) out.push_back(value);
        } catch (const Standard_Failure&) {
            // A single degenerate HLR fragment must not discard other valid curves.
        }
    }
}

rust::Vec<double> project_brep(
    rust::Slice<const uint8_t> solids_brep,
    rust::Slice<const uint8_t> shells_brep,
    double dx, double dy, double dz,
    double ux, double uy, double uz,
    double chord_tolerance,
    double angular_tolerance)
{
    const gp_Vec direction(dx, dy, dz);
    const gp_Vec up(ux, uy, uz);
    if (direction.Magnitude() <= 1.0e-12 || up.Magnitude() <= 1.0e-12)
        throw std::runtime_error("HLR direction and up vectors must be non-zero");
    gp_Vec z = direction;
    z.Normalize();
    gp_Vec x = up.Crossed(z);
    if (x.Magnitude() <= 1.0e-10)
        throw std::runtime_error("HLR up vector must not be parallel to view direction");
    x.Normalize();
    const gp_Ax2 frame(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(z), gp_Dir(x));

    auto read_brep_payload = [](rust::Slice<const uint8_t> payload, const char* label) {
        TopoDS_Shape result;
        if (payload.size() == 0) return result;
        std::istringstream input{
            std::string(reinterpret_cast<const char*>(payload.data()), payload.size())
        };
        try { BinTools::Read(result, input); }
        catch (const Standard_Failure& failure) {
            throw std::runtime_error(std::string("OCCT ") + label + " B-Rep read failed: " + failure.GetMessageString());
        }
        if (result.IsNull()) {
            throw std::runtime_error(std::string("OCCT ") + label + " B-Rep payload restored a null shape");
        }
        return result;
    };
    const TopoDS_Shape solids_shape = read_brep_payload(solids_brep, "solid");
    const TopoDS_Shape shells_shape = read_brep_payload(shells_brep, "shell");
    if (solids_shape.IsNull() && shells_shape.IsNull()) {
        throw std::runtime_error("OCCT HLR received no solid or shell B-Rep shape");
    }

    try {
        Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
        // Add the serialized solid and shell roots independently. This keeps
        // their source topology traversal namespaces explicit and avoids an
        // unnecessary compound wrapper around already-compound payloads.
        if (!solids_shape.IsNull()) algo->Add(solids_shape);
        if (!shells_shape.IsNull()) algo->Add(shells_shape);
        algo->Projector(HLRAlgo_Projector(frame));
        algo->Update();
        algo->Hide();
        HLRBRep_HLRToShape filters(algo);
    
        // Keep the exact per-solid traversal order used by Cadrum::solid_edges
        // and Cadrum::solid_faces. A global compound map can collapse equal TShapes
        // at different TopLoc_Locations and would shift CAD-IR source indices.
        std::vector<TopoDS_Edge> source_edges;
        std::vector<TopoDS_Face> source_faces;
        auto append_solid_topology = [&](const TopoDS_Shape& container) {
            for (TopExp_Explorer solid_explorer(container, TopAbs_SOLID); solid_explorer.More(); solid_explorer.Next()) {
                const TopoDS_Solid solid = TopoDS::Solid(solid_explorer.Current());
                NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edge_map;
                TopExp::MapShapes(solid, TopAbs_EDGE, edge_map);
                for (int edge_index = 1; edge_index <= edge_map.Extent(); ++edge_index) {
                    source_edges.push_back(TopoDS::Edge(edge_map(edge_index)));
                }
                for (TopExp_Explorer face_explorer(solid, TopAbs_FACE); face_explorer.More(); face_explorer.Next()) {
                    source_faces.push_back(TopoDS::Face(face_explorer.Current()));
                }
            }
        };
        auto append_shell_topology = [&](const TopoDS_Shape& container) {
            for (TopExp_Explorer shell_explorer(container, TopAbs_SHELL); shell_explorer.More(); shell_explorer.Next()) {
                const TopoDS_Shell shell = TopoDS::Shell(shell_explorer.Current());
                NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edge_map;
                TopExp::MapShapes(shell, TopAbs_EDGE, edge_map);
                for (int edge_index = 1; edge_index <= edge_map.Extent(); ++edge_index) {
                    source_edges.push_back(TopoDS::Edge(edge_map(edge_index)));
                }
                for (TopExp_Explorer face_explorer(shell, TopAbs_FACE); face_explorer.More(); face_explorer.Next()) {
                    source_faces.push_back(TopoDS::Face(face_explorer.Current()));
                }
            }
        };
        append_solid_topology(solids_shape);
        append_shell_topology(shells_shape);
        if (source_faces.empty()) {
            throw std::runtime_error("OCCT HLR B-Rep contains no solid or shell Faces");
        }
    
        rust::Vec<double> out;
        // A fixed header lets Rust verify its CAD-IR identity-map traversal counts
        // against the exact deserialized OCCT shape before accepting source indices.
        out.push_back(-1.0);
        out.push_back(static_cast<double>(source_edges.size()));
        out.push_back(static_cast<double>(source_faces.size()));
        for (size_t index = 0; index < source_edges.size(); ++index) {
            const TopoDS_Shape& source = source_edges[index];
            append_extracted(out, filters.VCompound(source), 0, index, 0, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.HCompound(source), 0, index, 1, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.Rg1LineVCompound(source), 0, index, 2, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.Rg1LineHCompound(source), 0, index, 3, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.RgNLineVCompound(source), 0, index, 6, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.RgNLineHCompound(source), 0, index, 7, frame, chord_tolerance, angular_tolerance);
        }
        for (size_t face_index = 0; face_index < source_faces.size(); ++face_index) {
            const TopoDS_Shape& source = source_faces[face_index];
            append_extracted(out, filters.OutLineVCompound(source), 1, face_index, 4, frame, chord_tolerance, angular_tolerance);
            append_extracted(out, filters.OutLineHCompound(source), 1, face_index, 5, frame, chord_tolerance, angular_tolerance);
        }
            return out;
    } catch (const Standard_Failure& failure) {
        throw std::runtime_error(std::string("OCCT HLR algorithm failed: ") + failure.GetMessageString());
    }
}
}

