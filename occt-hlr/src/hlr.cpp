#include "occt_hlr/src/lib.rs.h"
#include "hlr.h"

#include <BinTools.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <Geom2d_Curve.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_State.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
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

static int edge_dihedral(const TopoDS_Edge& edge, const std::vector<TopoDS_Face>& faces) {
    if (faces.size() != 2 || BRep_Tool::Degenerated(edge) || !BRep_Tool::SameParameter(edge)) return 0;
    try {
        TopoDS_Edge uses[2];
        for (int i=0; i<2; ++i) {
            int count=0;
            for (TopExp_Explorer ex(faces[i], TopAbs_EDGE); ex.More(); ex.Next()) {
                if (ex.Current().IsSame(edge)) { uses[i]=TopoDS::Edge(ex.Current()); ++count; }
            }
            if (count != 1 || BRep_Tool::IsClosed(edge, faces[i])) return 0;
            if (uses[i].Orientation()!=TopAbs_FORWARD && uses[i].Orientation()!=TopAbs_REVERSED) return 0;
            if (faces[i].Orientation()!=TopAbs_FORWARD && faces[i].Orientation()!=TopAbs_REVERSED) return 0;
        }
        if (uses[0].Orientation()==uses[1].Orientation()) return 0;
        BRepAdaptor_Curve curve(edge);
        const double first=curve.FirstParameter(), last=curve.LastParameter();
        if (!std::isfinite(first)||!std::isfinite(last)||last<=first) return 0;
        int consensus=0;
        for (double fraction : {0.25, 0.5, 0.75}) {
            const double t=first+(last-first)*fraction;
            gp_Pnt p; gp_Vec tangent;
            curve.D1(t,p,tangent);
            if (tangent.Magnitude()<=Precision::Confusion()) return 0;
            tangent.Normalize();
            if (uses[0].Orientation()==TopAbs_REVERSED) tangent.Reverse();
            gp_Vec normals[2];
            for (int i=0;i<2;++i) {
                double lo=0,hi=0;
                Handle(Geom2d_Curve) pc=BRep_Tool::CurveOnSurface(uses[i],faces[i],lo,hi);
                if (pc.IsNull() || t<lo-Precision::PConfusion() || t>hi+Precision::PConfusion()) return 0;
                const gp_Pnt2d uv=pc->Value(t);
                BRepAdaptor_Surface surface(faces[i]);
                gp_Pnt q; gp_Vec du,dv;
                surface.D1(uv.X(),uv.Y(),q,du,dv);
                const double tol=std::max({BRep_Tool::Tolerance(edge),BRep_Tool::Tolerance(faces[i]),Precision::Confusion()});
                if (p.Distance(q)>tol*4.0) return 0;
                normals[i]=du.Crossed(dv);
                if (normals[i].Magnitude()<=1.0e-15) return 0;
                normals[i].Normalize();
                if (faces[i].Orientation()==TopAbs_REVERSED) normals[i].Reverse();
            }
            const double dot=normals[0].Dot(normals[1]);
            const double sign=tangent.Dot(normals[0].Crossed(normals[1]));
            const int kind=dot>1.0-1.0e-8 ? 3 : (std::abs(sign)<1.0e-6 ? 0 : (sign>0 ? 1 : 2));
            if (kind==0 || (consensus!=0 && consensus!=kind)) return 0;
            consensus=kind;
        }
        return consensus;
    } catch (const Standard_Failure&) { return 0; }
}

static rust::Vec<uint8_t> classify_shape_edges(rust::Slice<const uint8_t> payload, bool solid_mode) {
    rust::Vec<uint8_t> out;
    if (payload.size() == 0) return out;
    try {
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        if (root.IsNull()) throw std::runtime_error("Null OCCT solid payload");
        for (TopExp_Explorer sx(root,solid_mode ? TopAbs_SOLID : TopAbs_SHELL);sx.More();sx.Next()) {
            const TopoDS_Shape solid=sx.Current();
            NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
            TopExp::MapShapes(solid,TopAbs_EDGE,edges);
            std::vector<std::vector<TopoDS_Face>> adjacent(static_cast<size_t>(edges.Extent()));
            for (TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()) {
                const TopoDS_Face face=TopoDS::Face(fx.Current());
                NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> face_edges;
                TopExp::MapShapes(face,TopAbs_EDGE,face_edges);
                for(int j=1;j<=face_edges.Extent();++j) {
                    const int index=edges.FindIndex(face_edges(j));
                    if(index>0) adjacent[static_cast<size_t>(index-1)].push_back(face);
                }
            }
            for(int j=1;j<=edges.Extent();++j) {
                const int kind=edge_dihedral(TopoDS::Edge(edges(j)),adjacent[static_cast<size_t>(j-1)]);
                // An open sheet has no authoritative inside/outside: report only G1.
                out.push_back(static_cast<uint8_t>(solid_mode || kind==3 ? kind : 0));
            }
        }
        return out;
    } catch(const Standard_Failure& failure) {
        throw std::runtime_error(std::string("OCCT dihedral failed: ")+failure.GetMessageString());
    }
}


rust::Vec<uint8_t> classify_solid_edges(rust::Slice<const uint8_t> payload) {
    return classify_shape_edges(payload,true);
}
rust::Vec<uint8_t> classify_shell_edges(rust::Slice<const uint8_t> payload) {
    return classify_shape_edges(payload,false);
}

// Strict first-stage recognizer: one complete cylindrical wall bounded by two
// full circles and (optionally) a periodic seam. Partial/intersecting walls,
// trimmed slots, split cylinders and complicated end conditions are not promoted.
static bool append_cylindrical_segment(
    rust::Vec<double>& out, const TopoDS_Face& face, size_t source_index,
    BRepClass3d_SolidClassifier& classifier)
{
    try {
        BRepAdaptor_Surface surface(face);
        if (surface.GetType()!=GeomAbs_Cylinder) return false;
        const gp_Cylinder cylinder=surface.Cylinder();
        const double radius=cylinder.Radius();
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        const double tau=2.0*std::acos(-1.0);
        const double tol=std::max(BRep_Tool::Tolerance(face),Precision::Confusion());
        if (!std::isfinite(radius)||!std::isfinite(u0)||!std::isfinite(u1)
            ||!std::isfinite(v0)||!std::isfinite(v1)||radius<=tol*100.0
            ||std::abs((u1-u0)-tau)>1.0e-6||v1-v0<=tol*100.0) return false;
        const gp_Vec axis(cylinder.Axis().Direction());
        const gp_Pnt origin=cylinder.Location();
        const double axial_length=v1-v0;
        // One wire with two distinct full circular rims; ignore only a true seam.
        int wire_count=0;
        for(TopExp_Explorer w(face,TopAbs_WIRE);w.More();w.Next()) ++wire_count;
        if(wire_count!=1) return false;
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
        TopExp::MapShapes(face,TopAbs_EDGE,edges);
        int low=0,high=0,seams=0;
        double local_tol=tol;
        for(int j=1;j<=edges.Extent();++j) {
            const TopoDS_Edge edge=TopoDS::Edge(edges(j));
            if(BRep_Tool::Degenerated(edge)) return false;
            local_tol=std::max(local_tol,BRep_Tool::Tolerance(edge));
            if(BRep_Tool::IsClosed(edge,face)) { if(++seams>1) return false; continue; }
            BRepAdaptor_Curve curve(edge);
            if(curve.GetType()!=GeomAbs_Circle) return false;
            const gp_Circ circle=curve.Circle();
            if(std::abs(circle.Radius()-radius)>local_tol*4.0 ||
               std::abs((curve.LastParameter()-curve.FirstParameter())-tau)>1.0e-6 ||
               std::abs(gp_Vec(circle.Axis().Direction()).Dot(axis))<1.0-1.0e-8) return false;
            const gp_Vec offset(origin,circle.Location());
            const double z=offset.Dot(axis);
            if((offset-axis*z).Magnitude()>local_tol*4.0) return false;
            if(std::abs(z-v0)<=local_tol*4.0) ++low;
            else if(std::abs(z-v1)<=local_tol*4.0) ++high;
            else return false;
        }
        if(low!=1||high!=1) return false;
        const double probe=std::max(local_tol*16.0,radius*1.0e-5);
        if(probe>=std::min(radius,axial_length)*0.02) return false;
        int consensus=0;
        // Use the exact solid, not face orientation alone, to distinguish a bore
        // (material radially outside) from a shaft (material radially inside).
        for(double vf : {0.25,0.5,0.75}) {
            const double v=v0+axial_length*vf;
            const gp_Pnt center=origin.Translated(axis*v);
            for(double uf : {0.125,0.375,0.625,0.875}) {
                const gp_Pnt p=surface.Value(u0+(u1-u0)*uf,v);
                gp_Vec radial(center,p);
                if(std::abs(radial.Magnitude()-radius)>local_tol*4.0) return false;
                radial.Normalize();
                classifier.Perform(p.Translated(radial*(-probe)),local_tol);
                const TopAbs_State inward=classifier.State();
                classifier.Perform(p.Translated(radial*probe),local_tol);
                const TopAbs_State outward=classifier.State();
                const int kind=inward==TopAbs_OUT && outward==TopAbs_IN ? 1 :
                               inward==TopAbs_IN && outward==TopAbs_OUT ? 2 : 0;
                if(kind==0||(consensus!=0&&consensus!=kind)) return false;
                consensus=kind;
            }
        }
        const gp_Pnt center=origin.Translated(axis*((v0+v1)*0.5));
        // Record = face ordinal, kind, radius, axial span, axis, center, tolerance.
        const double record[]={static_cast<double>(source_index),static_cast<double>(consensus),
            radius,axial_length,axis.X(),axis.Y(),axis.Z(),
            center.X(),center.Y(),center.Z(),local_tol};
        for(double value:record) if(!std::isfinite(value)) return false;
        for(double value:record) out.push_back(value);
        return true;
    } catch(const Standard_Failure&) { return false; }
}

rust::Vec<double> recognize_cylindrical_segments(rust::Slice<const uint8_t> payload) {
    rust::Vec<double> records;
    if(payload.size()==0) throw std::runtime_error("Empty native cylinder B-Rep payload");
    try {
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        if(root.IsNull()) throw std::runtime_error("Null native cylinder B-Rep payload");
        size_t face_count=0, solid_count=0;
        for(TopExp_Explorer sx(root,TopAbs_SOLID);sx.More();sx.Next()) {
            ++solid_count;
            const TopoDS_Solid solid=TopoDS::Solid(sx.Current());
            // Invalid/open material definitions cannot prove inside/outside.
            if(!BRepCheck_Analyzer(solid).IsValid()) {
                for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()) ++face_count;
                continue;
            }
            BRepClass3d_SolidClassifier classifier(solid);
            for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()) {
                append_cylindrical_segment(records,TopoDS::Face(fx.Current()),face_count,classifier);
                ++face_count;
            }
        }
        if(solid_count==0) throw std::runtime_error("Native cylinder recognition requires a solid");
        rust::Vec<double> out;
        out.push_back(static_cast<double>(face_count));
        for(double value:records) out.push_back(value);
        return out;
    } catch(const Standard_Failure& failure) {
        throw std::runtime_error(std::string("OCCT cylinder recognition failed: ")+failure.GetMessageString());
    }
}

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
