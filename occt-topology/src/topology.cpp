#include "occt_topology/src/lib.rs.h"
#include "topology.h"

#include <BinTools.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Curve2d.hxx>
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

#include <STEPCAFControl_Reader.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDataStd_Name.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <gp_Trsf.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <GCPnts_AbscissaPoint.hxx>

#include <algorithm>
#include <cstdio>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace drafton_topology {

// Recognition-only topology snapshot. Every index belongs to this single
// serialized solid. No pointer IDs are exported, no sewing or tessellation.
rust::Vec<double> extract_single_solid_topology(rust::Slice<const uint8_t> payload) {
    try {
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        TopExp_Explorer sx(root,TopAbs_SOLID);
        if(!sx.More())throw std::runtime_error("Missing solid");
        const TopoDS_Solid solid=TopoDS::Solid(sx.Current());sx.Next();
        if(sx.More())throw std::runtime_error("Expected one solid");
        // BRepCheck_Analyzer on every solid costs ~0.25 s per 400-face solid
        // (8.5 s CPU on a 35-solid / 15210-face STEP assembly). The solid comes
        // straight from the OCCT STEP transfer and CAD-IR validation plus the
        // AAG build below still reject structurally broken topology.
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> vs,es,fs,ss;
        TopExp::MapShapes(solid,TopAbs_VERTEX,vs);
        TopExp::MapShapes(solid,TopAbs_EDGE,es);
        TopExp::MapShapes(solid,TopAbs_FACE,fs);
        TopExp::MapShapes(solid,TopAbs_SHELL,ss);
        if(ss.Extent()==0)throw std::runtime_error("Missing shell");
        std::vector<int> face_shell(fs.Extent()+1,0);
        for(int si=1;si<=ss.Extent();++si){
            const auto shell=TopoDS::Shell(ss(si));
            if(!shell.Closed())throw std::runtime_error("Open shell in solid");
            for(TopExp_Explorer fx(shell,TopAbs_FACE);fx.More();fx.Next()){
                const int fi=fs.FindIndex(fx.Current());
                if(fi<=0||face_shell[fi]!=0)throw std::runtime_error("Invalid or ambiguous face shell membership");
                face_shell[fi]=si;
            }
        }
        for(int fi=1;fi<=fs.Extent();++fi)if(face_shell[fi]==0)throw std::runtime_error("Face without shell membership");
        rust::Vec<double> out;
        auto put=[&](double v){if(!std::isfinite(v))throw std::runtime_error("Nonfinite topology snapshot");out.push_back(v);};
        auto point=[&](const gp_Pnt& p){put(p.X());put(p.Y());put(p.Z());};
        auto dir=[&](const gp_Dir& d){put(d.X());put(d.Y());put(d.Z());};
        auto orientation=[&](TopAbs_Orientation o){
            if(o!=TopAbs_FORWARD&&o!=TopAbs_REVERSED)throw std::runtime_error("Unsupported topology orientation");
            put(o==TopAbs_FORWARD?0:1);
        };
        put(4);put(vs.Extent());put(es.Extent());put(fs.Extent());put(ss.Extent());
        for(int i=1;i<=vs.Extent();++i){
            const auto v=TopoDS::Vertex(vs(i));point(BRep_Tool::Pnt(v));put(BRep_Tool::Tolerance(v));
        }
        for(int i=1;i<=es.Extent();++i){
            const auto e=TopoDS::Edge(es(i).Oriented(TopAbs_FORWARD));
            const bool degenerated=BRep_Tool::Degenerated(e);
            int kind=0;gp_Pnt o;gp_Dir d(0,0,1),x(1,0,0);double p1=0,p2=0,first=0,last=0;
            if(degenerated){
                // A degenerated edge (typically a pole of a sphere/cone) is still
                // a real topological edge. Preserve its vertex and parameter range.
                kind=4;
                BRep_Tool::Range(e,first,last);
            }else{
                BRepAdaptor_Curve a(e);
                switch(a.GetType()){
                case GeomAbs_Line:{auto q=a.Line();kind=1;o=q.Location();d=q.Direction();break;}
                case GeomAbs_Circle:{auto q=a.Circle();kind=2;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();p1=q.Radius();break;}
                case GeomAbs_Ellipse:{auto q=a.Ellipse();kind=3;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();p1=q.MajorRadius();p2=q.MinorRadius();break;}
                default:kind=4;break;
                }
                first=a.FirstParameter();last=a.LastParameter();
            }
            put(kind);point(o);dir(d);put(p1);put(p2);put(BRep_Tool::Tolerance(e));
            put(first);put(last);dir(x);
            put(degenerated?0:1);
            if(!degenerated){BRepAdaptor_Curve witness(e);for(double fraction:{0.25,0.5,0.75})point(witness.Value(first+(last-first)*fraction));}
            TopoDS_Vertex v1,v2;TopExp::Vertices(e,v1,v2);
            if(v1.IsNull()&&v2.IsNull())throw std::runtime_error("Missing edge vertices");
            if(v1.IsNull())v1=v2;
            if(v2.IsNull())v2=v1;
            put(vs.FindIndex(v1));put(vs.FindIndex(v2));
        }
        for(int si=1;si<=ss.Extent();++si)put(TopoDS::Shell(ss(si)).Closed()?1:0);
        for(int i=1;i<=fs.Extent();++i){
            put(face_shell[i]);
            const auto f=TopoDS::Face(fs(i));BRepAdaptor_Surface a(f);
            int kind=0;gp_Pnt o;gp_Dir d(0,0,1),x(1,0,0);double p1=0,p2=0;bool direct=true;
            switch(a.GetType()){
            case GeomAbs_Plane:{auto q=a.Plane();kind=1;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();direct=q.Position().Direct();break;}
            case GeomAbs_Cylinder:{auto q=a.Cylinder();kind=2;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();direct=q.Position().Direct();p1=q.Radius();break;}
            case GeomAbs_Cone:{auto q=a.Cone();kind=3;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();direct=q.Position().Direct();p1=q.SemiAngle();p2=q.RefRadius();break;}
            case GeomAbs_Sphere:{auto q=a.Sphere();kind=4;o=q.Location();d=q.Position().Direction();x=q.Position().XDirection();direct=q.Position().Direct();p1=q.Radius();break;}
            case GeomAbs_Torus:{auto q=a.Torus();kind=5;o=q.Location();d=q.Axis().Direction();x=q.Position().XDirection();direct=q.Position().Direct();p1=q.MajorRadius();p2=q.MinorRadius();break;}
            default:kind=6;break;
            }
            put(kind);point(o);dir(d);put(p1);put(p2);put(BRep_Tool::Tolerance(f));orientation(f.Orientation());
            dir(x);put(direct?1:0);put(a.IsUPeriodic()?1:0);put(a.IsVPeriodic()?1:0);
            GProp_GProps props;BRepGProp::SurfaceProperties(f,props);put(props.Mass());point(props.CentreOfMass());
            // Orient the face forward for local wire edge orientations.
            const auto forward=TopoDS::Face(f.Oriented(TopAbs_FORWARD));
            const auto outer=BRepTools::OuterWire(forward);
            if(outer.IsNull())throw std::runtime_error("Missing outer wire");
            std::vector<TopoDS_Wire> wires;
            for(TopExp_Explorer wx(forward,TopAbs_WIRE);wx.More();wx.Next())wires.push_back(TopoDS::Wire(wx.Current()));
            put(wires.size());
            for(const auto& w:wires){
                put(w.IsSame(outer)?0:1);put(w.Closed()?1:0);
                std::vector<TopoDS_Edge> uses;
                for(BRepTools_WireExplorer ex(w,forward);ex.More();ex.Next())uses.push_back(ex.Current());
                int raw_count=0;for(TopExp_Explorer ex(w,TopAbs_EDGE);ex.More();ex.Next())++raw_count;
                if(uses.empty()||uses.size()!=static_cast<size_t>(raw_count))throw std::runtime_error("Incomplete wire traversal");
                put(uses.size());
                for(const auto& e:uses){put(es.FindIndex(e));orientation(e.Orientation());}
            }
        }
        return out;
    } catch(const Standard_Failure& e){throw std::runtime_error(e.GetMessageString());}
}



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

// ==================== STEP/XDE reader ====================
//
// Drafton only needs the XDE product/occurrence tree, names and local solids.
// The upstream cadrum reader queries GetColor/GetInstanceColor on every face of
// every definition and occurrence; on a 78 MB / 1726-solid assembly those
// queries hit zero colors yet cost ~60-100 s (XCAF label search per face).
// This reader skips colors entirely (the UI derives display colors from IR)
// and returns solids as BinTools BREP blobs that Rust turns into `Solid`s via
// `Solid::read_brep`.

static const uint32_t kNoIndex = std::numeric_limits<uint32_t>::max();

static std::string xde_label_utf8(const TDF_Label& label) {
    Handle(TDataStd_Name) name_attribute;
    if (!label.FindAttribute(TDataStd_Name::GetID(), name_attribute)) return {};
    const TCollection_ExtendedString& extended = name_attribute->Get();
    std::vector<char> utf8(static_cast<size_t>(extended.LengthOfCString()) + 1, '\0');
    Standard_PCharacter buffer = utf8.data();
    extended.ToUTF8CString(buffer);
    return std::string(utf8.data());
}

// Recover solids from disjoint shells / loose faces the same way the cadrum
// reader does. Normal STEP definitions have no orphan faces and pass through
// without running the sewing algorithm.
static TopoDS_Shape sew_orphan_faces(const TopoDS_Shape& compound) {
    std::unordered_set<const TopoDS_TShape*> in_solid;
    std::vector<TopoDS_Shape> existing_solids;
    for (TopExp_Explorer sx(compound, TopAbs_SOLID); sx.More(); sx.Next()) {
        existing_solids.push_back(sx.Current());
        for (TopExp_Explorer fx(sx.Current(), TopAbs_FACE); fx.More(); fx.Next()) {
            in_solid.insert(fx.Current().TShape().get());
        }
    }
    BRepBuilderAPI_Sewing sewer(Precision::Confusion());
    bool has_orphans = false;
    for (TopExp_Explorer fx(compound, TopAbs_FACE); fx.More(); fx.Next()) {
        if (in_solid.count(fx.Current().TShape().get()) == 0) {
            sewer.Add(fx.Current());
            has_orphans = true;
        }
    }
    if (!has_orphans) return compound;
    sewer.Perform();
    const TopoDS_Shape sewn = sewer.SewedShape();
    BRep_Builder builder;
    TopoDS_Compound result;
    builder.MakeCompound(result);
    for (const auto& solid : existing_solids) builder.Add(result, solid);
    for (TopExp_Explorer sx(sewn, TopAbs_SHELL); sx.More(); sx.Next()) {
        BRepBuilderAPI_MakeSolid maker(TopoDS::Shell(sx.Current()));
        if (maker.IsDone()) builder.Add(result, maker.Solid());
    }
    return result;
}

struct StepXdeCollector {
    StepXdeAssembly out;
    std::vector<TDF_Label> definition_labels;
    std::vector<TopLoc_Location> definition_locations;
    std::vector<TDF_Label> assembly_stack;

    void write_matrix(uint32_t node_index, const TopLoc_Location& location) {
        const gp_Trsf& transform = location.Transformation();
        for (int row = 1; row <= 3; ++row) {
            for (int column = 1; column <= 4; ++column) {
                out.occurrence_transform[node_index * 12 + static_cast<size_t>((row - 1) * 4 + (column - 1))] =
                    transform.Value(row, column);
            }
        }
    }

    uint32_t find_definition(const TDF_Label& label) const {
        for (size_t index = 0; index < definition_labels.size(); ++index) {
            if (definition_labels[index].IsEqual(label)) return static_cast<uint32_t>(index);
        }
        return kNoIndex;
    }

    void push_solid(const TopoDS_Solid& solid) {
        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound);
        builder.Add(compound, solid);
        std::ostringstream stream(std::ios::binary);
        BinTools::Write(compound, stream, false, false, BinTools_FormatVersion_CURRENT);
        const std::string bytes = stream.str();
        out.solid_offset.push_back(static_cast<uint64_t>(out.brep_bytes.size()));
        out.solid_length.push_back(static_cast<uint64_t>(bytes.size()));
        out.brep_bytes.reserve(out.brep_bytes.size() + bytes.size());
        for (const char byte : bytes) out.brep_bytes.push_back(static_cast<uint8_t>(byte));
    }

    uint32_t append(const TDF_Label& source_label, uint32_t parent_index,
                    const TopLoc_Location& parent_location, bool is_component) {
        TDF_Label definition_label = source_label;
        TopLoc_Location world_location = parent_location;
        if (is_component) {
            TDF_Label referred_label;
            if (!XCAFDoc_ShapeTool::GetReferredShape(source_label, referred_label) || referred_label.IsNull()) {
                throw std::runtime_error("STEP XDE assembly component has no referred definition");
            }
            definition_label = referred_label;
            world_location = parent_location * XCAFDoc_ShapeTool::GetLocation(source_label);
        }
        const bool is_assembly = XCAFDoc_ShapeTool::IsAssembly(definition_label);
        if (is_assembly && std::any_of(assembly_stack.begin(), assembly_stack.end(),
                [&](const TDF_Label& ancestor) { return ancestor.IsEqual(definition_label); })) {
            throw std::runtime_error("STEP XDE contains a cyclic nested assembly reference");
        }

        std::string name = xde_label_utf8(source_label);
        if (name.empty() && is_component) name = xde_label_utf8(definition_label);
        if (name.empty()) name = is_assembly ? "Assembly" : "Part";

        const uint32_t node_index = static_cast<uint32_t>(out.occurrence_names.size());
        out.occurrence_names.push_back(rust::String(name));
        out.occurrence_parent.push_back(parent_index);
        out.occurrence_definition.push_back(kNoIndex);
        out.occurrence_is_assembly.push_back(is_assembly ? 1 : 0);
        for (int i = 0; i < 12; ++i) out.occurrence_transform.push_back(0.0);

        if (is_assembly) {
            const TopoDS_Shape assembly_shape = XCAFDoc_ShapeTool::GetShape(definition_label);
            if (!assembly_shape.IsNull()) world_location = world_location * assembly_shape.Location();
            write_matrix(node_index, world_location);
            assembly_stack.push_back(definition_label);
            TDF_LabelSequence components;
            if (!XCAFDoc_ShapeTool::GetComponents(definition_label, components, false)) {
                assembly_stack.pop_back();
                throw std::runtime_error("STEP XDE assembly has no readable component sequence");
            }
            for (int index = 1; index <= components.Length(); ++index) {
                append(components.Value(index), node_index, world_location, true);
            }
            assembly_stack.pop_back();
            return node_index;
        }

        const TopoDS_Shape definition_shape = XCAFDoc_ShapeTool::GetShape(definition_label);
        if (definition_shape.IsNull()) {
            write_matrix(node_index, world_location);
            return node_index;
        }

        uint32_t definition_id = find_definition(definition_label);
        if (definition_id == kNoIndex) {
            const TopLoc_Location definition_location = definition_shape.Location();
            TopoDS_Shape local_shape = definition_shape;
            local_shape.Location(TopLoc_Location());
            const TopoDS_Shape recovered = sew_orphan_faces(local_shape);
            const uint32_t solid_start = static_cast<uint32_t>(out.solid_offset.size());
            for (TopExp_Explorer explorer(recovered, TopAbs_SOLID); explorer.More(); explorer.Next()) {
                push_solid(TopoDS::Solid(explorer.Current()));
            }
            const uint32_t solid_count = static_cast<uint32_t>(out.solid_offset.size()) - solid_start;
            std::string definition_name = xde_label_utf8(definition_label);
            if (definition_name.empty()) definition_name = name;
            out.definition_names.push_back(rust::String(definition_name));
            out.definition_solid_start.push_back(solid_start);
            out.definition_solid_count.push_back(solid_count);
            definition_id = static_cast<uint32_t>(definition_labels.size());
            definition_labels.push_back(definition_label);
            definition_locations.push_back(definition_location);
        }

        out.occurrence_definition[node_index] = definition_id;
        world_location = world_location * definition_locations[definition_id];
        write_matrix(node_index, world_location);
        return node_index;
    }
};

StepXdeAssembly read_step_xde(rust::Str path) {
    try {
        STEPCAFControl_Reader reader;
        reader.SetNameMode(true);
        reader.SetColorMode(false);
        reader.SetLayerMode(false);
        reader.SetPropsMode(false);
        const std::string file(path.data(), path.size());
        if (reader.ReadFile(file.c_str()) != IFSelect_RetDone) {
            throw std::runtime_error("STEPCAFControl_Reader could not read the file");
        }
        Handle(TDocStd_Document) document;
        Handle(XCAFApp_Application) application = XCAFApp_Application::GetApplication();
        application->NewDocument("MDTV-XCAF", document);
        if (document.IsNull() || !reader.Transfer(document)) {
            throw std::runtime_error("STEPCAFControl_Reader could not transfer the XDE document");
        }
        Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(document->Main());
        if (shape_tool.IsNull()) throw std::runtime_error("XDE document has no shape tool");
        TDF_LabelSequence free_shapes;
        shape_tool->GetFreeShapes(free_shapes);
        if (free_shapes.IsEmpty()) throw std::runtime_error("STEP file contains no free XDE shapes");

        StepXdeCollector collector;
        const TopLoc_Location identity;
        for (int index = 1; index <= free_shapes.Length(); ++index) {
            collector.append(free_shapes.Value(index), kNoIndex, identity, false);
        }
        return std::move(collector.out);
    } catch (const Standard_Failure& failure) {
        throw std::runtime_error(std::string("STEP/XDE read failed: ") + failure.GetMessageString());
    }
}

// ==================== gAAG feature extractor (AAGNet upstream contract) ====================
//
// Reproduces AAGNet's AAGExtractor.py + occwl pipeline for a single solid:
//   1. scale_solid_to_unit_box(copy=True): BRepBndLib::AddOptimal ->
//      center on origin, uniform scale so the longest box side spans [-1, 1].
//   2. Directed face adjacency graph (occwl.graph.face_adjacency):
//      nodes in TopExp::MapShapes(FACE) order; for every edge (MapShapes(EDGE)
//      order) with a 3D curve and exactly two adjacent faces, the left/right
//      faces are determined by the wire traversal orientation and two directed
//      rows (left->right, right->left) are inserted. Like networkx.DiGraph,
//      an already present ordered face pair keeps its insertion position and
//      its attributes are replaced.
//   3. Face attributes [Plane, Cylinder, Cone, Sphere, Torus, Area,
//      RationalNurbs, CentroidX, CentroidY, CentroidZ].
//   4. Edge attributes [Concave, Convex, Smooth, Length, Circular, Closed,
//      Elliptical, NonRationalBSpline, RationalBSpline, Straight,
//      NonRationalBSpline, RationalBSpline] (the upstream schema lists the two
//      BSpline flags twice).
//   5. Face UV grid 7 x 5 x 5 (point xyz, normal xyz, inside mask), reversed
//      along u for reversed faces, flattened channel-first [7][u][v].
//
// Output protocol (version 1, flat f64):
//   [1, face_count, directed_edge_count]
//   face rows (MapShapes(FACE) order): 10 face attributes, 175 grid values
//   edge rows (insertion order): src, dst, 12 edge attributes

namespace {

gp_XYZ gaag_face_point(const TopoDS_Face& face, double u, double v) {
    TopLoc_Location location;
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face, location);
    if (surface.IsNull()) throw std::runtime_error("gAAG face has no surface");
    gp_Pnt point = surface->Value(u, v);
    if (!location.IsIdentity()) point.Transform(location.Transformation());
    return point.XYZ();
}

gp_XYZ gaag_face_normal(const TopoDS_Face& face, double u, double v) {
    TopLoc_Location location;
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face, location);
    if (surface.IsNull()) return gp_XYZ(0.0, 0.0, 0.0);
    GeomLProp_SLProps properties(surface, u, v, 1, 1e-9);
    if (!properties.IsNormalDefined()) return gp_XYZ(0.0, 0.0, 0.0);
    gp_Dir normal = properties.Normal();
    if (!location.IsIdentity()) normal = normal.Transformed(location.Transformation());
    if (face.Orientation() == TopAbs_REVERSED) normal.Reverse();
    return normal.XYZ();
}

// occwl.Face.is_left_of(edge): a face lies on the left of the edge when its
// wire traversal uses the same edge orientation as the queried oriented edge.
bool gaag_is_left_of(const TopoDS_Face& face, const TopoDS_Edge& edge, bool edge_reversed) {
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> wires;
    TopExp::MapShapes(face, TopAbs_WIRE, wires);
    for (int index = 1; index <= wires.Extent(); ++index) {
        const TopoDS_Wire wire = TopoDS::Wire(wires(index));
        for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
            const TopoDS_Edge candidate = TopoDS::Edge(explorer.Current());
            if (!candidate.IsSame(edge)) continue;
            const bool candidate_reversed = candidate.Orientation() == TopAbs_REVERSED;
            if (candidate_reversed == edge_reversed) return true;
        }
    }
    return false;
}

bool gaag_find_left_right(const std::vector<TopoDS_Face>& faces, const TopoDS_Edge& edge,
                          bool edge_reversed, TopoDS_Face& left, TopoDS_Face& right) {
    if (faces.empty()) return false;
    const TopoDS_Face& face1 = faces[0];
    const TopoDS_Face& face2 = faces.size() == 1 ? faces[0] : faces[1];
    if (gaag_is_left_of(face1, edge, edge_reversed)) {
        if (!face1.IsSame(face2) && gaag_is_left_of(face2, edge, edge_reversed)) return false;
        left = face1;
        right = face2;
        return true;
    }
    if (!gaag_is_left_of(face2, edge, edge_reversed)) return false;
    left = face2;
    right = face1;
    return true;
}

// occwl EdgeDataExtractor with use_arclength_params=False (10 uniform samples).
// Returns EdgeConvexity: 1 concave, 2 convex, 3 smooth, 0 unknown.
double gaag_edge_convexity(const TopoDS_Edge& edge, const TopoDS_Face& left_face,
                           const TopoDS_Face& right_face, bool edge_reversed) {
    try {
        BRepAdaptor_Curve curve(edge);
        if (!curve.Is3DCurve()) return 0.0;
        const double first = curve.FirstParameter();
        const double last = curve.LastParameter();
        if (!std::isfinite(first) || !std::isfinite(last) || first > last) return 0.0;
        BRepAdaptor_Curve2d left_pcurve(edge, left_face);
        BRepAdaptor_Curve2d right_pcurve(edge, right_face);
        std::array<double, 10> parameters{};
        for (int sample = 0; sample < 10; ++sample) {
            parameters[sample] = first + (last - first) * (static_cast<double>(sample) / 9.0);
        }
        if (edge_reversed) std::reverse(parameters.begin(), parameters.end());
        double dot_sum = 0.0;
        double cross_sum = 0.0;
        for (const double parameter : parameters) {
            gp_Pnt point;
            gp_Vec tangent;
            curve.D1(parameter, point, tangent);
            const double magnitude = tangent.Magnitude();
            if (!(magnitude > 0.0) || !std::isfinite(magnitude)) return 0.0;
            tangent /= magnitude;
            if (edge_reversed) tangent.Reverse();
            gp_Pnt2d left_uv;
            gp_Pnt2d right_uv;
            left_pcurve.D0(parameter, left_uv);
            right_pcurve.D0(parameter, right_uv);
            const gp_XYZ left_normal = gaag_face_normal(left_face, left_uv.X(), left_uv.Y());
            const gp_XYZ right_normal = gaag_face_normal(right_face, right_uv.X(), right_uv.Y());
            dot_sum += left_normal.Dot(right_normal);
            cross_sum += left_normal.Crossed(right_normal).Dot(tangent.XYZ());
        }
        if (dot_sum / 10.0 > std::cos(0.0872664626)) return 3.0; // smooth: 5 degree tolerance
        return cross_sum > 0.0 ? 2.0 : 1.0;
    } catch (const Standard_Failure&) {
        return 0.0;
    }
}

std::array<double, 12> gaag_edge_attributes(const TopoDS_Edge& edge,
                                            const std::vector<TopoDS_Face>& adjacent_faces,
                                            bool edge_reversed) {
    std::array<double, 12> attributes{};
    double convexity = 0.0;
    TopoDS_Face left;
    TopoDS_Face right;
    if (gaag_find_left_right(adjacent_faces, edge, edge_reversed, left, right)) {
        convexity = gaag_edge_convexity(edge, left, right, edge_reversed);
    }
    attributes[0] = convexity == 1.0 ? 1.0 : 0.0; // Concave edge
    attributes[1] = convexity == 2.0 ? 1.0 : 0.0; // Convex edge
    attributes[2] = convexity == 3.0 ? 1.0 : 0.0; // Smooth
    GProp_GProps properties;
    BRepGProp::LinearProperties(edge, properties);
    attributes[3] = properties.Mass(); // EdgeLengthAttribute
    BRepAdaptor_Curve curve(edge);
    const GeomAbs_CurveType type = curve.GetType();
    attributes[4] = type == GeomAbs_Circle ? 1.0 : 0.0; // CircularEdgeAttribute
    attributes[5] = BRep_Tool::IsClosed(edge) ? 1.0 : 0.0; // ClosedEdgeAttribute
    attributes[6] = type == GeomAbs_Ellipse ? 1.0 : 0.0; // EllipticalEdgeAttribute
    const bool bspline = type == GeomAbs_BSplineCurve;
    const bool rational = bspline && curve.IsRational();
    attributes[7] = (bspline && !rational) ? 1.0 : 0.0; // NonRationalBSplineEdgeAttribute
    attributes[8] = rational ? 1.0 : 0.0; // RationalBSplineEdgeAttribute
    attributes[9] = type == GeomAbs_Line ? 1.0 : 0.0; // StraightEdgeAttribute
    attributes[10] = attributes[7];
    attributes[11] = attributes[8];
    return attributes;
}

std::array<double, 10> gaag_face_attributes(const TopoDS_Face& face) {
    std::array<double, 10> attributes{};
    BRepAdaptor_Surface surface(face);
    const GeomAbs_SurfaceType type = surface.GetType();
    attributes[0] = type == GeomAbs_Plane ? 1.0 : 0.0;
    attributes[1] = type == GeomAbs_Cylinder ? 1.0 : 0.0;
    attributes[2] = type == GeomAbs_Cone ? 1.0 : 0.0;
    attributes[3] = type == GeomAbs_Sphere ? 1.0 : 0.0;
    attributes[4] = type == GeomAbs_Torus ? 1.0 : 0.0;
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(face, properties);
    attributes[5] = properties.Mass();
    bool rational = false;
    if (type == GeomAbs_BSplineSurface) {
        const auto bspline = surface.BSpline();
        rational = !bspline.IsNull() && (bspline->IsURational() || bspline->IsVRational());
    } else if (type == GeomAbs_BezierSurface) {
        const auto bezier = surface.Bezier();
        rational = !bezier.IsNull() && (bezier->IsURational() || bezier->IsVRational());
    }
    attributes[6] = rational ? 1.0 : 0.0;
    const gp_Pnt centroid = properties.CentreOfMass();
    attributes[7] = centroid.X();
    attributes[8] = centroid.Y();
    attributes[9] = centroid.Z();
    return attributes;
}

} // namespace

rust::Vec<double> extract_gaag_graph(rust::Slice<const uint8_t> payload) {
    try {
        if (payload.size() == 0) throw std::runtime_error("Empty OCCT solid payload");
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()), payload.size())};
        BinTools::Read(root, input);
        if (root.IsNull()) throw std::runtime_error("Null OCCT solid payload");
        TopExp_Explorer solid_explorer(root, TopAbs_SOLID);
        if (!solid_explorer.More()) throw std::runtime_error("Missing solid");
        const TopoDS_Solid solid = TopoDS::Solid(solid_explorer.Current());
        solid_explorer.Next();
        if (solid_explorer.More()) throw std::runtime_error("gAAG extraction expects exactly one solid");

        // scale_solid_to_unit_box(copy=True)
        Bnd_Box box;
        BRepBndLib::AddOptimal(solid, box, true, false);
        if (box.IsVoid()) throw std::runtime_error("Solid has a void bounding box");
        double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        const gp_Pnt center((xmin + xmax) * 0.5, (ymin + ymax) * 0.5, (zmin + zmax) * 0.5);
        const double longest = std::max({xmax - xmin, ymax - ymin, zmax - zmin});
        if (!(longest > 0.0) || !std::isfinite(longest)) throw std::runtime_error("Degenerate solid bounding box");
        gp_Trsf move_to_center;
        move_to_center.SetTranslation(gp_Vec(center, gp_Pnt(0.0, 0.0, 0.0)));
        gp_Trsf scale;
        scale.SetScale(gp_Pnt(0.0, 0.0, 0.0), 2.0 / longest);
        const gp_Trsf transform_trsf = scale.Multiplied(move_to_center);
        BRepBuilderAPI_Transform transform(transform_trsf);
        transform.Perform(solid, true);
        const TopoDS_Shape scaled = transform.ModifiedShape(solid);

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> face_map;
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edge_map;
        TopExp::MapShapes(scaled, TopAbs_FACE, face_map);
        TopExp::MapShapes(scaled, TopAbs_EDGE, edge_map);
        if (face_map.Extent() == 0) throw std::runtime_error("Solid has no faces");
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndUniqueAncestors(scaled, TopAbs_EDGE, TopAbs_FACE, edge_faces, false);

        // Oriented edges used by any wire (EntityMapper.oriented_edge_map).
        std::unordered_set<uintptr_t> oriented_edges;
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> wire_map;
        TopExp::MapShapes(scaled, TopAbs_WIRE, wire_map);
        for (int index = 1; index <= wire_map.Extent(); ++index) {
            const TopoDS_Wire wire = TopoDS::Wire(wire_map(index));
            for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(explorer.Current());
                const uintptr_t key = reinterpret_cast<uintptr_t>(edge.TShape().get()) * 2u
                    + (edge.Orientation() == TopAbs_REVERSED ? 1u : 0u);
                oriented_edges.insert(key);
            }
        }

        struct DirectedEdgeRow {
            int src;
            int dst;
            std::array<double, 12> attributes;
        };
        std::vector<DirectedEdgeRow> rows;
        std::unordered_map<uint64_t, size_t> row_by_pair;
        auto insert_directed = [&](int src, int dst, const std::array<double, 12>& attributes) {
            const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(src)) << 32)
                | static_cast<uint32_t>(dst);
            const auto existing = row_by_pair.find(key);
            if (existing == row_by_pair.end()) {
                row_by_pair.emplace(key, rows.size());
                rows.push_back(DirectedEdgeRow{src, dst, attributes});
            } else {
                rows[existing->second].attributes = attributes;
            }
        };

        for (int index = 1; index <= edge_map.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edge_map(index));
            BRepAdaptor_Curve curve(edge);
            if (!curve.Is3DCurve()) continue; // has_curve() == false (e.g. cone apex / pole edge)
            std::vector<TopoDS_Face> adjacent;
            if (edge_faces.Contains(edge)) {
                for (const TopoDS_Shape& face_shape : edge_faces.FindFromKey(edge)) {
                    adjacent.push_back(TopoDS::Face(face_shape));
                }
            }
            if (adjacent.size() < 2) continue; // seams are skipped (self_loops=False)
            if (adjacent.size() > 2) throw std::runtime_error("gAAG extraction requires a manifold solid (edge incident to more than two faces)");
            const bool edge_reversed = edge.Orientation() == TopAbs_REVERSED;
            const uintptr_t tshape_key = reinterpret_cast<uintptr_t>(edge.TShape().get()) * 2u;
            const uintptr_t forward_key = tshape_key + (edge_reversed ? 1u : 0u);
            const uintptr_t reverse_key = tshape_key + (edge_reversed ? 0u : 1u);
            if (oriented_edges.count(forward_key) == 0 || oriented_edges.count(reverse_key) == 0) continue;
            TopoDS_Face left;
            TopoDS_Face right;
            if (!gaag_find_left_right(adjacent, edge, edge_reversed, left, right)) continue;
            const int left_index = face_map.FindIndex(left) - 1;
            const int right_index = face_map.FindIndex(right) - 1;
            if (left_index < 0 || right_index < 0) continue;
            const std::array<double, 12> attributes = gaag_edge_attributes(edge, adjacent, edge_reversed);
            insert_directed(left_index, right_index, attributes);
            insert_directed(right_index, left_index, attributes);
        }

        rust::Vec<double> out;
        auto put = [&](double value) {
            if (!std::isfinite(value)) throw std::runtime_error("Non-finite gAAG feature value");
            out.push_back(value);
        };
        out.push_back(1.0); // protocol version
        out.push_back(static_cast<double>(face_map.Extent()));
        out.push_back(static_cast<double>(rows.size()));
        for (int index = 1; index <= face_map.Extent(); ++index) {
            const TopoDS_Face face = TopoDS::Face(face_map(index));
            for (const double value : gaag_face_attributes(face)) put(value);
            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            BRepTools::UVBounds(face, umin, umax, vmin, vmax);
            if (!std::isfinite(umin) || !std::isfinite(umax) || !std::isfinite(vmin) || !std::isfinite(vmax)) {
                throw std::runtime_error("Face has non-finite UV bounds");
            }
            BRepTopAdaptor_FClass2d classifier(face, 1e-9);
            double grid[5][5][7];
            for (int u_index = 0; u_index < 5; ++u_index) {
                const double u = umin + (umax - umin) * (static_cast<double>(u_index) / 4.0);
                for (int v_index = 0; v_index < 5; ++v_index) {
                    const double v = vmin + (vmax - vmin) * (static_cast<double>(v_index) / 4.0);
                    const gp_XYZ point = gaag_face_point(face, u, v);
                    const gp_XYZ normal = gaag_face_normal(face, u, v);
                    const bool inside = classifier.Perform(gp_Pnt2d(u, v)) == TopAbs_IN;
                    grid[u_index][v_index][0] = point.X();
                    grid[u_index][v_index][1] = point.Y();
                    grid[u_index][v_index][2] = point.Z();
                    grid[u_index][v_index][3] = normal.X();
                    grid[u_index][v_index][4] = normal.Y();
                    grid[u_index][v_index][5] = normal.Z();
                    grid[u_index][v_index][6] = inside ? 1.0 : 0.0;
                }
            }
            const bool reversed = face.Orientation() == TopAbs_REVERSED;
            for (int channel = 0; channel < 7; ++channel) {
                for (int u_index = 0; u_index < 5; ++u_index) {
                    const int source_u = reversed ? 4 - u_index : u_index;
                    for (int v_index = 0; v_index < 5; ++v_index) {
                        put(grid[source_u][v_index][channel]);
                    }
                }
            }
        }
        for (const auto& row : rows) {
            put(static_cast<double>(row.src));
            put(static_cast<double>(row.dst));
            for (const double value : row.attributes) put(value);
        }
        return out;
    } catch (const Standard_Failure& failure) {
        throw std::runtime_error(std::string("gAAG extraction failed: ") + failure.GetMessageString());
    }
}


// Process-selection GNN graph attributes (mirrors upstream generator
// graph_utils/Face_Attr.py + Edge_Attr.py). See AAG-rs docs/ai/phase3-process-gnn.md.
namespace {
double process_scale(double min_value, double max_value, double ratio, double value) {
    const double span = max_value - min_value;
    if (!(std::fabs(span) > 1e-12)) return ratio;
    return (2.0 * (value - min_value) / span - 1.0) * ratio;
}

gp_XYZ process_curve_tangent(const BRepAdaptor_Curve& curve, double parameter, bool reversed) {
    gp_Pnt point;
    gp_Vec tangent;
    curve.D1(parameter, point, tangent);
    if (!(tangent.Magnitude() > 1e-12)) return gp_XYZ(0.0, 0.0, 0.0);
    tangent /= tangent.Magnitude();
    if (reversed) tangent.Reverse();
    return tangent.XYZ();
}
} // namespace

rust::Vec<double> extract_process_graph(rust::Slice<const uint8_t> payload) {
    try {
        if (payload.size() == 0) throw std::runtime_error("Empty OCCT solid payload");
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()), payload.size())};
        BinTools::Read(root, input);
        if (root.IsNull()) throw std::runtime_error("Null OCCT solid payload");
        TopExp_Explorer solid_explorer(root, TopAbs_SOLID);
        if (!solid_explorer.More()) throw std::runtime_error("Missing solid");
        const TopoDS_Solid solid = TopoDS::Solid(solid_explorer.Current());
        solid_explorer.Next();
        if (solid_explorer.More()) throw std::runtime_error("process graph extraction expects exactly one solid");

        Bnd_Box box;
        BRepBndLib::AddOptimal(solid, box, true, false);
        if (box.IsVoid()) throw std::runtime_error("Solid has a void bounding box");
        double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        const double x_len = xmax - xmin;
        const double y_len = ymax - ymin;
        const double z_len = zmax - zmin;
        const double max_len = std::max({x_len, y_len, z_len});
        if (!(max_len > 0.0) || !std::isfinite(max_len)) throw std::runtime_error("Degenerate solid bounding box");
        const double x_ratio = x_len / max_len;
        const double y_ratio = y_len / max_len;
        const double z_ratio = z_len / max_len;

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> face_map;
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edge_map;
        TopExp::MapShapes(solid, TopAbs_FACE, face_map);
        TopExp::MapShapes(solid, TopAbs_EDGE, edge_map);
        if (face_map.Extent() == 0) throw std::runtime_error("Solid has no faces");
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndUniqueAncestors(solid, TopAbs_EDGE, TopAbs_FACE, edge_faces, false);

        BRepClass3d_SolidClassifier classifier(solid);
        struct EdgeRow {
            int src;
            int dst;
            std::array<double, 16> attributes;
        };
        std::vector<EdgeRow> edge_rows;

        for (int index = 1; index <= edge_map.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edge_map(index));
            BRepAdaptor_Curve curve(edge);
            if (!curve.Is3DCurve()) continue;
            std::vector<TopoDS_Face> adjacent;
            if (edge_faces.Contains(edge)) {
                for (const TopoDS_Shape& face_shape : edge_faces.FindFromKey(edge)) {
                    adjacent.push_back(TopoDS::Face(face_shape));
                }
            }
            if (adjacent.empty() || adjacent.size() > 2) continue; // non-manifold edges are not in the training graphs
            int left_index = face_map.FindIndex(adjacent[0]) - 1;
            int right_index = left_index;
            if (left_index < 0) continue;
            if (adjacent.size() == 2) {
                right_index = face_map.FindIndex(adjacent[1]) - 1;
                if (right_index < 0) continue;
            }
            const bool reversed = edge.Orientation() == TopAbs_REVERSED;
            double convexity = 0.0;
            TopoDS_Face left_face;
            TopoDS_Face right_face;
            if (adjacent.size() == 2
                && gaag_find_left_right(adjacent, edge, reversed, left_face, right_face)) {
                const double kind = gaag_edge_convexity(edge, left_face, right_face, reversed);
                if (kind == 1.0) convexity = 1.0;       // concave
                else if (kind == 2.0) convexity = -1.0; // convex
            }
            const double first = curve.FirstParameter();
            const double last = curve.LastParameter();
            if (!std::isfinite(first) || !std::isfinite(last) || first > last) continue;
            const double mid = (first + last) * 0.5;
            gp_Pnt center;
            gp_Vec tangent;
            curve.D1(mid, center, tangent);
            if (tangent.Magnitude() > 1e-12) tangent /= tangent.Magnitude();
            if (reversed) tangent.Reverse();
            const gp_Pnt first_point = curve.Value(first);
            const gp_Pnt last_point = curve.Value(last);
            const double length = GCPnts_AbscissaPoint::Length(curve, first, last);
            const double curve_type = static_cast<double>(static_cast<int>(curve.GetType()));
            std::array<double, 16> attributes{};
            attributes[0] = convexity;
            attributes[1] = process_scale(0.0, 8.0, 1.0, curve_type);
            attributes[2] = curve.IsClosed() ? 1.0 : -1.0;
            attributes[3] = process_scale(xmin, xmax, x_ratio, center.X());
            attributes[4] = process_scale(ymin, ymax, y_ratio, center.Y());
            attributes[5] = process_scale(zmin, zmax, z_ratio, center.Z());
            attributes[6] = tangent.X();
            attributes[7] = tangent.Y();
            attributes[8] = tangent.Z();
            attributes[9] = process_scale(xmin, xmax, x_ratio, first_point.X());
            attributes[10] = process_scale(ymin, ymax, y_ratio, first_point.Y());
            attributes[11] = process_scale(zmin, zmax, z_ratio, first_point.Z());
            attributes[12] = process_scale(xmin, xmax, x_ratio, last_point.X());
            attributes[13] = process_scale(ymin, ymax, y_ratio, last_point.Y());
            attributes[14] = process_scale(zmin, zmax, z_ratio, last_point.Z());
            attributes[15] = length;
            edge_rows.push_back(EdgeRow{left_index, right_index, attributes});
        }

        rust::Vec<double> out;
        auto put = [&](double value) {
            if (!std::isfinite(value)) throw std::runtime_error("Non-finite process graph feature value");
            out.push_back(value);
        };
        put(1.0);
        put(static_cast<double>(face_map.Extent()));
        put(static_cast<double>(edge_rows.size()));

        for (int index = 1; index <= face_map.Extent(); ++index) {
            const TopoDS_Face face = TopoDS::Face(face_map(index));
            BRepAdaptor_Surface surface(face);
            const double surface_type = static_cast<double>(static_cast<int>(surface.GetType()));
            GProp_GProps properties;
            BRepGProp::SurfaceProperties(face, properties);
            const double area = properties.Mass();
            const gp_Pnt centroid = properties.CentreOfMass();
            classifier.Perform(centroid, 1e-3);
            const double state = static_cast<double>(static_cast<int>(classifier.State()));
            double nx = 0.0, ny = 0.0, nz = 0.0;
            Handle(Geom_Surface) geom_surface = BRep_Tool::Surface(face);
            if (!geom_surface.IsNull()) {
                GeomAPI_ProjectPointOnSurf projector(centroid, geom_surface);
                if (projector.IsDone()) {
                    double u = 0.0, v = 0.0;
                    projector.LowerDistanceParameters(u, v);
                    GeomLProp_SLProps normal_props(geom_surface, u, v, 1, 1e-5);
                    if (normal_props.IsNormalDefined()) {
                        const gp_Dir normal = normal_props.Normal();
                        nx = normal.X();
                        ny = normal.Y();
                        nz = normal.Z();
                    }
                }
            }
            const double u_length = surface.LastUParameter() - surface.FirstUParameter();
            const double v_length = surface.LastVParameter() - surface.FirstVParameter();
            const double ratio = (std::fabs(v_length) > 1e-12) ? (u_length / v_length) : 0.0;
            std::array<double, 10> attributes{};
            attributes[0] = process_scale(0.0, 10.0, 1.0, surface_type);
            attributes[1] = process_scale(0.0, 3.0, 1.0, state);
            attributes[2] = process_scale(xmin, xmax, x_ratio, centroid.X());
            attributes[3] = process_scale(ymin, ymax, y_ratio, centroid.Y());
            attributes[4] = process_scale(zmin, zmax, z_ratio, centroid.Z());
            attributes[5] = nx;
            attributes[6] = ny;
            attributes[7] = nz;
            attributes[8] = ratio;
            attributes[9] = area;
            for (const double value : attributes) put(value);
        }
        for (const auto& row : edge_rows) {
            put(static_cast<double>(row.src));
            put(static_cast<double>(row.dst));
            for (const double value : row.attributes) put(value);
        }
        return out;
    } catch (const Standard_Failure& failure) {
        throw std::runtime_error(std::string("process graph extraction failed: ") + failure.GetMessageString());
    }
}

} // namespace drafton_topology
