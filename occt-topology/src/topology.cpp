#include "occt_topology/src/lib.rs.h"
#include "topology.h"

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
        if(sx.More()||!BRepCheck_Analyzer(solid).IsValid())throw std::runtime_error("Expected one valid solid");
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


} // namespace drafton_topology
