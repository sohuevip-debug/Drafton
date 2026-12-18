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
        put(2);put(vs.Extent());put(es.Extent());put(fs.Extent());put(ss.Extent());
        for(int i=1;i<=vs.Extent();++i){
            const auto v=TopoDS::Vertex(vs(i));point(BRep_Tool::Pnt(v));put(BRep_Tool::Tolerance(v));
        }
        for(int i=1;i<=es.Extent();++i){
            const auto e=TopoDS::Edge(es(i).Oriented(TopAbs_FORWARD));
            const bool degenerated=BRep_Tool::Degenerated(e);
            int kind=0;gp_Pnt o;gp_Dir d(0,0,1);double p1=0,p2=0,first=0,last=0;
            if(degenerated){
                // A degenerated edge (typically a pole of a sphere/cone) is still
                // a real topological edge. Preserve its vertex and parameter range.
                kind=4;
                BRep_Tool::Range(e,first,last);
            }else{
                BRepAdaptor_Curve a(e);
                switch(a.GetType()){
                case GeomAbs_Line:{auto q=a.Line();kind=1;o=q.Location();d=q.Direction();break;}
                case GeomAbs_Circle:{auto q=a.Circle();kind=2;o=q.Location();d=q.Axis().Direction();p1=q.Radius();break;}
                case GeomAbs_Ellipse:{auto q=a.Ellipse();kind=3;o=q.Location();d=q.Axis().Direction();p1=q.MajorRadius();p2=q.MinorRadius();break;}
                default:kind=4;break;
                }
                first=a.FirstParameter();last=a.LastParameter();
            }
            put(kind);point(o);dir(d);put(p1);put(p2);put(BRep_Tool::Tolerance(e));
            put(first);put(last);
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
            int kind=0;gp_Pnt o;gp_Dir d(0,0,1);double p1=0,p2=0;
            switch(a.GetType()){
            case GeomAbs_Plane:{auto q=a.Plane();kind=1;o=q.Location();d=q.Axis().Direction();break;}
            case GeomAbs_Cylinder:{auto q=a.Cylinder();kind=2;o=q.Location();d=q.Axis().Direction();p1=q.Radius();break;}
            case GeomAbs_Cone:{auto q=a.Cone();kind=3;o=q.Apex();d=q.Axis().Direction();p1=q.SemiAngle();break;}
            case GeomAbs_Sphere:{auto q=a.Sphere();kind=4;o=q.Location();p1=q.Radius();break;}
            case GeomAbs_Torus:{auto q=a.Torus();kind=5;o=q.Location();d=q.Axis().Direction();p1=q.MajorRadius();p2=q.MinorRadius();break;}
            default:kind=6;break;
            }
            put(kind);point(o);dir(d);put(p1);put(p2);put(BRep_Tool::Tolerance(f));orientation(f.Orientation());
            put(a.IsUPeriodic()?1:0);put(a.IsVPeriodic()?1:0);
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

// End evidence: 0 unresolved, 1 external opening, 2 flat material cap.
// A planar inner wire is necessary but not sufficient for an external opening:
// a bounded cavity can have the same local material pattern. Verify an axial
// escape ray with the exact solid's face intersection classifier (see below).
static int cylindrical_end_kind(
    const TopoDS_Edge& rim, const TopoDS_Face& wall,
    const std::vector<TopoDS_Face>& faces,
    const gp_Pnt& center, const gp_Vec& outward, double radius, double tol,
    BRepClass3d_SolidClassifier& classifier)
{
    if(rim.IsNull()) return 0;
    TopoDS_Face neighbor;
    int uses=0;
    for(const auto& face:faces) {
        if(face.IsSame(wall)) continue;
        for(TopExp_Explorer ex(face,TopAbs_EDGE);ex.More();ex.Next()) {
            if(ex.Current().IsSame(rim)) { neighbor=face; ++uses; }
        }
    }
    if(uses!=1) return 0;
    BRepAdaptor_Surface surface(neighbor);
    if(surface.GetType()!=GeomAbs_Plane) return 0;
    const gp_Pln plane=surface.Plane();
    if(plane.Distance(center)>tol*4.0 ||
        std::abs(gp_Vec(plane.Axis().Direction()).Dot(outward))<1.0-1.0e-8) return 0;
    // Locate the rim in a unique wire; require that wire to contain exactly
    // this one full circle. This excludes intersected or polygonal ends.
    TopoDS_Wire rim_wire;
    int wire_uses=0;
    for(TopExp_Explorer wx(neighbor,TopAbs_WIRE);wx.More();wx.Next()) {
        const TopoDS_Wire wire=TopoDS::Wire(wx.Current());
        int count=0, matches=0;
        for(TopExp_Explorer ex(wire,TopAbs_EDGE);ex.More();ex.Next()) {
            ++count;
            if(ex.Current().IsSame(rim)) ++matches;
        }
        if(matches!=0) {
            if(matches!=1||count!=1) return 0;
            rim_wire=wire; ++wire_uses;
        }
    }
    if(wire_uses!=1||rim_wire.IsNull()) return 0;
    const TopoDS_Wire outer=BRepTools::OuterWire(neighbor);
    if(outer.IsNull()) return 0;
    const bool is_outer=rim_wire.IsSame(outer);
    const double probe=std::max(tol*16.0,radius*1.0e-5);
    if(probe>=radius*0.02) return 0;
    // A center point on the cap must belong to the trimmed planar face,
    // not merely to its unbounded supporting plane.
    BRepClass_FaceClassifier cap(neighbor,center,tol);
    if(is_outer && cap.State()==TopAbs_IN) {
        int wires=0;
        for(TopExp_Explorer wx(neighbor,TopAbs_WIRE);wx.More();wx.Next()) ++wires;
        if(wires!=1) return 0; // annular shoulder or island is not a full cap
        classifier.Perform(center.Translated(outward*probe),tol);
        if(classifier.State()!=TopAbs_IN) return 0;
        classifier.Perform(center.Translated(outward*(-probe)),tol);
        return classifier.State()==TopAbs_OUT ? 2 : 0;
    }
    if(!is_outer && cap.State()==TopAbs_OUT) {
        // A concentric annular shoulder can look like a mouth of a small
        // through hole. If its outer rim joins another inward cylindrical
        // wall, this is a step, not an independent simple-hole opening.
        for(TopExp_Explorer ex(outer,TopAbs_EDGE);ex.More();ex.Next()) {
            const TopoDS_Edge outer_edge=TopoDS::Edge(ex.Current());
            BRepAdaptor_Curve curve(outer_edge);
            if(curve.GetType()!=GeomAbs_Circle) continue;
            const gp_Circ circle=curve.Circle();
            if(circle.Radius()<=radius+tol*8.0 ||
               circle.Location().Distance(center)>tol*4.0 ||
               std::abs(gp_Vec(circle.Axis().Direction()).Dot(outward))<1.0-1.0e-8) continue;
            for(const auto& adjacent:faces) {
                if(adjacent.IsSame(neighbor)||adjacent.IsSame(wall)) continue;
                bool shares=false;
                for(TopExp_Explorer ax(adjacent,TopAbs_EDGE);ax.More();ax.Next())
                    if(ax.Current().IsSame(outer_edge)) { shares=true; break; }
                if(!shares) continue;
                BRepAdaptor_Surface other(adjacent);
                if(other.GetType()!=GeomAbs_Cylinder) continue;
                const gp_Cylinder cyl=other.Cylinder();
                if(std::abs(cyl.Radius()-circle.Radius())>tol*4.0 ||
                   std::abs(gp_Vec(cyl.Axis().Direction()).Dot(outward))<1.0-1.0e-8) continue;
                const gp_Vec radial(circle.Position().XDirection());
                const gp_Pnt side=center.Translated(outward*probe+radial*circle.Radius());
                classifier.Perform(side.Translated(radial*(-probe)),tol);
                const TopAbs_State inner_state=classifier.State();
                classifier.Perform(side.Translated(radial*probe),tol);
                if(inner_state==TopAbs_OUT && classifier.State()==TopAbs_IN) return 0;
                if(inner_state==TopAbs_ON||inner_state==TopAbs_UNKNOWN||
                   classifier.State()==TopAbs_ON||classifier.State()==TopAbs_UNKNOWN) return 0;
            }
        }
        classifier.Perform(center.Translated(outward*probe),tol);
        if(classifier.State()!=TopAbs_OUT) return 0;
        classifier.Perform(center.Translated(outward*(-probe)),tol);
        if(classifier.State()!=TopAbs_OUT) return 0;
        // This is only a local mouth. The caller separately checks that the
        // complete forward ray is free of other boundaries before promotion.
        return 1;
    }
    return 0;
}

// Strict first-stage recognizer: one complete cylindrical wall bounded by two
// full circles and (optionally) a periodic seam. Partial/intersecting walls,
// trimmed slots, split cylinders and complicated end conditions are not promoted.
static bool axial_escape(
    IntCurvesFace_ShapeIntersector& intersector, const gp_Pnt& center,
    const gp_Vec& direction, double radius, double tol, double length)
{
    const double start=std::max(tol*16.0,radius*1.0e-5);
    if(!std::isfinite(length)||length<=start) return false;
    const gp_Ax2 frame(center,gp_Dir(direction));
    const gp_Vec x(frame.XDirection()),y(frame.YDirection());
    auto clear_ray=[&](const gp_Pnt& p) {
        intersector.Perform(gp_Lin(p,gp_Dir(direction)),start,length);
        return intersector.IsDone() && intersector.NbPnt()==0;
    };
    if(!clear_ray(center)) return false;
    // Probe more than the axis: reject common annular obstructions and off-axis
    // intersections. This is sampled evidence, not a swept-volume proof.
    for(double r : {0.45,0.85}) {
        for(int i=0;i<8;++i) {
            const double a=2.0*std::acos(-1.0)*static_cast<double>(i)/8.0;
            const gp_Pnt p=center.Translated((x*std::cos(a)+y*std::sin(a))*(radius*r));
            if(!clear_ray(p)) return false;
        }
    }
    return true;
}

// A cone must be attached to the exact rim of an inward cylindrical wall.
// 0 unresolved, 1 pointed bottom, 2 externally accessible widening entrance.
struct ConeEndEvidence {
    int kind=0;
    size_t face_index=0;
    double length=0.0, far_radius=0.0, included_angle=0.0;
};

static ConeEndEvidence conical_end(
    const TopoDS_Edge& rim, const TopoDS_Face& wall,
    const std::vector<TopoDS_Face>& faces, size_t face_base,
    const gp_Pnt& center, const gp_Vec& direction, double radius, double tol,
    BRepClass3d_SolidClassifier& classifier,
    IntCurvesFace_ShapeIntersector& intersector, double escape_length)
{
    try {
        TopoDS_Face face;
        size_t face_index=0;
        int uses=0;
        for(size_t i=0;i<faces.size();++i) {
            if(faces[i].IsSame(wall)) continue;
            for(TopExp_Explorer ex(faces[i],TopAbs_EDGE);ex.More();ex.Next()) {
                if(ex.Current().IsSame(rim)) {face=faces[i];face_index=face_base+i;++uses;}
            }
        }
        if(uses!=1) return {};
        BRepAdaptor_Surface surface(face);
        if(surface.GetType()!=GeomAbs_Cone) return {};
        const gp_Cone cone=surface.Cone();
        const double semi=std::abs(cone.SemiAngle());
        if(!std::isfinite(semi)||semi<=1.0e-4||semi>=0.5*std::acos(-1.0)-1.0e-4) return {};
        if(std::abs(gp_Vec(cone.Axis().Direction()).Dot(direction))<1.0-1.0e-8) return {};
        tol=std::max(tol,BRep_Tool::Tolerance(face));
        const gp_Vec apex_offset(center,cone.Apex());
        if((apex_offset-direction*apex_offset.Dot(direction)).Magnitude()>tol*4.0) return {};
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        const double tau=2.0*std::acos(-1.0);
        if(!std::isfinite(u0)||!std::isfinite(u1)||!std::isfinite(v0)||!std::isfinite(v1)||
           std::abs(u1-u0-tau)>1.0e-6||v1<=v0) return {};
        const gp_Vec delta0(center,surface.Value(u0,v0)),delta1(center,surface.Value(u0,v1));
        const double z0=delta0.Dot(direction),z1=delta1.Dot(direction);
        const double r0=(delta0-direction*z0).Magnitude(),r1=(delta1-direction*z1).Magnitude();
        const bool start0=std::abs(z0)<=tol*4.0&&std::abs(r0-radius)<=tol*4.0;
        const bool start1=std::abs(z1)<=tol*4.0&&std::abs(r1-radius)<=tol*4.0;
        if(start0==start1) return {};
        const double length=start0?z1:z0,far_radius=start0?r1:r0;
        if(!std::isfinite(length)||!std::isfinite(far_radius)||length<=tol*100.0||
           radius<=tol*100.0||std::abs(std::abs(far_radius-radius)-length*std::tan(semi))>tol*8.0) return {};
        const bool pointed=far_radius<=tol*4.0;
        if(!pointed && far_radius<=radius+tol*8.0) return {};
        const gp_Pnt far_center=center.Translated(direction*length);
        // Reject partial cones, slots, split faces and extra trimming loops.
        int wire_count=0;
        for(TopExp_Explorer wx(face,TopAbs_WIRE);wx.More();wx.Next()) ++wire_count;
        if(wire_count!=1) return {};
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
        TopExp::MapShapes(face,TopAbs_EDGE,edges);
        TopoDS_Edge far_rim;
        int shared=0,far_edges=0,seams=0,apex_edges=0;
        for(int j=1;j<=edges.Extent();++j) {
            const TopoDS_Edge edge=TopoDS::Edge(edges(j));
            if(edge.IsSame(rim)) {++shared;continue;}
            tol=std::max(tol,BRep_Tool::Tolerance(edge));
            if(BRep_Tool::Degenerated(edge)) {
                const TopoDS_Vertex vertex=TopExp::FirstVertex(edge);
                if(!pointed||vertex.IsNull()||BRep_Tool::Pnt(vertex).Distance(far_center)>tol*4.0) return {};
                ++apex_edges;continue;
            }
            if(BRep_Tool::IsClosed(edge,face)) {if(++seams>1)return {};continue;}
            if(pointed) return {};
            BRepAdaptor_Curve curve(edge);
            if(curve.GetType()!=GeomAbs_Circle) return {};
            const gp_Circ circle=curve.Circle();
            if(std::abs(circle.Radius()-far_radius)>tol*4.0||
               circle.Location().Distance(far_center)>tol*4.0||
               std::abs(gp_Vec(circle.Axis().Direction()).Dot(direction))<1.0-1.0e-8||
               std::abs(curve.LastParameter()-curve.FirstParameter()-tau)>1.0e-6) return {};
            far_rim=edge;++far_edges;
        }
        if(shared!=1||(pointed?(apex_edges!=1||far_edges!=0):(far_edges!=1||apex_edges!=0))) return {};
        // A cone with large trimming uncertainty cannot validate a precise mouth.
        const double probe=std::max(tol*16.0,radius*1.0e-5);
        if(!std::isfinite(tol)||probe>=std::min(radius,length)*0.02) return {};
        const gp_Ax2 frame(center,gp_Dir(direction));
        const gp_Vec x(frame.XDirection()),y(frame.YDirection());
        // Independent material classification throughout the cone. Validate
        // both the wall and interior, not just its analytic carrier.
        for(double t : {0.125,0.375,0.625,0.875}) {
            const double local_radius=radius+(far_radius-radius)*t;
            if(local_radius<=probe*4.0) return {};
            const gp_Pnt local_center=center.Translated(direction*(length*t));
            classifier.Perform(local_center,tol);
            if(classifier.State()!=TopAbs_OUT) return {};
            for(int j=0;j<8;++j) {
                const double a=tau*static_cast<double>(j)/8.0;
                const gp_Vec radial=x*std::cos(a)+y*std::sin(a);
                const gp_Pnt p=local_center.Translated(radial*local_radius);
                classifier.Perform(p.Translated(radial*(-probe)),tol);
                if(classifier.State()!=TopAbs_OUT) return {};
                classifier.Perform(p.Translated(radial*probe),tol);
                if(classifier.State()!=TopAbs_IN) return {};
                classifier.Perform(local_center.Translated(radial*(local_radius*0.5)),tol);
                if(classifier.State()!=TopAbs_OUT) return {};
            }
        }
        // Trace inside the taper along center and sampled generatrices.
        const double trim=std::max(probe*2.0/length,0.001);
        if(trim>=0.05) return {};
        auto clear=[&](const gp_Vec& radial,double fraction) {
            auto p=[&](double t) {
                return center.Translated(direction*(length*t)+radial*((radius+(far_radius-radius)*t)*fraction));
            };
            const gp_Pnt a=p(trim),b=p(1.0-trim);
            const gp_Vec ray(a,b);
            if(ray.Magnitude()<=tol) return false;
            intersector.Perform(gp_Lin(a,gp_Dir(ray)),0.0,ray.Magnitude());
            return intersector.IsDone()&&intersector.NbPnt()==0;
        };
        if(!clear(x,0.0))return {};
        for(double frac : {0.45,0.85}) for(int j=0;j<8;++j) {
            const double a=tau*static_cast<double>(j)/8.0;
            if(!clear(x*std::cos(a)+y*std::sin(a),frac))return {};
        }
        if(pointed) {
            if(cone.Apex().Distance(far_center)>tol*4.0)return {};
            classifier.Perform(far_center.Translated(direction*probe),tol);
            if(classifier.State()!=TopAbs_IN)return {};
            classifier.Perform(far_center.Translated(direction*(-probe)),tol);
            if(classifier.State()!=TopAbs_OUT)return {};
            return {1,face_index,length,0.0,2.0*semi};
        }
        if(cylindrical_end_kind(far_rim,face,faces,far_center,direction,far_radius,tol,classifier)!=1||
           !axial_escape(intersector,far_center,direction,far_radius,tol,escape_length))return {};
        return {2,face_index,length,far_radius,2.0*semi};
    } catch(const Standard_Failure&) {return {};}
}

static bool append_cylindrical_segment(
    rust::Vec<double>& out, const TopoDS_Face& face, size_t source_index,
    BRepClass3d_SolidClassifier& classifier,
    const std::vector<TopoDS_Face>& faces,
    IntCurvesFace_ShapeIntersector& intersector, double escape_length, size_t face_base)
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
        TopoDS_Edge low_rim,high_rim;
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
            if(std::abs(z-v0)<=local_tol*4.0) { ++low; low_rim=edge; }
            else if(std::abs(z-v1)<=local_tol*4.0) { ++high; high_rim=edge; }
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
        int end_low=0,end_high=0;
        bool interior_clear=false;
        ConeEndEvidence cones[2];
        if(consensus==1) {
            const gp_Pnt a=origin.Translated(axis*v0), b=origin.Translated(axis*v1);
            end_low=cylindrical_end_kind(low_rim,face,faces,a,axis*(-1.0),radius,local_tol,classifier);
            end_high=cylindrical_end_kind(high_rim,face,faces,b,axis,radius,local_tol,classifier);
            if(end_low==1 && !axial_escape(intersector,a,axis*(-1.0),radius,local_tol,escape_length)) end_low=0;
            if(end_high==1 && !axial_escape(intersector,b,axis,radius,local_tol,escape_length)) end_high=0;
            // The cylinder interior must also be unobstructed along its span.
            // Starting just inside avoids counting the intended mouth/cap.
            interior_clear=axial_escape(intersector,a,axis,radius,local_tol,axial_length-probe);
            if(!interior_clear) {
                end_low=0; end_high=0;
            } else {
                if(end_low==0) cones[0]=conical_end(low_rim,face,faces,face_base,a,axis*(-1.0),radius,local_tol,classifier,intersector,escape_length);
                if(end_high==0) cones[1]=conical_end(high_rim,face,faces,face_base,b,axis,radius,local_tol,classifier,intersector,escape_length);
            }
        }
        // Record = face ordinal, kind, radius, axial span, axis, center, tolerance, end codes.
        const double record[]={static_cast<double>(source_index),static_cast<double>(consensus),
            radius,axial_length,axis.X(),axis.Y(),axis.Z(),
            center.X(),center.Y(),center.Z(),local_tol,static_cast<double>(end_low),static_cast<double>(end_high),interior_clear?1.0:0.0};
        for(double value:record) if(!std::isfinite(value)) return false;
        for(double value:record) out.push_back(value);
        for(const auto& cone:cones) {
            out.push_back(static_cast<double>(cone.kind));
            out.push_back(static_cast<double>(cone.face_index));
            out.push_back(cone.length);
            out.push_back(cone.far_radius);
            out.push_back(cone.included_angle);
        }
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
            std::vector<TopoDS_Face> faces;
            for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next())
                faces.push_back(TopoDS::Face(fx.Current()));
            Bnd_Box bounds;
            BRepBndLib::Add(solid,bounds,false);
            double escape_length=0.0;
            if(!bounds.IsVoid()&&!bounds.IsOpen()) {
                double x0,y0,z0,x1,y1,z1;
                bounds.Get(x0,y0,z0,x1,y1,z1);
                escape_length=2.0*gp_Pnt(x0,y0,z0).Distance(gp_Pnt(x1,y1,z1));
            }
            IntCurvesFace_ShapeIntersector intersector;
            intersector.Load(solid,Precision::Confusion());
            const size_t face_base=face_count;
            for(const auto& face:faces) {
                append_cylindrical_segment(records,face,face_count,classifier,faces,intersector,escape_length,face_base);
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

// Partial wall evidence uses points strictly inside the actual UV trim.
// It deliberately does not relax append_cylindrical_segment's rim tests.
static bool append_partial_bore_wall(rust::Vec<double>& out,const TopoDS_Face& face,
    size_t index,BRepClass3d_SolidClassifier& classifier) {
    try {
        BRepAdaptor_Surface surface(face);
        if(surface.GetType()!=GeomAbs_Cylinder)return false;
        const gp_Cylinder cyl=surface.Cylinder();
        const gp_Vec axis(cyl.Axis().Direction());
        const gp_Pnt origin=cyl.Location();
        const double radius=cyl.Radius(),tau=2.0*std::acos(-1.0);
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        double tol=std::max(BRep_Tool::Tolerance(face),Precision::Confusion());
        if(!std::isfinite(radius)||!std::isfinite(u0)||!std::isfinite(u1)||
            !std::isfinite(v0)||!std::isfinite(v1)||u1-u0<=1.0e-4||u1-u0>tau+1.0e-6||v1<=v0)return false;
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
        TopExp::MapShapes(face,TopAbs_EDGE,edges);
        for(int i=1;i<=edges.Extent();++i) {
            const TopoDS_Edge e=TopoDS::Edge(edges(i));
            if(BRep_Tool::Degenerated(e))return false;
            tol=std::max(tol,BRep_Tool::Tolerance(e));
        }
        const double probe=std::max(tol*16.0,radius*1.0e-5);
        if(!std::isfinite(probe)||probe>=0.02*std::min({radius,v1-v0,radius*(u1-u0)}))return false;
        int accepted=0,rows=0,columns[9]={0};
        for(int j=0;j<9;++j) {
            int row=0;
            const double v=v0+(v1-v0)*(j+0.5)/9.0;
            const gp_Pnt center=origin.Translated(axis*v);
            for(int i=0;i<9;++i) {
                const double u=u0+(u1-u0)*(i+0.5)/9.0;
                BRepClass_FaceClassifier trim(face,gp_Pnt2d(u,v),Precision::PConfusion());
                if(trim.State()!=TopAbs_IN)continue;
                const gp_Pnt p=surface.Value(u,v);
                gp_Vec radial(center,p);
                if(std::abs(radial.Magnitude()-radius)>4.0*tol)return false;
                radial.Normalize();
                classifier.Perform(p.Translated(radial*(-probe)),tol);
                if(classifier.State()!=TopAbs_OUT)return false;
                classifier.Perform(p.Translated(radial*probe),tol);
                if(classifier.State()!=TopAbs_IN)return false;
                ++accepted;++row;++columns[i];
            }
            if(row>=2)++rows;
        }
        int cols=0;for(int n:columns)if(n>=2)++cols;
        if(accepted<12||rows<3||cols<3)return false;
        const gp_Pnt center=origin.Translated(axis*((v0+v1)*0.5));
        const double record[]={static_cast<double>(index),radius,v1-v0,u1-u0,
            axis.X(),axis.Y(),axis.Z(),center.X(),center.Y(),center.Z(),tol,static_cast<double>(accepted)};
        for(double value:record)if(!std::isfinite(value))return false;
        for(double value:record)out.push_back(value);
        return true;
    } catch(const Standard_Failure&) {return false;}
}

rust::Vec<double> recognize_partial_bore_walls(rust::Slice<const uint8_t> payload) {
    if(payload.size()==0)throw std::runtime_error("Empty partial bore payload");
    try {
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        if(root.IsNull())throw std::runtime_error("Null partial bore payload");
        rust::Vec<double> records;
        size_t count=0,solids=0;
        for(TopExp_Explorer sx(root,TopAbs_SOLID);sx.More();sx.Next()) {
            ++solids;
            const TopoDS_Solid solid=TopoDS::Solid(sx.Current());
            const bool valid=BRepCheck_Analyzer(solid).IsValid();
            BRepClass3d_SolidClassifier classifier(solid);
            for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()) {
                if(valid)append_partial_bore_wall(records,TopoDS::Face(fx.Current()),count,classifier);
                ++count;
            }
        }
        if(solids==0)throw std::runtime_error("Partial bore evidence requires a solid");
        rust::Vec<double> out;out.push_back(static_cast<double>(count));
        for(double value:records)out.push_back(value);
        return out;
    } catch(const Standard_Failure& failure) {
        throw std::runtime_error(std::string("OCCT partial bore evidence failed: ")+failure.GetMessageString());
    }
}

// Exterior frusta are intentionally separate from bore-end cones. Require two
// complete circular rims, full periodic coverage and material on the radial inside.
static bool append_external_frustum(rust::Vec<double>& out,const TopoDS_Face& face,
    size_t index,BRepClass3d_SolidClassifier& classifier) {
    try {
        BRepAdaptor_Surface surface(face);
        if(surface.GetType()!=GeomAbs_Cone) return false;
        const gp_Cone cone=surface.Cone();
        const gp_Vec axis(cone.Axis().Direction());
        const gp_Pnt apex=cone.Apex();
        const double semi=std::abs(cone.SemiAngle());
        const double tau=2.0*std::acos(-1.0);
        if(!std::isfinite(semi)||semi<=1.0e-4||semi>=0.5*std::acos(-1.0)-1.0e-4) return false;
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        if(!std::isfinite(u0)||!std::isfinite(u1)||!std::isfinite(v0)||!std::isfinite(v1)||
            std::abs(u1-u0-tau)>1.0e-6||v1<=v0) return false;
        int wire_count=0;
        for(TopExp_Explorer wx(face,TopAbs_WIRE);wx.More();wx.Next()) ++wire_count;
        if(wire_count!=1) return false;
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
        TopExp::MapShapes(face,TopAbs_EDGE,edges);
        double tol=std::max(BRep_Tool::Tolerance(face),Precision::Confusion());
        for(int j=1;j<=edges.Extent();++j) {
            const double edge_tol=BRep_Tool::Tolerance(TopoDS::Edge(edges(j)));
            if(!std::isfinite(edge_tol)||edge_tol<0.0) return false;
            tol=std::max(tol,edge_tol);
        }
        if(!std::isfinite(tol)||tol<=0.0) return false;
        struct Rim {gp_Pnt center;double radius=0.0,z=0.0;};
        Rim rims[2];
        int count=0,seams=0;
        for(int j=1;j<=edges.Extent();++j) {
            const TopoDS_Edge edge=TopoDS::Edge(edges(j));
            if(BRep_Tool::Degenerated(edge)) return false; // pointed cones are a different family
            if(BRep_Tool::IsClosed(edge,face)) {if(++seams>1)return false;continue;}
            if(count>=2)return false;
            BRepAdaptor_Curve curve(edge);
            if(curve.GetType()!=GeomAbs_Circle)return false;
            const gp_Circ circle=curve.Circle();
            const gp_Vec d(apex,circle.Location());
            const double z=d.Dot(axis),radius=circle.Radius();
            if(!std::isfinite(z)||!std::isfinite(radius)||radius<=tol*100.0||
                (d-axis*z).Magnitude()>tol*4.0||
                std::abs(gp_Vec(circle.Axis().Direction()).Dot(axis))<1.0-1.0e-8||
                !std::isfinite(curve.FirstParameter())||!std::isfinite(curve.LastParameter())||
                std::abs(curve.LastParameter()-curve.FirstParameter()-tau)>1.0e-6||
                std::abs(std::abs(z)*std::tan(semi)-radius)>tol*8.0)return false;
            rims[count++]={circle.Location(),radius,z};
        }
        if(count!=2||rims[0].z*rims[1].z<=0.0)return false;
        if(rims[0].z>rims[1].z)std::swap(rims[0],rims[1]);
        const double length=rims[1].z-rims[0].z;
        const double dr=std::abs(rims[1].radius-rims[0].radius);
        const double min_radius=std::min(rims[0].radius,rims[1].radius);
        if(!std::isfinite(length)||length<=tol*100.0||dr<=tol*8.0||
            std::abs(dr-length*std::tan(semi))>tol*8.0)return false;
        // Check actual trimmed-surface endpoints, not just the unbounded cone.
        const gp_Vec p0(apex,surface.Value(u0,v0)),p1(apex,surface.Value(u0,v1));
        const double z0=p0.Dot(axis),z1=p1.Dot(axis);
        if(std::abs(std::min(z0,z1)-rims[0].z)>tol*4.0||
            std::abs(std::max(z0,z1)-rims[1].z)>tol*4.0)return false;
        const double probe=std::max(tol*16.0,min_radius*1.0e-5);
        if(probe>=std::min(min_radius,length)*0.02)return false;
        for(double vf:{0.125,0.375,0.625,0.875}) {
            const double v=v0+(v1-v0)*vf;
            for(int j=0;j<8;++j) {
                const double u=u0+(u1-u0)*(static_cast<double>(j)+0.5)/8.0;
                const gp_Pnt p=surface.Value(u,v);
                const gp_Vec d(apex,p);
                const double z=d.Dot(axis);
                gp_Vec radial=d-axis*z;
                const double t=(z-rims[0].z)/length;
                const double expected=rims[0].radius+(rims[1].radius-rims[0].radius)*t;
                if(!std::isfinite(t)||t<=0.0||t>=1.0||
                    std::abs(radial.Magnitude()-expected)>tol*4.0||radial.Magnitude()<=probe)return false;
                radial.Normalize();
                classifier.Perform(p.Translated(radial*(-probe)),tol);
                if(classifier.State()!=TopAbs_IN)return false;
                classifier.Perform(p.Translated(radial*probe),tol);
                if(classifier.State()!=TopAbs_OUT)return false;
            }
        }
        const double row[]={static_cast<double>(index),rims[0].radius,rims[1].radius,length,
            axis.X(),axis.Y(),axis.Z(),rims[0].center.X(),rims[0].center.Y(),rims[0].center.Z(),tol,semi*2.0};
        for(double v:row)if(!std::isfinite(v))return false;
        for(double v:row)out.push_back(v);
        return true;
    } catch(const Standard_Failure&) {return false;}
}

rust::Vec<double> recognize_external_frusta(rust::Slice<const uint8_t> payload) {
    if(payload.size()==0)throw std::runtime_error("Empty native frustum B-Rep payload");
    try {
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        if(root.IsNull())throw std::runtime_error("Null native frustum B-Rep payload");
        rust::Vec<double> records;
        size_t count=0,solid_count=0;
        for(TopExp_Explorer sx(root,TopAbs_SOLID);sx.More();sx.Next()) {
            ++solid_count;
            const TopoDS_Solid solid=TopoDS::Solid(sx.Current());
            if(!BRepCheck_Analyzer(solid).IsValid()) {
                for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next())++count;
                continue;
            }
            BRepClass3d_SolidClassifier classifier(solid);
            for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()) {
                append_external_frustum(records,TopoDS::Face(fx.Current()),count,classifier);
                ++count;
            }
        }
        if(solid_count==0)throw std::runtime_error("Native frustum recognition requires a solid");
        rust::Vec<double> out;
        out.push_back(static_cast<double>(count));
        for(double v:records)out.push_back(v);
        return out;
    } catch(const Standard_Failure& failure) {
        throw std::runtime_error(std::string("OCCT external frustum recognition failed: ")+failure.GetMessageString());
    }
}

// Round-bottom recesses are symmetric trims of a ring torus. Exterior
// recesses use the inner branch with material radially inside; interior
// recesses use the outer branch with material radially outside. Neither
// branch alone proves a recess: the actual material side must agree.
static bool append_round_recess(rust::Vec<double>& out,const TopoDS_Face& face,
    size_t index,BRepClass3d_SolidClassifier& classifier) {
    try {
        BRepAdaptor_Surface surface(face);
        if(surface.GetType()!=GeomAbs_Torus)return false;
        const gp_Torus torus=surface.Torus();
        const double major=torus.MajorRadius(),minor=torus.MinorRadius();
        const gp_Pnt center=torus.Location();
        const gp_Vec axis(torus.Axis().Direction());
        const double pi=std::acos(-1.0),tau=2.0*pi;
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        if(!std::isfinite(major)||!std::isfinite(minor)||major<=minor||minor<=0.0||
            !std::isfinite(u0)||!std::isfinite(u1)||!std::isfinite(v0)||!std::isfinite(v1)||
            std::abs(u1-u0-tau)>1.0e-6||v1<=v0||v1-v0>pi+1.0e-6)return false;
        int wires=0;
        for(TopExp_Explorer wx(face,TopAbs_WIRE);wx.More();wx.Next())++wires;
        if(wires!=1)return false;
        NCollection_IndexedMap<TopoDS_Shape,TopTools_ShapeMapHasher> edges;
        TopExp::MapShapes(face,TopAbs_EDGE,edges);
        double tol=std::max(BRep_Tool::Tolerance(face),Precision::Confusion());
        for(int j=1;j<=edges.Extent();++j){
            const double t=BRep_Tool::Tolerance(TopoDS::Edge(edges(j)));
            if(!std::isfinite(t)||t<0.0)return false;
            tol=std::max(tol,t);
        }
        if(!std::isfinite(tol)||tol<=0.0||minor<=tol*100.0||major-minor<=tol*100.0)return false;
        double z[2],r[2];int count=0,seams=0;
        for(int j=1;j<=edges.Extent();++j){
            const TopoDS_Edge edge=TopoDS::Edge(edges(j));
            if(BRep_Tool::Degenerated(edge))return false;
            if(BRep_Tool::IsClosed(edge,face)){if(++seams>1)return false;continue;}
            if(count>=2)return false;
            BRepAdaptor_Curve curve(edge);
            if(curve.GetType()!=GeomAbs_Circle)return false;
            const gp_Circ circ=curve.Circle();
            const gp_Vec d(center,circ.Location());
            const double t=d.Dot(axis),radius=circ.Radius();
            if(!std::isfinite(t)||!std::isfinite(radius)||radius<=0.0||
                (d-axis*t).Magnitude()>tol*4.0||
                std::abs(gp_Vec(circ.Axis().Direction()).Dot(axis))<1.0-1.0e-8||
                !std::isfinite(curve.FirstParameter())||!std::isfinite(curve.LastParameter())||
                std::abs(curve.LastParameter()-curve.FirstParameter()-tau)>1.0e-6)return false;
            z[count]=t;r[count]=radius;++count;
        }
        if(count!=2)return false;
        if(z[0]>z[1]){std::swap(z[0],z[1]);std::swap(r[0],r[1]);}
        const double half=(z[1]-z[0])*0.5,flank=(r[0]+r[1])*0.5;
        if(!std::isfinite(half)||half<=tol*100.0||half>minor+tol*4.0||
            std::abs(z[0]+z[1])>tol*4.0||std::abs(r[0]-r[1])>tol*4.0)return false;
        if(std::abs(std::hypot(flank-major,half)-minor)>tol*4.0)return false;
        // Both parameter ends must be the actual rims. Classify the trimmed
        // radial extremum first, then independently prove its material side.
        auto axial_radial=[&](double v,double& t,double& rho){
            const gp_Vec d(center,surface.Value(u0,v));t=d.Dot(axis);rho=(d-axis*t).Magnitude();
        };
        double a,b,ra,rb,mid,rm;
        axial_radial(v0,a,ra);axial_radial(v1,b,rb);axial_radial((v0+v1)*0.5,mid,rm);
        if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(ra)||!std::isfinite(rb)||
            !std::isfinite(mid)||!std::isfinite(rm)||
            std::abs(std::min(a,b)-z[0])>tol*4.0||std::abs(std::max(a,b)-z[1])>tol*4.0||
            std::abs(ra-flank)>tol*4.0||std::abs(rb-flank)>tol*4.0||
            std::abs(mid)>tol*4.0)return false;
        const bool external=std::abs(rm-(major-minor))<=tol*4.0;
        const bool internal=std::abs(rm-(major+minor))<=tol*4.0;
        if(external==internal)return false;
        const double root=external?major-minor:major+minor;
        const double depth=external?flank-root:root-flank;
        if(depth<=tol*100.0||
            (external&&flank>major+tol*4.0)||(internal&&flank<major-tol*4.0))return false;
        const double probe=std::max(tol*16.0,minor*1.0e-5);
        if(probe>=std::min({root,flank,half,depth})*0.02)return false;
        // Verify trimmed points and material on both meridian-normal sides at 40 sites.
        for(double vf:{0.1,0.25,0.5,0.75,0.9}){
            const double v=v0+(v1-v0)*vf;
            for(int j=0;j<8;++j){
                const gp_Pnt p=surface.Value(u0+(u1-u0)*(j+0.5)/8.0,v);
                const gp_Vec d(center,p);const double t=d.Dot(axis);
                gp_Vec radial=d-axis*t;const double rho=radial.Magnitude();
                if(!std::isfinite(t)||!std::isfinite(rho)||std::abs(t)>half+tol*4.0||
                    rho<std::min(root,flank)-tol*4.0||rho>std::max(root,flank)+tol*4.0||
                    (external&&rho>major+tol*4.0)||(internal&&rho<major-tol*4.0)||
                    std::abs(std::hypot(rho-major,t)-minor)>tol*4.0||rho<=probe)return false;
                radial.Normalize();
                // Near a semicircular trim end, a purely radial probe can
                // become nearly tangential. Use a meridian normal instead.
                const gp_Vec meridian_normal=radial*(rho-major)+axis*t;
                if(meridian_normal.Magnitude()<=tol)return false;
                gp_Vec normal=meridian_normal;normal.Normalize();
                // In both recess types the cutter-torus interior is void.
                classifier.Perform(p.Translated(normal*(-probe)),tol);
                if(classifier.State()!=TopAbs_OUT)return false;
                classifier.Perform(p.Translated(normal*probe),tol);
                if(classifier.State()!=TopAbs_IN)return false;
            }
        }
        const double row[]={static_cast<double>(index),major,minor,flank,root,2.0*half,
            axis.X(),axis.Y(),axis.Z(),center.X(),center.Y(),center.Z(),tol,external?1.0:2.0};
        for(double v:row)if(!std::isfinite(v))return false;
        for(double v:row)out.push_back(v);
        return true;
    } catch(const Standard_Failure&){return false;}
}

rust::Vec<double> recognize_round_recesses(rust::Slice<const uint8_t> payload){
    if(payload.size()==0)throw std::runtime_error("Empty native round recess B-Rep payload");
    try{
        TopoDS_Shape root;
        std::istringstream input{std::string(reinterpret_cast<const char*>(payload.data()),payload.size())};
        BinTools::Read(root,input);
        if(root.IsNull())throw std::runtime_error("Null native round recess B-Rep payload");
        rust::Vec<double> records;size_t count=0,solid_count=0;
        for(TopExp_Explorer sx(root,TopAbs_SOLID);sx.More();sx.Next()){
            ++solid_count;const TopoDS_Solid solid=TopoDS::Solid(sx.Current());
            if(!BRepCheck_Analyzer(solid).IsValid()){
                for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next())++count;
                continue;
            }
            BRepClass3d_SolidClassifier classifier(solid);
            for(TopExp_Explorer fx(solid,TopAbs_FACE);fx.More();fx.Next()){
                append_round_recess(records,TopoDS::Face(fx.Current()),count,classifier);++count;
            }
        }
        if(solid_count==0)throw std::runtime_error("Round recess recognition requires a solid");
        rust::Vec<double> out;out.push_back(static_cast<double>(count));
        for(double v:records)out.push_back(v);
        return out;
    }catch(const Standard_Failure& failure){
        throw std::runtime_error(std::string("OCCT round recess recognition failed: ")+failure.GetMessageString());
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
