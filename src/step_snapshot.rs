//! Topology-preserving snapshot of one OCCT solid, including non-analytic carriers
//! and separate closed shells. NURBS/P-Curve parameter payloads remain a follow-up.
//! IDs are local to the snapshot; never infer dataset labels from ordinals.
use cad_ir::topology::*;
use std::collections::{BTreeMap,BTreeSet,HashMap};
use cadrum::Solid;
use crate::topology::brep_aag::BrepAag;
type R<T>=Result<T,String>;
pub struct Snapshot{
    pub brep:BRepTopology,
    pub frames:BRepParameterFrames,
    pub faces:HashMap<TopologyId,u64>,
    pub edges:HashMap<TopologyId,u64>,
    pub signatures:Vec<serde_json::Value>,
    pub edge_witnesses:BTreeMap<TopologyId,Vec<[f64;3]>>,
}
struct Reader<'a>{v:&'a[f64],i:usize}
impl Reader<'_>{
    fn f(&mut self)->R<f64>{
        let x=*self.v.get(self.i).ok_or("truncated topology snapshot")?;self.i+=1;
        if x.is_finite(){Ok(x)}else{Err("nonfinite snapshot value".into())}
    }
    fn n(&mut self,max:usize)->R<usize>{
        let x=self.f()?;if x>=0.&&x.fract()==0.&&x<=max as f64{Ok(x as usize)}else{Err("invalid snapshot index".into())}
    }
    fn p(&mut self)->R<[f64;3]>{Ok([self.f()?,self.f()?,self.f()?])}
    fn flag(&mut self)->R<bool>{Ok(self.n(1)?==1)}
    fn orientation(&mut self)->R<Orientation>{Ok(if self.flag()?{Orientation::Reversed}else{Orientation::Forward})}
}
fn id(base:u64,i:usize)->TopologyId{TopologyId(base+i as u64)}
const VERT:u64=1_000_000_000;
const EDGE:u64=2_000_000_000;
const FACE:u64=3_000_000_000;
const WIRE:u64=4_000_000_000;
const SHELL_BASE:u64=5_000_000_000;
const SOLID:TopologyId=TopologyId(6_000_000_001);
#[derive(Clone)]
struct FaceSignature{area:f64,center:[f64;3],source_u_periodic:bool,source_v_periodic:bool}
#[cfg(test)]
fn read(raw:&[f64])->R<(BRepTopology,Vec<FaceSignature>)>{
    let (brep,sigs,_,_)=read_with_frames(raw)?;
    Ok((brep,sigs))
}
fn read_with_frames(raw:&[f64])->R<(BRepTopology,Vec<FaceSignature>,BRepParameterFrames,BTreeMap<TopologyId,Vec<[f64;3]>>)>{
    let mut r=Reader{v:raw,i:0};
    let version=r.n(4)?;
    if version!=2&&version!=3&&version!=4{return Err("unsupported topology snapshot version".into());}
    let mut frames=BRepParameterFrames::default();
    let mut witnesses=BTreeMap::new();
    let nv=r.n(1_000_000)?;let ne=r.n(1_000_000)?;let nf=r.n(1_000_000)?;let ns=r.n(100_000)?;
    if nv==0||ne==0||nf==0||ns==0{return Err("empty topology".into());}
    let mut b=BRepTopology{vertices:Vec::new(),edges:Vec::new(),wires:Vec::new(),faces:Vec::new(),
        loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),
        regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
    for i in 1..=nv{
        let point=Point3(r.p()?);let tolerance=r.f()?;
        if tolerance<0.{return Err("negative vertex tolerance".into());}
        b.vertices.push(BRepVertex{id:id(VERT,i),point,tolerance});
    }
    for i in 1..=ne{
        let kind=r.n(4)?;let o=Point3(r.p()?);let a=Direction3(r.p()?);
        let p1=r.f()?;let p2=r.f()?;let tolerance=r.f()?;
        let range=ParameterRange{start:r.f()?,end:r.f()?};
        let x=if version>=3{Some(Direction3(r.p()?))}else{None};
        if version>=4 {let points=if r.flag()?{vec![r.p()?,r.p()?,r.p()?]}else{Vec::new()};witnesses.insert(id(EDGE,i),points);}
        let (u,v)=(r.n(nv)?,r.n(nv)?);
        if u==0||v==0||tolerance<0.||range.end<=range.start{return Err("invalid edge trim".into());}
        let curve=match kind{
            1=>CurveGeometry::Line{origin:o,direction:a},
            2 if p1>0.=>CurveGeometry::Circle{center:o,axis:a,radius:p1, ref_dir: x},
            3 if p1>=p2&&p2>0.=>CurveGeometry::Ellipse{center:o,axis:a,major_radius:p1,minor_radius:p2},
            4=>CurveGeometry::Other{type_name:"OCCT non-analytic curve".into()},
            _=>return Err("invalid edge carrier".into())
        };
        if matches!(kind,2|3) {
            if let Some(x)=x {frames.curves.insert(id(EDGE,i),ParameterFrame3{x,z:a});}
        }
        let mut vertices=vec![id(VERT,u)];if u!=v{vertices.push(id(VERT,v));}
        b.edges.push(BRepEdge{id:id(EDGE,i),vertices,curve,range,orientation:Orientation::Forward,
            tolerance,is_closed:u==v});
    }
    let mut signatures=Vec::new();
    let shell_closed:Vec<bool>=(0..ns).map(|_|r.flag()).collect::<R<_>>()?;
    let mut shell_faces=vec![Vec::<TopologyId>::new();ns];
    for i in 1..=nf{
        let shell_index=r.n(ns)?;
        if shell_index==0{return Err("face references unknown shell".into());}
        let kind=r.n(6)?;let o=Point3(r.p()?);let a=Direction3(r.p()?);
        let p1=r.f()?;let p2=r.f()?;let tolerance=r.f()?;let orientation=r.orientation()?;
        let frame=if version>=3{let x=Direction3(r.p()?);let direct=r.flag()?;
            // The current metadata format has no handedness flag. Do not publish
            // an invented right-handed frame for an indirect source carrier.
            direct.then_some(ParameterFrame3{x,z:a})}else{None};
        let u_periodic=r.flag()?;let v_periodic=r.flag()?;
        let source_u_periodic=u_periodic;let source_v_periodic=v_periodic;
        let area=r.f()?;let center=r.p()?;
        if tolerance<0.||area<=0.{return Err("invalid face tolerance or area".into());}
        let surface=match kind{
            1=>SurfaceGeometry::Plane{origin:o,normal:a},
            2 if p1>0.=>SurfaceGeometry::Cylinder{origin:o,axis:a,radius:p1},
            3 if p1.abs()>0.&&p1.abs()<std::f64::consts::FRAC_PI_2=>SurfaceGeometry::Cone{origin:o,axis:a,semi_angle:p1},
            4 if p1>0.=>SurfaceGeometry::Sphere{center:o,radius:p1},
            5 if p1>p2&&p2>0.=>SurfaceGeometry::Torus{center:o,axis:a,major_radius:p1,minor_radius:p2},
            // A self-intersecting / degenerate torus (minor radius >= major radius)
            // has no valid neutral torus carrier. Keep its exact topology as a
            // non-analytic carrier instead of discarding the whole solid.
            5=>SurfaceGeometry::Other{type_name:"OCCT degenerate torus".into()},
            6=>SurfaceGeometry::Other{type_name:"OCCT non-analytic surface".into()},
            _=>return Err("invalid face carrier".into()),
        };
        let count=r.n(4096)?;let mut wires=Vec::new();let mut roles=Vec::new();
        for _ in 0..count{
            let role=if r.flag()?{WireRole::Inner}else{WireRole::Outer};
            let is_closed=r.flag()?;let uses=r.n(1_000_000)?;
            if !is_closed||uses==0{return Err("open or empty native wire".into());}
            let mut edge_uses=Vec::new();let mut endpoints=Vec::new();
            for _ in 0..uses{
                let e=r.n(ne)?;if e==0{return Err("unknown native edge".into());}
                let orientation=r.orientation()?;let edge=&b.edges[e-1];
                let first=edge.vertices[0];let last=*edge.vertices.last().ok_or("missing edge end")?;
                endpoints.push(if orientation==Orientation::Forward{(first,last)}else{(last,first)});
                edge_uses.push(EdgeUse{edge:edge.id,orientation});
            }
            if (0..uses).any(|j|endpoints[j].1!=endpoints[(j+1)%uses].0){return Err("disconnected native wire".into());}
            let wid=id(WIRE,b.wires.len()+1);
            b.wires.push(BRepWire{id:wid,edges:edge_uses.iter().map(|e|e.edge).collect(),edge_uses,is_closed});
            wires.push(wid);roles.push(role);
        }
        if roles.iter().filter(|&&r|r==WireRole::Outer).count()!=1{return Err("ambiguous face outer wire".into());}
        let face_id=id(FACE,i);
        let analytic_surface=matches!(&surface,SurfaceGeometry::Plane{..}|SurfaceGeometry::Cylinder{..}
            |SurfaceGeometry::Cone{..}|SurfaceGeometry::Sphere{..}|SurfaceGeometry::Torus{..});
        if analytic_surface {if let Some(frame)=frame{frames.surfaces.insert(face_id,frame);}}
        if kind==3&&version>=3{if p2<0.0{return Err("negative cone radius".into());}frames.cone_reference_radii.insert(face_id,p2);}
        shell_faces[shell_index-1].push(face_id);
        // CAD-IR only accepts periodic flags when the carrier exposes a known
        // parameterization. OCCT's non-analytic bucket also contains periodic
        // BSpline/offset surfaces, but SurfaceGeometry::Other has no period
        // domain. Preserve source flags in the signature; never invent a domain.
        let (u_periodic,v_periodic)=if analytic_surface{(u_periodic,v_periodic)}else{(false,false)};
        b.faces.push(BRepFace{id:face_id,wires,wire_roles:roles,edge_curves:Vec::new(),uv_bounds:None,
            u_periodic,v_periodic,surface,orientation,tolerance,material_index:None});
        signatures.push(FaceSignature{area,center,source_u_periodic,source_v_periodic});
    }
    if r.i!=raw.len(){return Err("unexpected trailing snapshot data".into());}
    for (index,faces) in shell_faces.into_iter().enumerate(){
        if faces.is_empty(){return Err("empty shell in native topology snapshot".into());}
        b.shells.push(BRepShell{id:id(SHELL_BASE,index+1),faces,is_closed:shell_closed[index]});
    }
    b.solids.push(BRepSolid{id:SOLID,shells:b.shells.iter().map(|shell|shell.id).collect()});
    frames.validate_for(&b)?;
    Ok((b,signatures,frames,witnesses))
}
fn distance(a:[f64;3],b:[f64;3])->f64{(a[0]-b[0]).hypot(a[1]-b[1]).hypot(a[2]-b[2])}
fn directions_parallel(a:[f64;3],b:[f64;3])->bool{
    let (la,lb)=((a[0]*a[0]+a[1]*a[1]+a[2]*a[2]).sqrt(),(b[0]*b[0]+b[1]*b[1]+b[2]*b[2]).sqrt());
    if la<=0.||lb<=0.{return false;}
    ((a[0]*b[0]+a[1]*b[1]+a[2]*b[2])/(la*lb)).abs()>=1.-1e-6
}
fn native_face_surface_matches(source:&SurfaceGeometry,native:&cadrum::Surface)->bool{
    use cadrum::SurfaceKind as K;
    let origin=[native.origin.x,native.origin.y,native.origin.z];
    let native_axis=[native.axis_z.x,native.axis_z.y,native.axis_z.z];
    let point_tolerance=1e-4*(1.0+origin.iter().fold(0.0_f64,|m,x|m.max(x.abs())));
    let radius_tolerance=|r:f64|1e-4*(1.0+r.abs());
    match (source,&native.kind){
        (SurfaceGeometry::Plane{origin:p,normal:n},K::Plane)=>
            distance(origin,p.0)<=point_tolerance&&directions_parallel(n.0,native_axis),
        (SurfaceGeometry::Cylinder{origin:p,axis:a,radius},K::Cylinder{radius:r})=>
            distance(origin,p.0)<=point_tolerance&&directions_parallel(a.0,native_axis)&&(*radius-r).abs()<=radius_tolerance(*radius),
        (SurfaceGeometry::Cone{origin:p,axis:a,semi_angle},K::Cone{semi_angle:angle,..})=>
            distance(origin,p.0)<=point_tolerance&&directions_parallel(a.0,native_axis)&&(*semi_angle-angle).abs()<=1e-6,
        (SurfaceGeometry::Sphere{center,radius},K::Sphere{radius:r})=>
            distance(origin,center.0)<=point_tolerance&&(*radius-r).abs()<=radius_tolerance(*radius),
        (SurfaceGeometry::Torus{center,axis,major_radius,minor_radius},K::Torus{major_radius:major,minor_radius:minor})=>
            distance(origin,center.0)<=point_tolerance&&directions_parallel(axis.0,native_axis)&&
                (*major_radius-major).abs()<=radius_tolerance(*major_radius)&&(*minor_radius-minor).abs()<=radius_tolerance(*minor_radius),
        (SurfaceGeometry::BSpline(_)|SurfaceGeometry::Other{..},_)=>true,
        _=>false,
    }
}
fn unique<T:Copy>(mut items:impl Iterator<Item=T>)->R<T>{
    let x=items.next().ok_or("no geometry identity match")?;
    if items.next().is_some(){Err("ambiguous geometry identity match".into())}else{Ok(x)}
}
pub fn extract(solid:&Solid)->R<Snapshot>{
    let mut payload=Vec::new();
    Solid::write_brep([solid],&mut payload).map_err(|e|format!("native snapshot write: {e:?}"))?;
    let (brep,sig,frames,edge_witnesses)=read_with_frames(&occt_topology::extract_single_solid_topology(&payload)?)?;
    let graph=BrepAag::build(&brep)?;
    let native_faces:Vec<_>=solid.iter_face().collect();
    let native_edges:Vec<_>=solid.iter_edge().collect();
    if native_faces.len()!=brep.faces.len()||native_edges.len()!=brep.edges.len(){return Err("native topology count mismatch".into());}

    // OCCT face queries and edge exploration cross the FFI boundary. The old
    // matcher called area() and center() (two GProp passes per face) on every
    // native face; on a 15k-face STEP assembly that alone costs ~12 s CPU.
    // Both sides traverse faces in the same depth-first TopExp order, so map
    // by index first and verify the carrier surface + incident edge count;
    // only if that verification fails fall back to the exact GProp matcher.
    let mut faces=HashMap::new();let mut reverse=HashMap::new();
    let order_matches=native_faces.len()==brep.faces.len()
        && native_faces.iter().zip(&brep.faces).all(|(native,f)|{
            let edge_count=graph.face_edges(f.id).len();
            let surface_ok=match native.surface(){
                Some(surface)=>native_face_surface_matches(&f.surface,&surface),
                None=>true,
            };
            native.iter_edge().count()==edge_count&&surface_ok
        });
    if order_matches {
        let mut seen_native=BTreeSet::new();
        for (native,f) in native_faces.iter().zip(&brep.faces){
            let native_id=native.id();
            if !seen_native.insert(native_id)||reverse.insert(native_id,f.id).is_some(){break;}
            faces.insert(f.id,native_id);
        }
    }
    if faces.len()!=brep.faces.len()||reverse.len()!=brep.faces.len(){
        faces.clear();reverse.clear();
        let mut native_face_signatures:Vec<_>=native_faces.iter().map(|face|{
            let area=face.area();
            let center=face.center().to_array();
            let edge_count=face.iter_edge().map(|edge|edge.id()).collect::<BTreeSet<_>>().len();
            (face.id(),area,center,edge_count)
        }).collect();
        native_face_signatures.sort_by(|a,b|a.1.total_cmp(&b.1));
        for (f,s) in brep.faces.iter().zip(&sig){
            let tolerance=4.*f.tolerance.max(1e-8);
            let edge_count=graph.face_edges(f.id).len();
            let area_tolerance=s.area*1e-8+tolerance*tolerance;
            let lower=s.area-area_tolerance;
            let upper=s.area+area_tolerance;
            let begin=native_face_signatures.partition_point(|entry|entry.1<lower);
            let end=native_face_signatures.partition_point(|entry|entry.1<=upper);
            let native=unique(native_face_signatures[begin..end].iter().filter(|(_,area,center,count)|{
                area.is_finite()&&center.iter().all(|x|x.is_finite())&&
                    (*area-s.area).abs()<=area_tolerance&&
                    distance(*center,s.center)<=tolerance&&*count==edge_count
            }).map(|(id,_,_,_)|*id))?;
            if reverse.insert(native,f.id).is_some(){return Err("duplicate face mapping".into());}
            faces.insert(f.id,native);
        }
    }
    let mut native_incidence=BTreeMap::<u64,BTreeSet<TopologyId>>::new();
    for f in native_faces{
        let source=*reverse.get(&f.id()).ok_or("unmapped face")?;
        for e in f.iter_edge(){native_incidence.entry(e.id()).or_default().insert(source);}
    }
    let vertices:HashMap<_,_>=brep.vertices.iter().map(|v|(v.id,v.point.0)).collect();
    let vertex_tolerances:HashMap<_,_>=brep.vertices.iter().map(|v|(v.id,v.tolerance)).collect();
    // As with faces, cache native edge endpoint/parameter queries once. The
    // edge matcher remains exact and rejects ambiguous identities.
    let native_edge_signatures:Vec<_>=native_edges.iter().map(|edge|{
        let data=edge.topology_data();
        (edge.id(),edge.start_point().to_array(),edge.end_point().to_array(),
         edge.is_closed(),data.first,data.last,data.degenerated)
    }).collect();
    // Edge adjacency is a strong identity discriminator. Index native edges
    // by their incident source-face set so each CAD-IR edge only compares
    // against edges with the same AAG incidence, rather than every edge.
    let mut native_edges_by_incidence=HashMap::<BTreeSet<TopologyId>,Vec<usize>>::new();
    for (index,signature) in native_edge_signatures.iter().enumerate(){
        if let Some(incident)=native_incidence.get(&signature.0){
            native_edges_by_incidence.entry(incident.clone()).or_default().push(index);
        }
    }
    let mut edges=HashMap::new();let mut used=BTreeSet::new();
    for e in &brep.edges{
        let first_vertex=e.vertices[0];
        let last_vertex=*e.vertices.last().ok_or("missing edge vertex")?;
        let p=vertices[&first_vertex];let q=vertices[&last_vertex];
        let wanted:BTreeSet<_>=graph.edge_faces(e.id).iter().copied().collect();
        // A curve endpoint may deviate from the stored vertex point by up to the
        // vertex tolerance (real-world STEP parts routinely carry vertex
        // tolerances of 1e-5..4e-4 while the edge tolerance stays at 1e-7).
        // The identity proof still requires a unique candidate by incidence,
        // range, closedness and degeneracy.
        let t=4.*e.tolerance
            .max(vertex_tolerances.get(&first_vertex).copied().unwrap_or(0.))
            .max(vertex_tolerances.get(&last_vertex).copied().unwrap_or(0.))
            .max(1e-8);
        let degenerated=edge_witnesses.get(&e.id).ok_or("native edge witness missing")?.is_empty();
        let candidates=native_edges_by_incidence.get(&wanted)
            .ok_or("no native edge with matching face incidence")?;
        let native=unique(candidates.iter().filter_map(|&index|native_edge_signatures.get(index))
            .filter(|(_,a,b,closed,first,last,native_degenerated)|{
                *native_degenerated==degenerated&&*closed==e.is_closed&&
                ((distance(p,*a)<=t&&distance(q,*b)<=t)||(distance(p,*b)<=t&&distance(q,*a)<=t))&&
                (*first-e.range.start).abs()<=1e-8&&(*last-e.range.end).abs()<=1e-8
            }).map(|(id,_,_,_,_,_,_)|*id))?;
        if !used.insert(native){return Err("duplicate edge mapping".into());}
        edges.insert(e.id,native);
    }
    let signatures=brep.faces.iter().zip(&sig).map(|(f,s)|{
        let surface_kind=match &f.surface{
            SurfaceGeometry::Plane{..}=>"plane",SurfaceGeometry::Cylinder{..}=>"cylinder",
            SurfaceGeometry::Cone{..}=>"cone",SurfaceGeometry::Sphere{..}=>"sphere",
            SurfaceGeometry::Torus{..}=>"torus",SurfaceGeometry::BSpline(_)=>"bspline",_=>"other",
        };
        let mut neighbours=BTreeMap::<u64,usize>::new();
        for &e in graph.face_edges(f.id){
            for &other in graph.edge_faces(e){if other!=f.id{*neighbours.entry(other.0).or_default()+=1;}}
        }
        serde_json::json!({"face_id":f.id.0,"area_mm2":s.area,"center_mm":s.center,
            "surface_kind":surface_kind,"source_u_periodic":s.source_u_periodic,
            "source_v_periodic":s.source_v_periodic,"edge_count":graph.face_edges(f.id).len(),
            "neighbours":neighbours.into_iter().map(|(id,n)|serde_json::json!([id,n])).collect::<Vec<_>>(),
            "edge_ids":graph.face_edges(f.id).iter().map(|e|e.0).collect::<Vec<_>>() })
    }).collect();
    Ok(Snapshot{brep,frames,faces,edges,signatures,edge_witnesses})
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]
    fn native_cube_snapshot_preserves_faces_edges_and_wires(){
        let s=Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::new(2.,3.,4.));
        let snapshot=extract(&s).unwrap();
        assert_eq!(snapshot.brep.faces.len(),6);assert_eq!(snapshot.faces.len(),6);
        assert_eq!(snapshot.brep.edges.len(),12);assert_eq!(snapshot.edges.len(),12);
        assert_eq!(snapshot.brep.vertices.len(),8);assert_eq!(snapshot.brep.wires.len(),6);
        assert_eq!(snapshot.brep.shells.len(),1);assert_eq!(snapshot.brep.solids[0].shells.len(),1);
        assert!(snapshot.brep.wires.iter().all(|w|w.is_closed&&w.edge_uses.len()==4));
        assert_eq!(snapshot.signatures.len(),6);
        assert_eq!(snapshot.frames.surfaces.len(),6);
        snapshot.frames.validate_for(&snapshot.brep).unwrap();
    }
    #[test]
    fn non_analytic_surface_and_curve_keep_topology_entities() {
        let mut raw = vec![2., 2., 1., 1., 1.];
        raw.extend([0., 0., 0., 1e-7, 1., 0., 0., 1e-7]);
        raw.extend([4., 0., 0., 0., 0., 0., 1., 0., 0., 1e-7, 0., 1., 1., 2.]);
        raw.extend([1.]); // one closed shell
        raw.extend([1., 6., 0., 0., 0., 0., 0., 1., 0., 0., 1e-7, 0., 0., 0., 1., 0.5, 0., 0., 1.]);
        raw.extend([0., 1., 2., 1., 0., 1., 1.]);
        let (brep, _) = read(&raw).expect("non-analytic carriers should not discard topology");
        assert_eq!(brep.faces.len(), 1);
        assert_eq!(brep.edges.len(), 1);
        assert!(matches!(&brep.faces[0].surface, SurfaceGeometry::Other { .. }));
        assert!(matches!(&brep.edges[0].curve, CurveGeometry::Other { .. }));
        assert!(BrepAag::index(&brep).is_ok());
    }

    #[test]
    fn non_analytic_periodic_surface_keeps_source_flags_without_invalidating_neutral_face(){
        let mut raw = vec![2., 2., 1., 1., 1.];
        raw.extend([0.,0.,0.,1e-7, 1.,0.,0.,1e-7]);
        raw.extend([4.,0.,0.,0.,0.,0.,1.,0.,0.,1e-7,0.,1.,1.,2.]);
        raw.extend([1.]);
        // kind=6 is non-analytic; OCCT reports both parameter directions periodic,
        // but CAD-IR Other has no declared parameter periods.
        raw.extend([1.,6.,0.,0.,0.,0.,0.,1.,0.,0.,1e-7,0.,1.,1.,1.,0.5,0.,0.,1.]);
        raw.extend([0.,1.,2.,1.,0.,1.,1.]);
        let (brep, signatures) = read(&raw).unwrap();
        assert!(matches!(brep.faces[0].surface,SurfaceGeometry::Other{..}));
        assert!(!brep.faces[0].u_periodic && !brep.faces[0].v_periodic);
        assert!(signatures[0].source_u_periodic && signatures[0].source_v_periodic);
        assert!(brep.validate().is_ok());
    }

    #[test]
    fn preserves_degenerate_edge_as_one_vertex_topology() {
        let mut raw = vec![2., 1., 1., 1., 1.];
        raw.extend([0., 0., 0., 1e-7]);
        // Degenerate pole edge: one endpoint vertex, non-analytic carrier, valid range.
        raw.extend([4., 0., 0., 0., 0., 0., 1., 0., 0., 1e-7, 0., 1., 1., 1.]);
        raw.extend([1.]); // one closed shell
        raw.extend([1., 6., 0., 0., 0., 0., 0., 1., 0., 0., 1e-7, 0., 0., 0., 1., 0., 0., 0., 1.]);
        raw.extend([0., 1., 1., 1., 0.]); // outer role, closed wire, one forward edge use
        let (brep, _) = read(&raw).expect("degenerate edge must remain in the B-Rep graph");
        assert_eq!(brep.edges[0].vertices, vec![id(VERT, 1)]);
        assert!(brep.edges[0].is_topologically_degenerate());
        assert!(brep.edges[0].is_closed);
        assert_eq!(brep.wires[0].edge_uses.len(), 1);
        assert!(BrepAag::index(&brep).is_ok());
    }

    #[test]
    fn preserves_multiple_shell_membership_for_solid_voids() {
        let mut raw = vec![2., 4., 2., 2., 2.];
        for point in [[0.,0.,0.],[1.,0.,0.],[2.,0.,0.],[3.,0.,0.]] {
            raw.extend([point[0],point[1],point[2],1e-7]);
        }
        for (u,v) in [(1.,2.),(3.,4.)] {
            raw.extend([4.,0.,0.,0.,0.,0.,1.,0.,0.,1e-7,0.,1.,u,v]);
        }
        raw.extend([1.,1.]); // two closed shells
        for (shell,edge,center) in [(1.,1.,0.5),(2.,2.,2.5)] {
            raw.extend([shell,6.,0.,0.,0.,0.,0.,1.,0.,0.,1e-7,0.,0.,0.,1.,center,0.,0.,1.]);
            raw.extend([0.,1.,2.,edge,0.,edge,1.]);
        }
        let (brep, _) = read(&raw).expect("multiple shells must remain distinct");
        assert_eq!(brep.shells.len(), 2);
        assert_eq!(brep.shells[0].faces, vec![id(FACE, 1)]);
        assert_eq!(brep.shells[1].faces, vec![id(FACE, 2)]);
        assert_eq!(brep.solids[0].shells.len(), 2);
    }

    #[test]
    fn rejects_truncation_and_ambiguity(){
        assert!(read(&[1.,8.,12.,6.]).is_err());
        assert!(read(&[3.,8.,12.,6.]).is_err());
        assert!(unique([1,2].into_iter()).is_err());
        assert!(unique(std::iter::empty::<u64>()).is_err());
    }
}
