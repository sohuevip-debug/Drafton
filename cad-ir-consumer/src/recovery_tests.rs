//! Independent analytical fixtures, not exported from OCCT.
//! These tests are intended for the user's manually initiated build.
use super::kernel_neutral_brep::{recover_brep,recover_brep_with_frames,RecoveryOptions};
use super::step_brep;
use cad_ir::topology::*;
use cadrum::DVec3;
use std::collections::BTreeMap;

struct Fixture { b:BRepTopology, frames:BRepParameterFrames, next:u64 }
impl Fixture {
    fn new()->Self{Self{b:BRepTopology{vertices:vec![],edges:vec![],wires:vec![],loops:vec![],coedges:vec![],faces:vec![],shells:vec![],solids:vec![],regions:vec![],bodies:vec![],compounds:vec![]},frames:Default::default(),next:1}}
    fn id(&mut self)->TopologyId{let id=TopologyId(self.next);self.next+=1;id}
    fn vertex(&mut self,p:[f64;3])->TopologyId{
        let id=self.id();self.b.vertices.push(BRepVertex{id,point:Point3(p),tolerance:1e-7});id
    }
    fn edge(&mut self,vertices:Vec<TopologyId>,curve:CurveGeometry,end:f64,closed:bool)->TopologyId{
        let id=self.id();self.b.edges.push(BRepEdge{id,vertices,curve,range:ParameterRange{start:0.,end},orientation:Orientation::Forward,tolerance:1e-7,is_closed:closed});id
    }
    fn wire(&mut self,edge_uses:Vec<EdgeUse>)->TopologyId{
        let id=self.id();self.b.wires.push(BRepWire{id,edges:edge_uses.iter().map(|u|u.edge).collect(),edge_uses,is_closed:true});id
    }
    fn plane(&mut self,origin:[f64;3],normal:[f64;3],wires:Vec<TopologyId>)->TopologyId{
        let id=self.id();let mut roles=vec![WireRole::Inner;wires.len()];roles[0]=WireRole::Outer;
        self.b.faces.push(BRepFace{id,wires,wire_roles:roles,edge_curves:vec![],uv_bounds:None,u_periodic:false,v_periodic:false,surface:SurfaceGeometry::Plane{origin:Point3(origin),normal:Direction3(normal)},orientation:Orientation::Forward,tolerance:1e-7,material_index:None});id
    }
    fn shell(&mut self,faces:Vec<TopologyId>)->TopologyId{let id=self.id();self.b.shells.push(BRepShell{id,faces,is_closed:true});id}
    fn solid(&mut self,shell:TopologyId){let id=self.id();self.b.solids.push(BRepSolid{id,shells:vec![shell]});}
    fn region(&mut self,outer:TopologyId,voids:Vec<TopologyId>){
        let id=self.id();self.b.regions.push(BRepRegion{id,outer_shell:outer,void_shells:voids});
        let body=self.id();self.b.bodies.push(BRepBody{id:body,kind:BRepBodyKind::Solid,regions:vec![id],shells:vec![]});
    }
    fn polygon_shell(&mut self,points:&[[f64;3]],faces:&[Vec<Vec<usize>>])->TopologyId{
        let vertices:Vec<_>=points.iter().map(|p|self.vertex(*p)).collect();
        let mut edges=BTreeMap::new();let mut face_ids=Vec::new();
        for face in faces{
            let mut wires=Vec::new();
            for l in face{
                let mut uses=Vec::new();
                for i in 0..l.len(){
                    let a=l[i];let b=l[(i+1)%l.len()];let key=(a.min(b),a.max(b));
                    let id=if let Some(id)=edges.get(&key){*id}else{
                        let start=DVec3::from_array(points[key.0]);let end=DVec3::from_array(points[key.1]);
                        let d=end-start;let length=d.length();
                        let id=self.edge(vec![vertices[key.0],vertices[key.1]],CurveGeometry::Line{origin:Point3(start.to_array()),direction:Direction3((d/length).to_array())},length,false);
                        edges.insert(key,id);id
                    };
                    uses.push(EdgeUse{edge:id,orientation:if a==key.0{Orientation::Forward}else{Orientation::Reversed}});
                }
                wires.push(self.wire(uses));
            }
            let l=&face[0];let a=DVec3::from_array(points[l[0]]);let b=DVec3::from_array(points[l[1]]);let c=DVec3::from_array(points[l[2]]);
            face_ids.push(self.plane(a.to_array(),(b-a).cross(c-a).normalize().to_array(),wires));
        }
        self.shell(face_ids)
    }
    fn box_shell(&mut self,o:[f64;3],d:[f64;3],inward:bool)->TopologyId{
        let [x,y,z]=o;let [a,b,c]=d;
        let p=[[x,y,z],[x+a,y,z],[x+a,y+b,z],[x,y+b,z],[x,y,z+c],[x+a,y,z+c],[x+a,y+b,z+c],[x,y+b,z+c]];
        let mut faces=vec![vec![vec![3,2,1,0]],vec![vec![4,5,6,7]],vec![vec![0,1,5,4]],vec![vec![1,2,6,5]],vec![vec![2,3,7,6]],vec![vec![3,0,4,7]]];
        if inward{for f in &mut faces{f[0].reverse();}}
        self.polygon_shell(&p,&faces)
    }
}
fn use_edge(edge:TopologyId,forward:bool)->EdgeUse{EdgeUse{edge,orientation:if forward{Orientation::Forward}else{Orientation::Reversed}}}
fn verify(f:&Fixture,volumes:&[f64]){
    f.b.validate().unwrap();
    let r=recover_brep_with_frames(&f.b,&f.frames,RecoveryOptions::default()).unwrap_or_else(|e|panic!("independent B-Rep fixture recovery failed: {e}"));
    assert_eq!(r.solids.len(),volumes.len());
    assert_eq!(r.recovered_faces,f.b.faces.len());
    let mut actual=r.solids.iter().map(|s|{assert!(s.is_valid());s.volume()}).collect::<Vec<_>>();
    let mut expected=volumes.to_vec();actual.sort_by(f64::total_cmp);expected.sort_by(f64::total_cmp);
    for (a,b) in actual.iter().zip(&expected){assert!((a-b).abs()<1e-5*b.max(1.),"volume {a} != {b}");}
    assert_eq!(r.face_ids.len(),f.b.faces.len());assert_eq!(r.edge_ids.len(),f.b.edges.len());assert_eq!(r.vertex_ids.len(),f.b.vertices.len());
    for (source,target) in &r.face_ids{assert_eq!(r.source_face(*target),Some(*source));}
    for (source,target) in &r.edge_ids{assert_eq!(r.source_edge(*target),Some(*source));}
    for (source,target) in &r.vertex_ids{assert_eq!(r.source_vertex(*target),Some(*source));}
}
#[test]
fn independent_box_exact_volume_and_bijection(){
    let mut f=Fixture::new();let shell=f.box_shell([0.,0.,0.],[2.,3.,4.],false);f.solid(shell);
    assert_eq!((f.b.vertices.len(),f.b.edges.len(),f.b.faces.len()),(8,12,6));verify(&f,&[24.]);
}
#[test]
fn two_independent_solids(){
    let mut f=Fixture::new();let a=f.box_shell([0.,0.,0.],[2.,3.,4.],false);f.solid(a);
    let b=f.box_shell([10.,0.,0.],[2.,2.,2.],false);f.solid(b);verify(&f,&[24.,8.]);
}
#[test]
fn nested_void_stays_one_solid(){
    let mut f=Fixture::new();let outer=f.box_shell([0.,0.,0.],[10.,10.,10.],false);
    let inner=f.box_shell([3.,3.,3.],[4.,4.,4.],true);f.region(outer,vec![inner]);
    let groups=step_brep::regions(&f.b).unwrap();
    let (step,..)=step_brep::encode_region(&f.b,&f.frames,&groups[0],1e-7).unwrap();
    assert!(step.contains("BREP_WITH_VOIDS"));assert!(step.contains("ORIENTED_CLOSED_SHELL"));
    verify(&f,&[936.]);
}
#[test]
fn rectangular_through_hole_thin_wall(){
    let mut f=Fixture::new();
    let p=[[0.,0.,0.],[10.,0.,0.],[10.,10.,0.],[0.,10.,0.],[0.,0.,0.2],[10.,0.,0.2],[10.,10.,0.2],[0.,10.,0.2],
        [3.,3.,0.],[7.,3.,0.],[7.,7.,0.],[3.,7.,0.],[3.,3.,0.2],[7.,3.,0.2],[7.,7.,0.2],[3.,7.,0.2]];
    let faces=vec![vec![vec![3,2,1,0],vec![8,9,10,11]],vec![vec![4,5,6,7],vec![15,14,13,12]],
        vec![vec![0,1,5,4]],vec![vec![1,2,6,5]],vec![vec![2,3,7,6]],vec![vec![3,0,4,7]],
        vec![vec![8,12,13,9]],vec![vec![9,13,14,10]],vec![vec![10,14,15,11]],vec![vec![11,15,12,8]]];
    let shell=f.polygon_shell(&p,&faces);f.solid(shell);verify(&f,&[16.8]);
}
fn cylinder_fixture(include_caps:bool)->Fixture{
    let mut f=Fixture::new();let tau=std::f64::consts::TAU;let radius=2.;let h=3.;
    let a=f.vertex([radius,0.,0.]);let b=f.vertex([radius,0.,h]);
    let e0=f.edge(vec![a],CurveGeometry::Circle{center:Point3([0.,0.,0.]),axis:Direction3([0.,0.,1.]),radius,ref_dir:Some(Direction3([1.,0.,0.]))},tau,true);
    let e1=f.edge(vec![b],CurveGeometry::Circle{center:Point3([0.,0.,h]),axis:Direction3([0.,0.,1.]),radius,ref_dir:Some(Direction3([1.,0.,0.]))},tau,true);
    let e2=f.edge(vec![a,b],CurveGeometry::Line{origin:Point3([radius,0.,0.]),direction:Direction3([0.,0.,1.])},h,false);
    let frame=ParameterFrame3{x:Direction3([1.,0.,0.]),z:Direction3([0.,0.,1.])};
    f.frames.curves.insert(e0,frame);f.frames.curves.insert(e1,frame);
    let mut faces=Vec::new();
    if include_caps{
        let w0=f.wire(vec![use_edge(e0,false)]);let w1=f.wire(vec![use_edge(e1,true)]);
        let cap0=f.plane([0.,0.,0.],[0.,0.,-1.],vec![w0]);let cap1=f.plane([0.,0.,h],[0.,0.,1.],vec![w1]);
        faces.extend([cap0,cap1]);
    }
    let side=f.id();f.frames.surfaces.insert(side,frame);
    let pc=|edge,origin,direction,end|EdgeOnFace{edge,curve:Curve2D::Line{origin:Point2(origin),direction:Point2(direction)},range:ParameterRange2D{start:0.,end},orientation:Orientation::Forward};
    f.b.faces.push(BRepFace{id:side,wires:vec![],wire_roles:vec![],edge_curves:vec![
        pc(e0,[0.,0.],[1.,0.],tau),pc(e1,[0.,h],[1.,0.],tau),pc(e2,[tau,0.],[0.,1.],h),pc(e2,[0.,0.],[0.,1.],h)],
        uv_bounds:Some(UVBounds{u:ParameterRange2D{start:0.,end:tau},v:ParameterRange2D{start:0.,end:h}}),
        u_periodic:true,v_periodic:false,surface:SurfaceGeometry::Cylinder{origin:Point3([0.,0.,0.]),axis:frame.z,radius},
        orientation:Orientation::Forward,tolerance:1e-7,material_index:None});
    let mut coedges=Vec::new();
    for (edge,forward,indices) in [(e0,true,vec![0]),(e2,true,vec![2,3]),(e1,false,vec![1]),(e2,false,vec![3,2])]{
        let id=f.id();f.b.coedges.push(BRepCoedge{id,edge,orientation:use_edge(edge,forward).orientation,pcurve_indices:indices});coedges.push(id);
    }
    let loop_id=f.id();f.b.loops.push(BRepLoop{id:loop_id,face:side,role:WireRole::Outer,coedges,is_closed:true});
    faces.push(side);
    let shell=f.shell(faces);
    if include_caps{f.solid(shell);}else{
        f.b.shells[0].is_closed=false;
        let id=f.id();f.b.bodies.push(BRepBody{id,kind:BRepBodyKind::Sheet,regions:vec![],shells:vec![shell]});
    }
    f
}
#[test]
fn cylinder_with_two_seam_pcurves(){
    let f=cylinder_fixture(true);
    let groups=step_brep::regions(&f.b).unwrap();let (step,..)=step_brep::encode_region(&f.b,&f.frames,&groups[0],1e-7).unwrap();
    assert!(step.contains("SEAM_CURVE"));assert_eq!(step.matches("PCURVE(").count(),4);
    verify(&f,&[12.*std::f64::consts::PI]);
}
#[test]
fn open_cylindrical_sheet_preserves_seam_and_boundary(){
    let f=cylinder_fixture(false);
    f.b.validate().unwrap();
    let (step,..)=step_brep::encode_sheet(&f.b,&f.frames,f.b.shells[0].id,1e-7).unwrap();
    assert!(step.contains("OPEN_SHELL"));
    assert!(step.contains("SHELL_BASED_SURFACE_MODEL"));
    assert!(step.contains("SEAM_CURVE"));
    assert!(!step.contains("MANIFOLD_SOLID_BREP"));
    let recovered=recover_brep_with_frames(&f.b,&f.frames,RecoveryOptions::default()).unwrap();
    assert_eq!(recovered.shells.len(),1);
    assert!(recovered.solids.is_empty());
    assert_eq!(recovered.face_ids.len(),1);
    assert_eq!(recovered.edge_ids.len(),3);
    assert_eq!(recovered.vertex_ids.len(),2);
}
#[test]
fn box_with_explicit_tensor_product_nurbs_face(){
    let mut f=Fixture::new();let shell=f.box_shell([0.,0.,0.],[2.,3.,4.],false);f.solid(shell);
    let face_id=f.b.shells[0].faces[1];
    let old_wire=f.b.faces.iter().find(|f|f.id==face_id).unwrap().wires[0];
    let edge_uses=f.b.wires.iter().find(|w|w.id==old_wire).unwrap().edge_uses.clone();
    let mut curves=Vec::new();let mut coedges=Vec::new();
    for u in edge_uses{
        let e=f.b.edges.iter().find(|e|e.id==u.edge).unwrap();
        let CurveGeometry::Line{origin,direction}=&e.curve else{panic!("fixture edge")};
        let index=curves.len() as u32;
        curves.push(EdgeOnFace{edge:e.id,curve:Curve2D::Line{origin:Point2([origin.0[0],origin.0[1]]),direction:Point2([direction.0[0],direction.0[1]])},range:ParameterRange2D{start:e.range.start,end:e.range.end},orientation:Orientation::Forward});
        let id=f.id();f.b.coedges.push(BRepCoedge{id,edge:u.edge,orientation:u.orientation,pcurve_indices:vec![index]});coedges.push(id);
    }
    let face=f.b.faces.iter_mut().find(|f|f.id==face_id).unwrap();
    face.wires.clear();face.wire_roles.clear();face.edge_curves=curves;
    face.surface=SurfaceGeometry::BSpline(BSplineSurface{u_degree:1,v_degree:1,
        control_points:vec![vec![Point3([0.,0.,4.]),Point3([0.,3.,4.])],vec![Point3([2.,0.,4.]),Point3([2.,3.,4.])]],
        u_knots:vec![0.,2.],u_multiplicities:vec![2,2],v_knots:vec![0.,3.],v_multiplicities:vec![2,2],
        u_periodic:false,v_periodic:false,weights:vec![],rational:false});
    face.uv_bounds=Some(UVBounds{u:ParameterRange2D{start:0.,end:2.},v:ParameterRange2D{start:0.,end:3.}});
    f.b.wires.retain(|w|w.id!=old_wire);
    let id=f.id();f.b.loops.push(BRepLoop{id,face:face_id,role:WireRole::Outer,coedges,is_closed:true});
    verify(&f,&[24.]);
}
#[test]
fn incomplete_and_ambiguous_geometry_does_not_become_solid(){
    let mut f=Fixture::new();let a=f.box_shell([0.,0.,0.],[2.,2.,2.],false);f.solid(a);
    let b=f.box_shell([10.,0.,0.],[2.,2.,2.],false);f.solid(b);f.b.shells[1].is_closed=false;
    assert!(recover_brep(&f.b,RecoveryOptions::default()).is_err());
    f.b.shells[1].is_closed=true;
    assert!(recover_brep(&f.b,RecoveryOptions{sewing_tolerance:Some(1.)}).is_err());
    f.b.vertices[0].point=Point3([100.,0.,0.]);
    assert!(recover_brep(&f.b,RecoveryOptions::default()).is_err());
}


#[test]
fn independent_open_sheet_retains_edges_and_is_not_a_solid(){
    let mut f=Fixture::new();
    let points=[[0.,0.,0.],[2.,0.,0.],[2.,2.,0.],[0.,2.,0.],[0.,0.,2.],[2.,0.,2.]];
    let shell=f.polygon_shell(&points,&[vec![vec![0,1,2,3]],vec![vec![1,0,4,5]]]);
    f.b.shells[0].is_closed=false;
    let id=f.id();
    f.b.bodies.push(BRepBody{id,kind:BRepBodyKind::Sheet,regions:vec![],shells:vec![shell]});
    f.b.validate().unwrap();
    let result=recover_brep(&f.b,RecoveryOptions::default()).unwrap();
    assert!(result.solids.is_empty());
    assert_eq!(result.shells.len(),1);
    assert!(result.shells[0].is_valid());
    assert_eq!(result.face_ids.len(),2);
    assert_eq!(result.edge_ids.len(),7);
    assert_eq!(result.vertex_ids.len(),6);
}
