//! Conservative Drafton-side native planar trim exporter. This module is
//! compiled in Drafton, never in the standalone Tolerance workspace.
use cad_ir::{Document,GeometryData,topology::{BRepTopology,BRepFace,CurveGeometry,SurfaceGeometry,WireRole}};
use cad_ir_consumer::{ConsumedScene,ConsumedModelRef};
use cadrum::{DVec3,Face,Solid,SurfaceKind};
use crate::exact_geometry::ExactGeometryBundle;
use serde_json::{json,Value};
use std::collections::HashSet;

fn vec(a:[f64;3])->DVec3{DVec3::from_array(a)}
pub(super) fn rigid(m:&[f64;16])->bool{
    if !m.iter().all(|v|v.is_finite())||m[3].abs()>1e-12||m[7].abs()>1e-12||m[11].abs()>1e-12||(m[15]-1.).abs()>1e-12{return false}
    let x=vec([m[0],m[1],m[2]]);let y=vec([m[4],m[5],m[6]]);let z=vec([m[8],m[9],m[10]]);
    [x,y,z].iter().all(|v|(v.length_squared()-1.).abs()<1e-10)&&x.dot(y).abs()<1e-10&&x.dot(z).abs()<1e-10&&y.dot(z).abs()<1e-10&&x.cross(y).dot(z)>1.-1e-10
}
fn rotate(m:&[f64;16],p:DVec3)->DVec3{
    vec([m[0],m[1],m[2]])*p.x+vec([m[4],m[5],m[6]])*p.y+vec([m[8],m[9],m[10]])*p.z
}
fn world(m:&[f64;16],p:DVec3)->DVec3{rotate(m,p)+vec([m[12],m[13],m[14]])}

/// Only native-mm models for the initial acceptance gate. The CAD-IR and
/// recovered OCCT local coordinates must agree; non-mm conventions are not
/// silently assumed until unit parity has been established on real models.
pub fn build_planar_trim(document_key:&str,doc:&Document,scene:&ConsumedScene,bundle:&ExactGeometryBundle)->Result<Value,String>{
    if document_key.trim().is_empty(){return Err("document revision required".into())}
    let mut patches=Vec::new();let mut skipped=0usize;let mut seen=HashSet::new();
    for placed in &scene.exact_geometries{
        let key=match placed.identity{
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{key}/geometry/{}",placed.geometry_id.0);
        if !seen.insert(key.clone()){return Err("duplicate placed geometry".into())}
        if placed.viewport_model_index.and_then(|i|scene.models.get(i)).is_some_and(|m|m.suppressed){continue}
        let Some(entry)=bundle.entries.get(&placed.geometry_id) else{continue};
        if !entry.capabilities.exact_solid||!entry.capabilities.complete_topology||!entry.capabilities.face_identity_map||
            !entry.capabilities.edge_identity_map||!entry.capabilities.containment_query||entry.capabilities.display_mesh_only{continue}
        if placed.unit_scale_to_mm!=Some(1.)||!rigid(&placed.world_transform.matrix){continue}
        let Some(g)=doc.geometries.get(&placed.geometry_id) else{continue};
        let brep=match &g.data{GeometryData::BRep(b)|GeometryData::Hybrid{brep:b,..}=>b,_=>continue};
        let [solid]=entry.solids.as_slice() else{continue};
        let m=&placed.world_transform.matrix;
        let native_faces:std::collections::HashMap<_,_>=solid.iter_face().map(|f|(f.id(),f)).collect();
        for face in &brep.faces{
            if !matches!(&face.surface,SurfaceGeometry::Plane{..}){continue}
            let Some(native)=entry.occt_face_ids.get(&face.id).and_then(|id|native_faces.get(id)) else{skipped+=1;continue};
            let Some((poly,outward))=planar_witness(brep,face,native,solid,&entry.occt_edge_ids) else{skipped+=1;continue};
            let vertices:Vec<_>=poly.into_iter().map(|p|world(m,p).to_array()).collect();
            let n=rotate(m,outward).normalize().to_array();
            patches.push(json!({"face":{"occurrence_key":key,"geometry_id":placed.geometry_id.0,"topology_id":face.id.0},
                "exact_single_convex_loop":true,"vertices_mm":vertices,"outward_normal":n}));
        }
    }
    eprintln!("Tolerance planar trim: exported {} faces, skipped {} unsupported or unverifiable planar faces (occurrence-level skips excluded)",patches.len(),skipped);
    Ok(json!({"document_key":document_key,"planar_patches":patches}))
}

fn planar_witness(brep:&BRepTopology,face:&BRepFace,native:&Face,solid:&Solid,
    ids:&std::collections::HashMap<cad_ir::topology::TopologyId,u64>)->Option<(Vec<DVec3>,DVec3)>{
    let SurfaceGeometry::Plane{origin,normal}=&face.surface else{return None};
    let origin=vec(origin.0);let n=vec(normal.0).try_normalize()?;
    if !face.tolerance.is_finite()||face.tolerance<0.||face.tolerance>1e-4{return None}
    let tol=face.tolerance.max(1e-8);
    let support=native.surface()?;
    if !matches!(support.kind,SurfaceKind::Plane)||support.axis_z.try_normalize()?.cross(n).length()>1e-10||
        (support.origin-origin).dot(n).abs()>tol{return None}
    // Require one explicitly closed outer loop and no conflicting wire roles.
    let mut loops=brep.loops.iter().filter(|l|l.face==face.id);
    let l=loops.next()?;
    if loops.next().is_some()||l.role!=WireRole::Outer||!l.is_closed||!(3..=64).contains(&l.coedges.len())||
        (!face.wires.is_empty()&&(face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer])){return None}
    let native_edges:std::collections::HashMap<_,_>=native.iter_edge().map(|e|(e.id(),e)).collect();
    if native_edges.len()!=l.coedges.len(){return None}
    let mut poly=Vec::new();let mut first=None;let mut previous=None;
    let mut used=HashSet::new();
    for id in &l.coedges{
        let c=brep.coedges.iter().find(|e|e.id==*id)?;
        let e=brep.edges.iter().find(|e|e.id==c.edge)?;
        if e.is_closed||e.vertices.len()!=2||!matches!(&e.curve,CurveGeometry::Line{..})||!used.insert(e.id){return None}
        let a=e.oriented_start_vertex(c.orientation)?;let b=e.oriented_end_vertex(c.orientation)?;
        if a==b||previous.is_some_and(|p|p!=a){return None}
        if first.is_none(){first=Some(a)} previous=Some(b);
        let va=vec(brep.vertices.iter().find(|v|v.id==a)?.point.0);
        let vb=vec(brep.vertices.iter().find(|v|v.id==b)?.point.0);
        if !va.is_finite()||!vb.is_finite()||(va-origin).dot(n).abs()>tol||(vb-origin).dot(n).abs()>tol{return None}
        let native_edge=native_edges.get(ids.get(&e.id)?)?;
        let curve=native_edge.nurbs_data()?;
        // A two-pole, degree-one native curve is a straight segment.
        if curve.degree!=1||curve.control_points.len()!=2||curve.periodic{return None}
        let p=native_edge.start_point();let q=native_edge.end_point();
        if !p.is_finite()||!q.is_finite(){return None}
        if !((p.distance(va)<=tol&&q.distance(vb)<=tol)||(q.distance(va)<=tol&&p.distance(vb)<=tol)){return None}
        poly.push(va);
    }
    if first!=previous{return None}
    let mut area_vector=DVec3::ZERO;
    for i in 1..poly.len()-1{area_vector+=(poly[i]-poly[0]).cross(poly[i+1]-poly[0]);}
    let area=area_vector.length()/2.;
    if !area.is_finite()||area<=tol*tol{return None}
    let winding=area_vector.dot(n).signum();
    if winding==0.{return None}
    let mut min_edge=f64::INFINITY;
    for i in 0..poly.len(){
        let j=(i+1)%poly.len();let edge=poly[j]-poly[i];let length=edge.length();
        if !length.is_finite()||length<=tol*10.{return None}min_edge=min_edge.min(length);
        for k in 0..poly.len(){if k!=i&&k!=j{
            if winding*edge.cross(poly[k]-poly[i]).dot(n)<=tol*length{return None}
        }}
    }
    let native_area=native.area();
    if !native_area.is_finite()||(native_area-area).abs()>area*1e-8+tol*min_edge*4.{return None}
    // Native containment establishes material side at strictly interior
    // representative points. Abstain if two distances or samples disagree.
    let center=poly.iter().copied().sum::<DVec3>()/(poly.len() as f64);
    let probe=(tol*32.).max(1e-4);
    if probe*2.>min_edge*0.01{return None}
    let mut side=None;
    for p in std::iter::once(center).chain(poly.iter().map(|v|center*0.9+*v*0.1)){
        for d in [probe,probe*2.]{
            let plus=solid.contains(p+n*d);let minus=solid.contains(p-n*d);
            if plus==minus{return None}
            let outward=if minus{n}else{-n};
            if side.is_some_and(|old:DVec3|old.dot(outward)<0.){return None}
            side=Some(outward);
        }
    }
    Some((poly,side?))
}

/// Exact full-band witness, restricted to two closed circle boundaries and one
/// seam used twice, with exact rectangular native UV p-curve bases. Reject all
/// split circumferences, holes, partial sectors and uncertain material side.
pub fn build_cylinder_trim(document_key:&str,doc:&Document,scene:&ConsumedScene,bundle:&ExactGeometryBundle)->Result<Value,String>{
    if document_key.trim().is_empty(){return Err("document revision required".into())}
    let mut patches=Vec::new();let mut skipped=0usize;let mut seen=HashSet::new();
    for placed in &scene.exact_geometries{
        let key=match placed.identity{
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{key}/geometry/{}",placed.geometry_id.0);
        if !seen.insert(key.clone()){return Err("duplicate placed geometry".into())}
        if placed.viewport_model_index.and_then(|i|scene.models.get(i)).is_some_and(|m|m.suppressed){continue}
        let Some(entry)=bundle.entries.get(&placed.geometry_id) else{continue};
        if !entry.capabilities.exact_solid||!entry.capabilities.complete_topology||!entry.capabilities.face_identity_map||
            !entry.capabilities.edge_identity_map||!entry.capabilities.containment_query||entry.capabilities.display_mesh_only{continue}
        if placed.unit_scale_to_mm!=Some(1.)||!rigid(&placed.world_transform.matrix){continue}
        let Some(g)=doc.geometries.get(&placed.geometry_id) else{continue};
        let brep=match &g.data{GeometryData::BRep(b)|GeometryData::Hybrid{brep:b,..}=>b,_=>continue};
        let [solid]=entry.solids.as_slice() else{continue};
        let m=&placed.world_transform.matrix;
        let native_faces:std::collections::HashMap<_,_>=solid.iter_face().map(|f|(f.id(),f)).collect();
        let edges:std::collections::HashMap<_,_>=brep.edges.iter().map(|e|(e.id,e)).collect();
        let coedges:std::collections::HashMap<_,_>=brep.coedges.iter().map(|e|(e.id,e)).collect();
        let mut loops:std::collections::HashMap<_,Vec<_>>=std::collections::HashMap::new();
        for l in &brep.loops{loops.entry(l.face).or_default().push(l)}
        for face in &brep.faces{
            if !matches!(&face.surface,SurfaceGeometry::Cylinder{..}){continue}
            let Some(native)=entry.occt_face_ids.get(&face.id).and_then(|id|native_faces.get(id)) else{skipped+=1;continue};
            let Some(ls)=loops.get(&face.id) else{skipped+=1;continue};
            let [l]=ls.as_slice() else{skipped+=1;continue};
            let Some((ends,side))=cylinder_witness(face,native,solid,l,&edges,&coedges,&entry.occt_edge_ids) else{skipped+=1;continue};
            let endpoints=ends.map(|p|world(m,p).to_array());
            patches.push(json!({"face":{"occurrence_key":key,"geometry_id":placed.geometry_id.0,"topology_id":face.id.0},
                "exact_full_band":true,"axis_endpoints_mm":endpoints,"material_side":side}));
        }
    }
    eprintln!("Tolerance cylinder trim: exported {} full bands, skipped {} unsupported or unverifiable faces (occurrence-level skips excluded)",patches.len(),skipped);
    Ok(json!({"document_key":document_key,"cylinders":patches}))
}
fn cylinder_witness(face:&BRepFace,native:&Face,solid:&Solid,l:&cad_ir::topology::BRepLoop,
    edges:&std::collections::HashMap<cad_ir::topology::TopologyId,&cad_ir::topology::BRepEdge>,
    coedges:&std::collections::HashMap<cad_ir::topology::TopologyId,&cad_ir::topology::BRepCoedge>,
    ids:&std::collections::HashMap<cad_ir::topology::TopologyId,u64>)->Option<([DVec3;2],&'static str)>{
    let SurfaceGeometry::Cylinder{origin,axis,radius}=&face.surface else{return None};
    let origin=vec(origin.0);let n=vec(axis.0).try_normalize()?;let r=*radius;
    if !origin.is_finite()||!r.is_finite()||r<=0.||!face.tolerance.is_finite()||face.tolerance<0.||face.tolerance>1e-4{return None}
    let tol=face.tolerance.max(1e-8);
    let support=native.surface()?;
    let SurfaceKind::Cylinder{radius:rn}=support.kind else{return None};
    let z=support.axis_z.try_normalize()?;
    if !support.origin.is_finite()||!rn.is_finite()||(rn-r).abs()>tol||z.cross(n).length()>1e-10||
        (support.origin-origin).cross(n).length()>tol{return None}
    if !face.u_periodic||face.v_periodic||l.role!=WireRole::Outer||!l.is_closed||l.coedges.len()!=4||
        (!face.wires.is_empty()&&(face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer])){return None}
    let uv=face.uv_bounds?;
    if !uv.is_valid()||((uv.u.end-uv.u.start)-std::f64::consts::TAU).abs()>1e-7{return None}
    let native_edges:std::collections::HashMap<_,_>=native.iter_edge().map(|e|(e.id(),e)).collect();
    if native_edges.len()!=3{return None}
    let mut uses=std::collections::HashMap::new();let mut first=None;let mut previous=None;
    for id in &l.coedges{
        let c=coedges.get(id)?;let e=edges.get(&c.edge)?;
        let a=e.oriented_start_vertex(c.orientation)?;let b=e.oriented_end_vertex(c.orientation)?;
        if previous.is_some_and(|p|p!=a){return None}if first.is_none(){first=Some(a)}previous=Some(b);
        uses.entry(e.id).or_insert_with(Vec::new).push(c.orientation);
    }
    if first!=previous||uses.len()!=3{return None}
    let mut circles=Vec::new();let mut horizontal=Vec::new();let mut vertical=Vec::new();let mut mapped=HashSet::new();
    let mut seam_count=0;
    for (id,orients) in uses{
        let e=edges.get(&id)?;let native_id=ids.get(&id)?;
        if !mapped.insert(*native_id){return None}
        let ne=native_edges.get(native_id)?;
        let topo=ne.topology_data();
        if topo.degenerated||!topo.same_parameter||!topo.same_range||!topo.tolerance.is_finite()||topo.tolerance<0.||topo.tolerance>1e-4{return None}
        let pcurves=native.pcurves_for_edge(ne,2).ok()?;
        let mut rect_edges=Vec::new();
        for pc in pcurves{
            // An exact degree-one two-pole p-curve is straight. No sampled
            // curve is used as proof; poles encode its entire domain.
            if !pc.nurbs_found||pc.periodic||pc.degree!=1||pc.control_points.len()!=2||
                pc.knots.len()!=2||pc.multiplicities.as_slice()!=[2,2]||
                !pc.first.is_finite()||!pc.last.is_finite()||pc.last<=pc.first||
                !pc.basis_first.is_finite()||!pc.basis_last.is_finite()||
                (pc.basis_first-pc.knots[0]).abs()>1e-9||(pc.basis_last-pc.knots[1]).abs()>1e-9||
                (pc.first-pc.basis_first).abs()>1e-9||(pc.last-pc.basis_last).abs()>1e-9{return None}
            let a=pc.control_points[0];let b=pc.control_points[1];
            if !a.is_finite()||!b.is_finite(){return None}
            rect_edges.push((a,b));
        }
        match &e.curve{
            CurveGeometry::Circle{center,axis,radius,..}=>{
                if orients.len()!=1||!e.is_closed||!e.range.is_valid()||
                    ((e.range.end-e.range.start)-std::f64::consts::TAU).abs()>1e-7||
                    !radius.is_finite()||(*radius-r).abs()>tol||vec(axis.0).try_normalize()?.cross(n).length()>1e-10||
                    !ne.is_closed()||ne.is_seam_on(native)||rect_edges.len()!=1{return None}
                let c=vec(center.0);if !c.is_finite()||(c-origin).cross(n).length()>tol{return None}
                let (a,b)=rect_edges[0];
                if (a.y-b.y).abs()>tol||((a.x-b.x).abs()-std::f64::consts::TAU).abs()>1e-7||
                    (support.origin+z*((a.y+b.y)/2.)-c).length()>tol*4.{return None}
                for p in [ne.start_point(),ne.end_point()]{
                    if !p.is_finite()||(p-c).dot(n).abs()>tol||((p-c).length()-r).abs()>tol{return None}
                }
                horizontal.push((a.x.min(b.x),a.x.max(b.x),(a.y+b.y)/2.));circles.push(c);
            }
            CurveGeometry::Line{direction,..}=>{
                if orients.len()!=2||orients[0]==orients[1]||e.is_closed||ne.is_closed()||!ne.is_seam_on(native)||
                    rect_edges.len()!=2||vec(direction.0).try_normalize()?.cross(n).length()>1e-10{return None}
                let curve=ne.nurbs_data()?;
                if curve.degree!=1||curve.control_points.len()!=2||curve.periodic{return None}
                seam_count+=1;
                for (a,b) in rect_edges{
                    if (a.x-b.x).abs()>1e-7||(a.y-b.y).abs()<=tol{return None}
                    vertical.push(((a.x+b.x)/2.,a.y.min(b.y),a.y.max(b.y)));
                }
            }
            _=>return None
        }
    }
    if circles.len()!=2||horizontal.len()!=2||vertical.len()!=2||seam_count!=1{return None}
    horizontal.sort_by(|a,b|a.2.total_cmp(&b.2));vertical.sort_by(|a,b|a.0.total_cmp(&b.0));
    let (u0,u1,v0)=horizontal[0];let (u2,u3,v1)=horizontal[1];
    if (u0-u2).abs()>1e-7||(u1-u3).abs()>1e-7||
        (vertical[0].0-u0).abs()>1e-7||(vertical[1].0-u1).abs()>1e-7||
        vertical.iter().any(|v|(v.1-v0).abs()>tol||(v.2-v1).abs()>tol){return None}
    let height=v1-v0;if !height.is_finite()||height<=tol*64.||((uv.v.end-uv.v.start)-height).abs()>tol*4.{return None}
    let area=std::f64::consts::TAU*r*height;let native_area=native.area();
    if !area.is_finite()||!native_area.is_finite()||(native_area-area).abs()>area*1e-8+tol*(r+height)*16.{return None}
    let ends=[support.origin+z*v0,support.origin+z*v1];
    // Export points projected onto the canonical IR axis after native parity.
    let ends=ends.map(|p|origin+n*(p-origin).dot(n));
    let u=support.axis_x.try_normalize()?;let v=z.cross(u).try_normalize()?;
    let probe=(tol*32.).max(1e-4);
    if probe*2.>r.min(height)*0.01{return None}
    let mut side=None;
    for f in [0.25,0.5,0.75]{for i in 0..8{
        let a=std::f64::consts::TAU*(i as f64+0.5)/8.;
        let radial=u*a.cos()+v*a.sin();let center=ends[0]+(ends[1]-ends[0])*f;
        for d in [probe,probe*2.]{
            let inside=solid.contains(center+radial*(r-d));let outside=solid.contains(center+radial*(r+d));
            if inside==outside{return None}
            let current=if inside{"inside_radius"}else{"outside_radius"};
            if side.is_some_and(|old|old!=current){return None}side=Some(current);
        }
    }}
    Some((ends,side?))
}
