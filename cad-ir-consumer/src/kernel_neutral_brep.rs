//! Format-neutral recovery of complete, explicitly oriented B-Rep volumes.
//! The pinned cadrum public API does not expose direct shared-vertex,
//! oriented-wire, dual-pcurve or multi-shell construction. Encode the IR
//! topology as in-memory STEP and transfer it through OCCT instead.
//! Never substitute a partial solid for an entire source geometry.
use std::collections::{BTreeMap,BTreeSet,HashMap,HashSet};
use cad_ir::topology::*;
use cadrum::{DVec3,Edge,Face,Shape,ShapeKind,ShapeOrientation,Shell,Solid,SurfaceKind};
use crate::step_brep;

type R<T> = Result<T,String>;

#[derive(Default)]
pub struct RecoveredBrep {
    pub solids:Vec<Solid>,
    /// Independently recovered open sheets; never treated as volumes.
    pub shells:Vec<Shell>,
    pub diagnostics:Vec<String>,
    pub source_faces:usize,
    pub recovered_faces:usize,
    /// Geometry-local, session-only IDs; never persist pointer identities.
    pub face_ids:HashMap<TopologyId,u64>,
    pub edge_ids:HashMap<TopologyId,u64>,
    pub vertex_ids:HashMap<TopologyId,u64>,
}
impl RecoveredBrep {
    pub fn source_face(&self,id:u64)->Option<TopologyId>{reverse(&self.face_ids,id)}
    pub fn source_edge(&self,id:u64)->Option<TopologyId>{reverse(&self.edge_ids,id)}
    pub fn source_vertex(&self,id:u64)->Option<TopologyId>{reverse(&self.vertex_ids,id)}
}
fn reverse(map:&HashMap<TopologyId,u64>,id:u64)->Option<TopologyId>{
    let mut matches=map.iter().filter_map(|(source,target)|(*target==id).then_some(*source));
    let first=matches.next()?;if matches.next().is_some(){None}else{Some(first)}
}

#[derive(Clone,Copy,Debug,Default)]
pub struct RecoveryOptions {
    /// Model-local linear tolerance. Excessive tolerances are rejected
    /// rather than used to merge unrelated or thin-wall boundaries.
    pub sewing_tolerance:Option<f64>,
}

pub fn recover_brep(b:&BRepTopology,options:RecoveryOptions)->R<RecoveredBrep>{
    recover_brep_with_frames(b,&BRepParameterFrames::default(),options)
}

pub fn recover_brep_with_frames(b:&BRepTopology,frames:&BRepParameterFrames,options:RecoveryOptions)->R<RecoveredBrep>{
    frames.validate_for(b)?;
    let normalized=normalize_parameter_curves(b,frames)?;
    let b=&normalized;
    b.validate().map_err(|e|format!("CAD-IR topology validation failed: {e:?}"))?;
    let tol=tolerance(b,options)?;
    let groups=step_brep::regions(b)?;
    let sheet_ids:BTreeSet<_>=b.bodies.iter().flat_map(|body|body.shells.iter().copied()).collect();
    if groups.is_empty()&&sheet_ids.is_empty(){return Err("no explicitly owned volume or sheet".into());}
    // An entire geometry must be recoverable before it can replace the
    // display tessellation. Do not lose sheet bodies, orphan faces or edges.
    let shell_ids:BTreeSet<_>=groups.iter().flat_map(|g|std::iter::once(g.outer).chain(g.voids.iter().copied())).collect();
    if !sheet_ids.is_disjoint(&shell_ids)||sheet_ids.len()+shell_ids.len()!=b.shells.len(){
        return Err("geometry includes unowned or multiply owned shell(s); retain its original representation".into());
    }
    // The frontend still renders solids and sheets through different paths.
    // Reject mixed geometry rather than replacing a complete source display
    // with a solid-only mesh.
    if !groups.is_empty()&&!sheet_ids.is_empty(){return Err("mixed solid/sheet display recovery not supported".into());}
    let mut result=RecoveredBrep{source_faces:b.faces.len(),..Default::default()};
    let mut covered_faces=BTreeSet::new();
    let mut covered_edges=BTreeSet::new();
    let mut covered_vertices=BTreeSet::new();
    for group in &groups {
        let (file,faces,edges,vertices)=step_brep::encode_region(b,frames,group,tol)?;
        if !covered_faces.is_disjoint(&faces)||!covered_edges.is_disjoint(&edges)||!covered_vertices.is_disjoint(&vertices){
            return Err("distinct volume regions share topology IDs; cannot create a unique final identity map".into());
        }
        let solid=step_brep::read_region(&file)?;
        verify_region(b,frames,group,&faces,&edges,&vertices,&solid,tol,&mut result)?;
        covered_faces.extend(faces);covered_edges.extend(edges);covered_vertices.extend(vertices);
        result.solids.push(solid);
    }
    for id in sheet_ids {
        let source=b.shells.iter().find(|s|s.id==id).ok_or("missing sheet shell")?;
        let (shell,faces,edges,vertices)=recover_sheet(b,frames,source,tol,&mut result)?;
        if !covered_faces.is_disjoint(&faces)||!covered_edges.is_disjoint(&edges)||!covered_vertices.is_disjoint(&vertices){
            return Err("independent sheets share source topology IDs".into());
        }
        covered_faces.extend(faces);covered_edges.extend(edges);covered_vertices.extend(vertices);
        result.shells.push(shell);
    }
    if covered_faces.len()!=b.faces.len()||covered_edges.len()!=b.edges.len()||covered_vertices.len()!=b.vertices.len(){
        return Err(format!("incomplete recovery coverage: faces {}/{}, edges {}/{}, vertices {}/{}",
            covered_faces.len(),b.faces.len(),covered_edges.len(),b.edges.len(),covered_vertices.len(),b.vertices.len()));
    }
    result.recovered_faces=covered_faces.len();
    result.diagnostics.push(format!("OCCT recovery: {} verified volume(s), {} open sheet(s), {} face, {} edge, {} vertex identity pairs",
        result.solids.len(),result.shells.len(),result.face_ids.len(),result.edge_ids.len(),result.vertex_ids.len()));
    Ok(result)
}

/// Reparameterize an exact UV curve onto increasing 3D curve parameters.
/// Orientation is relative to the edge's topological forward direction,
/// so compare the edge and p-curve signs, not the face orientation.
fn normalize_parameter_curves(b:&BRepTopology,frames:&BRepParameterFrames)->R<BRepTopology>{
    let mut copy=b.clone();
    for edge in &mut copy.edges {
        if frames.occt_compact_periodic_curves.contains(&edge.id) {
            let CurveGeometry::BSpline(curve)=&edge.curve else{return Err("periodic convention requires spline".into());};
            edge.curve=CurveGeometry::BSpline(curve.expand_occt_compact(edge.range)?);
        }
    }
    for face in &mut copy.faces {
        for (i,p) in face.edge_curves.iter_mut().enumerate(){
            let edge=copy.edges.iter().find(|e|e.id==p.edge).ok_or("UV curve references missing edge")?;
            if frames.occt_compact_periodic_pcurves.contains(&(face.id,i as u32)){
                let Curve2D::BSpline(curve)=&p.curve else{return Err("periodic p-curve convention requires spline".into());};
                p.curve=Curve2D::BSpline(curve.expand_occt_compact(p.range)?);
            }
            reparameterize_pcurve(p,edge)?;
        }
    }
    Ok(copy)
}

fn reparameterize_pcurve(p:&mut EdgeOnFace,e:&BRepEdge)->R<()>{
    if !matches!(e.orientation,Orientation::Forward|Orientation::Reversed)
        || !matches!(p.orientation,Orientation::Forward|Orientation::Reversed)
        || !e.range.is_valid() || !p.range.is_valid()
        || e.range.end<=e.range.start || p.range.end<=p.range.start {
        return Err("invalid p-curve parameter domain/orientation".into());
    }
    let reverse=p.orientation!=e.orientation;
    let scale=(p.range.end-p.range.start)/(e.range.end-e.range.start)*if reverse{-1.}else{1.};
    let offset=(if reverse{p.range.end}else{p.range.start})-scale*e.range.start;
    if !scale.is_finite()||!offset.is_finite()||scale==0.{return Err("invalid p-curve affine map".into());}
    match &mut p.curve{
        Curve2D::Line{origin,direction}=>{
            for i in 0..2{origin.0[i]+=offset*direction.0[i];direction.0[i]*=scale;}
        },
        Curve2D::BSpline(c)=>{
            if c.periodic{return Err("periodic UV curve has no explicit cyclic convention".into());}
            for knot in &mut c.knots{*knot=(*knot-offset)/scale;}
            if reverse{c.knots.reverse();c.multiplicities.reverse();c.control_points.reverse();c.weights.reverse();}
        },
        Curve2D::Circle{..}|Curve2D::Ellipse{..}=>{
            // This IR conic has no independently directed 2D reference frame.
            // Do not convert an angular reversal into a different rational
            // parameter law by silently fitting an arc.
            if (scale-1.).abs()>1e-12 || (offset/std::f64::consts::TAU-(offset/std::f64::consts::TAU).round()).abs()>1e-12 {
                return Err("UV conic needs an explicit directed parameter frame for affine reversal".into());
            }
        },
        Curve2D::Other{..}=>return Err("unsupported p-curve family".into()),
    }
    p.range=ParameterRange2D{start:e.range.start,end:e.range.end};
    p.orientation=e.orientation;
    Ok(())
}

fn tolerance(b:&BRepTopology,options:RecoveryOptions)->R<f64>{
    let declared=b.vertices.iter().map(|v|v.tolerance).chain(b.edges.iter().map(|e|e.tolerance))
        .chain(b.faces.iter().map(|f|f.tolerance)).fold(0.0_f64,f64::max);
    let tol=options.sewing_tolerance.unwrap_or(declared.max(Edge::precision_distance()));
    if !tol.is_finite()||tol<=0.0 {return Err("invalid linear recovery tolerance".into());}
    let mut lo=DVec3::splat(f64::INFINITY);let mut hi=DVec3::splat(f64::NEG_INFINITY);
    for v in &b.vertices{let p=DVec3::from_array(v.point.0);lo=lo.min(p);hi=hi.max(p);}
    let scale=(hi-lo).length();
    if !scale.is_finite()||scale<=0.0||tol>scale*1e-4 {
        return Err(format!("linear tolerance {tol} is excessive or geometry extent is invalid ({scale})"));
    }
    Ok(tol)
}

fn near(a:DVec3,b:DVec3,t:f64)->bool{a.is_finite()&&b.is_finite()&&(a-b).length()<=t}
fn same(a:f64,b:f64,t:f64)->bool{a.is_finite()&&b.is_finite()&&(a-b).abs()<=t}
fn points(s:&Shape)->R<BTreeMap<u64,DVec3>>{
    fn visit(s:&Shape,out:&mut BTreeMap<u64,DVec3>)->R<()> {
        if s.kind()==ShapeKind::Vertex {
            let v=s.try_as_vertex().map_err(|e|format!("OCCT vertex access: {e:?}"))?;
            let p=v.point();
            if let Some(old)=out.insert(v.id(),p){if !near(old,p,1e-12){return Err("one TShape ID has multiple placements".into());}}
        }else{for child in s.children(){visit(&child,out)?;}}
        Ok(())
    }
    let mut result=BTreeMap::new();visit(s,&mut result)?;Ok(result)
}

fn unique<T:Copy>(mut it:impl Iterator<Item=T>,what:&str)->R<T>{
    let first=it.next().ok_or_else(||format!("{what}: no matching final topology"))?;
    if it.next().is_some(){return Err(format!("{what}: ambiguous final topology"));}
    Ok(first)
}

fn insert_pair(map:&mut HashMap<TopologyId,u64>,a:TopologyId,b:u64)->R<()>{
    if map.contains_key(&a)||map.values().any(|id|*id==b){return Err(format!("non-bijective topology mapping for {}",a.0));}
    map.insert(a,b);Ok(())
}

fn boundary_uses(b:&BRepTopology,f:&BRepFace)->R<Vec<Vec<TopologyId>>>{
    let mut out=Vec::new();
    for l in b.loops.iter().filter(|l|l.face==f.id) {
        let edges=l.coedges.iter().map(|id|b.coedges.iter().find(|c|c.id==*id).map(|c|c.edge).ok_or("missing coedge".to_string())).collect::<R<Vec<_>>>()?;
        out.push(edges);
    }
    if out.is_empty(){for id in &f.wires{
        let w=b.wires.iter().find(|w|w.id==*id).ok_or("missing wire")?;
        out.push(w.edge_uses.iter().map(|u|u.edge).collect());
    }}
    Ok(out)
}

fn verify_region(b:&BRepTopology,frames:&BRepParameterFrames,group:&step_brep::RegionSpec,
    face_ids:&BTreeSet<TopologyId>,edge_ids:&BTreeSet<TopologyId>,vertex_ids:&BTreeSet<TopologyId>,
    solid:&Solid,tol:f64,out:&mut RecoveredBrep)->R<()>{
    let shape=Shape::from_solid(solid);
    let shells:Vec<_>=shape.children().into_iter().filter(|s|s.kind()==ShapeKind::Shell).collect();
    if shells.len()!=group.voids.len()+1 {return Err(format!("OCCT changed shell count: expected {}, got {}",group.voids.len()+1,shells.len()));}
    verify_topology(b,frames,face_ids,edge_ids,vertex_ids,&shape,
        solid.iter_face().collect(),solid.iter_edge().collect(),tol,out)?;
    // Validate shell membership after the transfer; a cavity must not become
    // an independent solid or be silently discarded.
    let mut expected=Vec::new();
    for id in std::iter::once(group.outer).chain(group.voids.iter().copied()){
        let shell=b.shells.iter().find(|s|s.id==id).ok_or("missing source shell")?;
        let mut ids=shell.faces.iter().map(|id|out.face_ids[id]).collect::<Vec<_>>();ids.sort_unstable();expected.push(ids);
    }
    let mut actual=shells.iter().map(|s|{let mut ids=s.children().into_iter().filter(|f|f.kind()==ShapeKind::Face).map(|f|f.id()).collect::<Vec<_>>();ids.sort_unstable();ids}).collect::<Vec<_>>();
    expected.sort();actual.sort();
    if expected!=actual{return Err("OCCT changed shell/face ownership".into());}
    if let Some(expected_volume)=planar_region_volume(b,group)? {
        let volume=solid.volume();
        if expected_volume<=0.0 || !same(volume,expected_volume,(expected_volume.abs()*1e-7).max(tol.powi(3))){
            return Err(format!("planar region signed volume changed: source {expected_volume}, OCCT {volume}"));
        }
    }
    Ok(())
}

fn verify_topology(b:&BRepTopology,frames:&BRepParameterFrames,
    face_ids:&BTreeSet<TopologyId>,edge_ids:&BTreeSet<TopologyId>,vertex_ids:&BTreeSet<TopologyId>,
    shape:&Shape,final_faces:Vec<&Face>,final_edges:Vec<&Edge>,tol:f64,out:&mut RecoveredBrep)->R<()>{
    let final_points=points(shape)?;
    if final_points.len()!=vertex_ids.len()||final_edges.len()!=edge_ids.len()||final_faces.len()!=face_ids.len(){
        return Err(format!("OCCT changed topology counts: V {}/{}, E {}/{}, F {}/{}",
            final_points.len(),vertex_ids.len(),final_edges.len(),edge_ids.len(),final_faces.len(),face_ids.len()));
    }
    // Sort final points by X for efficient spatial candidate queries. Reject
    // ambiguous coincident vertices instead of assigning by input order.
    let mut sorted:Vec<_>=final_points.iter().map(|(id,p)|(*id,*p)).collect();
    sorted.sort_by(|a,b|a.1.x.total_cmp(&b.1.x));
    let mut local_vertices=HashSet::new();
    for id in vertex_ids{
        let v=b.vertices.iter().find(|v|v.id==*id).ok_or("missing source vertex")?;
        let p=DVec3::from_array(v.point.0);
        let begin=sorted.partition_point(|(_,q)|q.x<p.x-tol);
        let end=sorted.partition_point(|(_,q)|q.x<=p.x+tol);
        let target=unique(sorted[begin..end].iter().filter(|(_,q)|near(p,*q,tol)).map(|(id,_)|*id),&format!("vertex {}",id.0))?;
        if !local_vertices.insert(target){return Err("two source vertices map to one OCCT vertex".into());}
        insert_pair(&mut out.vertex_ids,*id,target)?;
    }
    // Match edge candidates by the actual shared endpoint TShapes and curve
    // samples. Endpoint coincidence alone cannot distinguish arcs or seams.
    let mut edge_index=BTreeMap::<Vec<u64>,Vec<&Edge>>::new();
    for e in &final_edges{
        let key=points(&Shape::from_edge(e))?.keys().copied().collect::<Vec<_>>();
        edge_index.entry(key).or_default().push(*e);
    }
    for id in edge_ids{
        let e=b.edges.iter().find(|e|e.id==*id).ok_or("missing source edge")?;
        let key=e.vertices.iter().map(|v|out.vertex_ids[v]).collect::<BTreeSet<_>>().into_iter().collect::<Vec<_>>();
        let samples=curve_samples(b,frames,e,tol)?;
        let candidates=edge_index.get(&key).map(Vec::as_slice).unwrap_or(&[]);
        let matching=candidates.iter().copied().filter(|candidate|{
            let topology=candidate.topology_data();
            let range_matches=match &e.curve{
                CurveGeometry::BSpline(_)=>same(topology.first,e.range.start,1e-8)&&same(topology.last,e.range.end,1e-8),
                _=>true,
            };
            range_matches && candidate.is_closed()==e.is_closed && samples.iter().all(|p|{
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(||candidate.project(*p).0))
                    .ok().is_some_and(|q|near(*p,q,tol))
            })
        });
        let target=unique(matching,&format!("edge {}",id.0))?;
        insert_pair(&mut out.edge_ids,*id,target.id())?;
    }
    // Match faces by the full multiset of boundary wire edge identities,
    // retaining repeated seam uses and inner boundaries, not just edge sets.
    let mut face_index=BTreeMap::<Vec<Vec<u64>>,Vec<&Face>>::new();
    for f in &final_faces{
        let mut key=Shape::from_face(f).children().into_iter()
            .filter(|s|s.kind()==ShapeKind::Wire)
            .map(|s|{let mut ids=s.children().into_iter().filter(|x|x.kind()==ShapeKind::Edge).map(|x|x.id()).collect::<Vec<_>>();ids.sort_unstable();ids})
            .collect::<Vec<_>>();
        key.sort();
        face_index.entry(key).or_default().push(*f);
    }
    for id in face_ids{
        let f=b.faces.iter().find(|f|f.id==*id).ok_or("missing source face")?;
        let mut key=boundary_uses(b,f)?.into_iter().map(|l|{
            let mut ids=l.into_iter().map(|e|out.edge_ids[&e]).collect::<Vec<_>>();ids.sort_unstable();ids
        }).collect::<Vec<_>>();key.sort();
        let candidates=face_index.get(&key).map(Vec::as_slice).unwrap_or(&[]);
        let mut valid=Vec::new();
        let mut failures=Vec::new();
        for candidate in candidates{
            match verify_surface(f,frames,candidate,tol).and_then(|_|verify_pcurves(f,candidate,&out.edge_ids)){
                Ok(())=>valid.push(*candidate),
                Err(e)=>failures.push(e),
            }
        }
        let target=unique(valid.into_iter(),&format!("face {} ({})",id.0,failures.join("; ")))?;
        insert_pair(&mut out.face_ids,*id,target.id())?;
    }
    Ok(())
}

/// The pinned public API exposes Shell::sew but not a STEP sheet reader.
/// Construct planar, line-bounded sheets explicitly, then verify the final
/// topology with the same identity checks as volumes. Other surface families
/// remain in the source IR rather than being promoted by an unverified sew.
fn recover_sheet(b:&BRepTopology,frames:&BRepParameterFrames,source:&BRepShell,tol:f64,out:&mut RecoveredBrep)
    ->R<(Shell,BTreeSet<TopologyId>,BTreeSet<TopologyId>,BTreeSet<TopologyId>)>{
    if source.is_closed{return Err("closed shell declared as open sheet".into());}
    let closure=b.shell_closure_report(source.id).ok_or("missing sheet closure report")?;
    if closure.open_edges.is_empty()||!closure.non_manifold_edges.is_empty(){
        return Err("sheet must have a manifold open boundary".into());
    }
    let orientation=b.shell_orientation_report(source.id).ok_or("missing sheet orientation report")?;
    if !orientation.conflicting_edges.is_empty()||!orientation.unknown_edges.is_empty(){
        return Err("sheet contains inconsistent or unknown orientation".into());
    }
    let mut faces=BTreeSet::new();let mut edges=BTreeSet::new();let mut vertices=BTreeSet::new();
    let mut built=Vec::new();
    for fid in &source.faces{
        faces.insert(*fid);
        let face=b.faces.iter().find(|f|f.id==*fid).ok_or("missing sheet face")?;
        let SurfaceGeometry::Plane{origin,normal}=&face.surface else{
            return Err("open sheet construction currently supports planar support only".into());
        };
        if face.orientation!=Orientation::Forward||!face.edge_curves.is_empty()
            ||b.loops.iter().any(|l|l.face==*fid){
            return Err("open sheet requires explicit forward planar wire-only topology".into());
        }
        if face.wire_roles.len()!=face.wires.len()||face.wire_roles.iter().filter(|r|**r==WireRole::Outer).count()!=1
            ||face.wire_roles.contains(&WireRole::Unknown){return Err("sheet has ambiguous loop roles".into());}
        let z=DVec3::from_array(normal.0);
        if !z.is_finite()||z.length_squared()<1e-24{return Err("invalid sheet normal".into());}
        let z=z.normalize();
        let x=frames.surfaces.get(fid).map(|f|DVec3::from_array(f.x.0))
            .unwrap_or_else(||z.cross(if z.x.abs()<0.8{DVec3::X}else{DVec3::Y}).normalize());
        let mut order:Vec<_>=(0..face.wires.len()).collect();
        order.sort_by_key(|i|if face.wire_roles[*i]==WireRole::Outer{0}else{1});
        let mut profile=Vec::new();
        for i in order{
            let w=b.wires.iter().find(|w|w.id==face.wires[i]).ok_or("missing sheet wire")?;
            if !w.is_closed||w.edge_uses.len()<3{return Err("sheet wire must be a closed polygon".into());}
            for (j,u) in w.edge_uses.iter().enumerate(){
                let e=b.edges.iter().find(|e|e.id==u.edge).ok_or("missing sheet edge")?;
                let next=b.edges.iter().find(|e|e.id==w.edge_uses[(j+1)%w.edge_uses.len()].edge).ok_or("missing sheet edge")?;
                if e.oriented_end_vertex(u.orientation)!=next.oriented_start_vertex(w.edge_uses[(j+1)%w.edge_uses.len()].orientation){
                    return Err("discontinuous sheet wire".into());
                }
                if !matches!(&e.curve,CurveGeometry::Line{..})||e.vertices.len()!=2{
                    return Err("open sheet supports nondegenerate straight edges only".into());
                }
                let samples=curve_samples(b,frames,e,tol)?;
                let a=samples[0];let c=*samples.last().ok_or("empty edge samples")?;
                let (a,c)=if e.orientation==u.orientation{(a,c)}else{(c,a)};
                profile.push(Edge::line(a,c).map_err(|err|format!("sheet edge: {err:?}"))?);
                edges.insert(e.id);vertices.extend(e.vertices.iter().copied());
            }
        }
        built.push(Face::face(&cadrum::Surface{origin:DVec3::from_array(origin.0),axis_z:z,axis_x:x,kind:SurfaceKind::Plane},
            profile.iter()).map_err(|err|format!("sheet face: {err:?}"))?);
    }
    let shell=Shell::sew(built.iter(),tol).map_err(|err|format!("open shell sewing: {err:?}"))?;
    if !shell.is_valid(){return Err("open shell BRepCheck failed".into());}
    let shape=Shape::from_shell(&shell);
    let final_faces:Vec<_>=shell.iter_face().collect();
    let mut unique_edges=BTreeMap::new();
    for face in &final_faces{for e in face.iter_edge(){unique_edges.entry(e.id()).or_insert(e);}}
    verify_topology(b,frames,&faces,&edges,&vertices,&shape,final_faces,unique_edges.into_values().collect(),tol,out)?;
    Ok((shell,faces,edges,vertices))
}

/// Divergence-theorem volume for all-line planar boundaries, including
/// negative inner-shell and hole contributions. This is a verification
/// calculation only; it never creates faceted or Boolean-subtracted geometry.
fn planar_region_volume(b:&BRepTopology,group:&step_brep::RegionSpec)->R<Option<f64>>{
    let mut volume=0.0;
    let reference=b.vertices.first().map(|v|DVec3::from_array(v.point.0)).ok_or("no volume reference point")?;
    for sid in std::iter::once(group.outer).chain(group.voids.iter().copied()){
        let shell=b.shells.iter().find(|s|s.id==sid).ok_or("missing source shell")?;
        for id in &shell.faces{
            let f=b.faces.iter().find(|f|f.id==*id).ok_or("missing face")?;
            if !matches!(&f.surface,SurfaceGeometry::Plane{..}){return Ok(None);}
            let mut loops=Vec::<Vec<(TopologyId,Orientation)>>::new();
            for l in b.loops.iter().filter(|l|l.face==f.id){
                let mut uses=Vec::new();
                for id in &l.coedges{
                    let c=b.coedges.iter().find(|c|c.id==*id).ok_or("missing coedge")?;
                    uses.push((c.edge,c.orientation));
                }
                loops.push(uses);
            }
            if loops.is_empty(){for id in &f.wires{
                let w=b.wires.iter().find(|w|w.id==*id).ok_or("missing wire")?;
                loops.push(w.edge_uses.iter().map(|u|(u.edge,u.orientation)).collect());
            }}
            for uses in loops{
                let mut p=Vec::new();
                for (id,o) in uses{
                    let e=b.edges.iter().find(|e|e.id==id).ok_or("missing edge")?;
                    if !matches!(&e.curve,CurveGeometry::Line{..}){return Ok(None);}
                    let start=e.oriented_start_vertex(o).ok_or("missing oriented start vertex")?;
                    let v=b.vertices.iter().find(|v|v.id==start).ok_or("missing vertex")?;
                    p.push(DVec3::from_array(v.point.0)-reference);
                }
                if p.len()<3{return Err("planar polygon has fewer than three edges".into());}
                let sign=if f.orientation==Orientation::Forward{1.0}else{-1.0};
                for i in 1..p.len()-1{volume+=sign*p[0].dot(p[i].cross(p[i+1]))/6.0;}
            }
        }
    }
    Ok(Some(volume))
}

fn curve_samples(b:&BRepTopology,frames:&BRepParameterFrames,e:&BRepEdge,tol:f64)->R<Vec<DVec3>>{
    let mut samples=Vec::new();
    let count=17;
    for i in 0..count{
        let p=e.range.start+(e.range.end-e.range.start)*i as f64/(count-1) as f64;
        let point=match &e.curve{
            CurveGeometry::Line{origin,direction}=>DVec3::from_array(origin.0)+DVec3::from_array(direction.0)*p,
            CurveGeometry::Circle{center,radius,..}=>{
                let f=frames.curves.get(&e.id).ok_or("missing circle frame")?;
                let x=DVec3::from_array(f.x.0);let y=DVec3::from_array(f.z.0).cross(x);
                DVec3::from_array(center.0)+*radius*(x*p.cos()+y*p.sin())
            },
            CurveGeometry::Ellipse{center,major_radius,minor_radius,..}=>{
                let f=frames.curves.get(&e.id).ok_or("missing ellipse frame")?;
                let x=DVec3::from_array(f.x.0);let y=DVec3::from_array(f.z.0).cross(x);
                DVec3::from_array(center.0)+*major_radius*x*p.cos()+*minor_radius*y*p.sin()
            },
            CurveGeometry::BSpline(c)=>spline_point(c,p)?,
            CurveGeometry::Other{..}=>return Err("unsupported source curve".into()),
        };
        if !point.is_finite(){return Err("nonfinite source curve sample".into());}
        samples.push(point);
    }
    let start_id=e.vertices.first().ok_or("edge has no explicit start vertex")?;
    let start=b.vertices.iter().find(|v|v.id==*start_id).ok_or("missing start vertex")?;
    let end=b.vertices.iter().find(|v|v.id==*e.vertices.last().ok_or("missing end vertex")?).ok_or("missing end vertex")?;
    let (a,z)=match e.orientation{Orientation::Forward=>(samples[0],samples[count-1]),Orientation::Reversed=>(samples[count-1],samples[0]),_=>return Err("unknown edge orientation".into())};
    if !near(a,DVec3::from_array(start.point.0),tol)||!near(z,DVec3::from_array(end.point.0),tol){
        return Err(format!("edge {} range does not match its source vertices",e.id.0));
    }
    if matches!(&e.curve,CurveGeometry::Circle{..}|CurveGeometry::Ellipse{..}){
        let span=e.range.end-e.range.start;
        if span>std::f64::consts::TAU+1e-8 || (e.is_closed && !same(span,std::f64::consts::TAU,1e-8)){
            return Err(format!("invalid conic trim span on edge {}",e.id.0));
        }
    }
    Ok(samples)
}

/// Exact basis evaluation at a parameter (not a fitted spline).
fn spline_point(c:&BSplineCurve,t:f64)->R<DVec3>{
    if c.periodic{return Err("periodic NURBS evaluation requires an explicit wrapping convention".into());}
    let n=c.control_points.len();let p=c.degree as usize;
    let k:Vec<_>=c.knots.iter().zip(&c.multiplicities).flat_map(|(k,m)|std::iter::repeat_n(*k,*m as usize)).collect();
    if n<=p||k.len()!=n+p+1||t<k[p]||t>k[n]{return Err("invalid spline evaluation range".into());}
    let span=if t==k[n]{n-1}else{(p..n).find(|i|k[*i]<=t&&t<k[*i+1]).ok_or("missing knot span")?};
    let mut work:Vec<_>=(0..=p).map(|j|{
        let i=span-p+j;let w=c.weights.get(i).copied().unwrap_or(1.);
        (DVec3::from_array(c.control_points[i].0)*w,w)
    }).collect();
    for level in 1..=p{for j in (level..=p).rev(){
        let i=span-p+j;let den=k[i+p-level+1]-k[i];
        let a=if den==0.{0.}else{(t-k[i])/den};
        work[j]=(work[j-1].0*(1.-a)+work[j].0*a,work[j-1].1*(1.-a)+work[j].1*a);
    }}
    if work[p].1<=0.0||!work[p].1.is_finite(){return Err("invalid rational denominator".into());}
    Ok(work[p].0/work[p].1)
}

fn verify_surface(f:&BRepFace,frames:&BRepParameterFrames,face:&Face,tol:f64)->R<()>{
    if let SurfaceGeometry::BSpline(source)=&f.surface{
        let expanded=step_brep::expanded_surface(f,frames,source)?;
        let s=expanded.as_ref().unwrap_or(source);
        let actual=face.nurbs_surface_data().ok_or("NURBS support lost during transfer")?;
        let poles:Vec<_>=s.control_points.iter().flatten().map(|p|DVec3::from_array(p.0)).collect();
        let weights:Vec<_>=s.weights.iter().flatten().copied().collect();
        let knot_eq=|a:&[f64],b:&[f64]|a.len()==b.len()&&a.iter().zip(b).all(|(x,y)|same(*x,*y,1e-8));
        let mult_eq=|a:&[u32],b:&[i32]|a.len()==b.len()&&a.iter().zip(b).all(|(x,y)|i32::try_from(*x).ok()==Some(*y));
        if actual.nu as usize!=s.control_points.len()||actual.nv as usize!=s.control_points.first().map_or(0,Vec::len)
            ||actual.u_degree!=u32::from(s.u_degree)||actual.v_degree!=u32::from(s.v_degree)
            ||actual.u_periodic!=s.u_periodic||actual.v_periodic!=s.v_periodic
            ||poles.len()!=actual.control_points.len()||!poles.iter().zip(&actual.control_points).all(|(a,b)|near(*a,*b,tol))
            ||!knot_eq(&s.u_knots,&actual.u_knots)||!knot_eq(&s.v_knots,&actual.v_knots)
            ||!mult_eq(&s.u_multiplicities,&actual.u_multiplicities)||!mult_eq(&s.v_multiplicities,&actual.v_multiplicities)
            ||(s.rational&&!knot_eq(&weights,&actual.weights)){
            return Err("NURBS support basis changed during transfer".into());
        }
        return Ok(());
    }
    let s=face.surface().ok_or("analytic support lost during transfer")?;
    let check=match (&f.surface,s.kind){
        (SurfaceGeometry::Plane{origin,normal},SurfaceKind::Plane)=>{
            let n=DVec3::from_array(normal.0).normalize();
            s.axis_z.dot(n).abs()>=1.-1e-8&&(s.origin-DVec3::from_array(origin.0)).dot(n).abs()<=tol
        },
        (SurfaceGeometry::Cylinder{origin,axis,radius},SurfaceKind::Cylinder{radius:r})=>
            near(s.origin,DVec3::from_array(origin.0),tol)&&near(s.axis_z,DVec3::from_array(axis.0),1e-8)&&same(r,*radius,tol),
        (SurfaceGeometry::Cone{origin,axis,semi_angle},SurfaceKind::Cone{radius:r,semi_angle:a})=>
            near(s.origin,DVec3::from_array(origin.0),tol)&&near(s.axis_z,DVec3::from_array(axis.0),1e-8)&&same(a,*semi_angle,1e-8)
                &&frames.cone_reference_radii.get(&f.id).is_some_and(|radius|same(*radius,r,tol)),
        (SurfaceGeometry::Sphere{center,radius},SurfaceKind::Sphere{radius:r})=>near(s.origin,DVec3::from_array(center.0),tol)&&same(r,*radius,tol),
        (SurfaceGeometry::Torus{center,axis,major_radius,minor_radius},SurfaceKind::Torus{major_radius:a,minor_radius:r})=>
            near(s.origin,DVec3::from_array(center.0),tol)&&near(s.axis_z,DVec3::from_array(axis.0),1e-8)&&same(a,*major_radius,tol)&&same(r,*minor_radius,tol),
        _=>false,
    };
    if !check{return Err("analytic surface type/parameters changed".into());}
    if let SurfaceGeometry::Plane{normal,..}=&f.surface {
        let source_normal=DVec3::from_array(normal.0).normalize()
            *if f.orientation==Orientation::Forward{1.0}else{-1.0};
        let actual_normal=s.axis_z*match Shape::from_face(face).orientation(){
            ShapeOrientation::Forward=>1.0,ShapeOrientation::Reversed=>-1.0,
            _=>return Err("final planar face orientation is not explicit".into()),
        };
        if source_normal.dot(actual_normal)<1.0-1e-8 {
            return Err("effective planar face orientation changed".into());
        }
    }
    if let Some(frame)=frames.surfaces.get(&f.id){
        if !near(s.axis_x,DVec3::from_array(frame.x.0),1e-8)||!near(s.axis_z,DVec3::from_array(frame.z.0),1e-8){
            return Err("source surface parameter frame changed".into());
        }
    }
    Ok(())
}

/// Sufficient mathematical equivalence checks, independent of display samples.
/// Equal B-spline bases permit a common rational weight factor. Linear
/// polynomial functions are represented exactly by their Greville coefficients.
/// A different knot insertion/degree elevation is conservatively rejected
/// until a common-basis conversion is available.
fn verify_pcurve_basis(source:&EdgeOnFace,actual:&cadrum::PCurveData)->R<()>{
    if !actual.nurbs_found || actual.periodic || actual.control_points.is_empty()
        || !same(actual.first,source.range.start,1e-8)||!same(actual.last,source.range.end,1e-8) {
        return Err("missing exact UV basis or changed edge parameter domain".into());
    }
    let eq=|a:f64,b:f64|same(a,b,1e-9*(1.+a.abs().max(b.abs())));
    let n=actual.control_points.len();
    let degree=actual.degree as usize;
    if degree==0||degree>=n||actual.knots.len()!=actual.multiplicities.len(){
        return Err("invalid returned UV spline basis".into());
    }
    let mut knots=Vec::new();
    for (k,m) in actual.knots.iter().zip(&actual.multiplicities){
        if *m<=0||*m as usize>degree+1||!k.is_finite(){return Err("invalid UV knot multiplicity".into());}
        knots.extend(std::iter::repeat_n(*k,*m as usize));
    }
    if knots.len()!=n+degree+1||knots.windows(2).any(|w|w[0]>w[1]){
        return Err("invalid expanded UV knots".into());
    }
    let weights=if actual.weights.is_empty(){vec![1.;n]}else{actual.weights.clone()};
    if weights.len()!=n||weights.iter().any(|w|!w.is_finite()||*w<=0.){
        return Err("invalid returned UV weights".into());
    }
    match &source.curve{
        Curve2D::Line{origin,direction}=>{
            if weights.iter().any(|w|!eq(*w/weights[0],1.)){return Err("rational UV line has nonuniform weights".into());}
            let span=actual.basis_last-actual.basis_first;
            if span<=0.||!span.is_finite(){return Err("invalid UV line basis domain".into());}
            for j in 0..n{
                let g=knots[j+1..j+degree+1].iter().sum::<f64>()/degree as f64;
                let t=source.range.start+(g-actual.basis_first)/span*(source.range.end-source.range.start);
                let p=actual.control_points[j];
                if !eq(p.x,origin.0[0]+direction.0[0]*t)||!eq(p.y,origin.0[1]+direction.0[1]*t){
                    return Err("UV line polynomial coefficients differ".into());
                }
            }
        },
        Curve2D::BSpline(c)=>{
            if c.periodic||c.degree as usize!=degree||c.control_points.len()!=n
                ||c.knots.len()!=actual.knots.len()||c.multiplicities.len()!=actual.multiplicities.len()
                ||!c.knots.iter().zip(&actual.knots).all(|(a,b)|eq(*a,*b))
                ||!c.multiplicities.iter().zip(&actual.multiplicities).all(|(a,b)|i32::try_from(*a).ok()==Some(*b)){
                return Err("UV spline differs in degree or knot basis (common-basis conversion required)".into());
            }
            let expected=if c.weights.is_empty(){vec![1.;n]}else{c.weights.clone()};
            if expected.len()!=n||expected.iter().any(|w|!w.is_finite()||*w<=0.){return Err("invalid source UV weights".into());}
            for j in 0..n{
                let p=actual.control_points[j];let q=c.control_points[j];
                if !eq(p.x,q.0[0])||!eq(p.y,q.0[1])||!eq(weights[j]/weights[0],expected[j]/expected[0]){
                    return Err("UV spline homogeneous coefficients differ".into());
                }
            }
        },
        _=>return Err("exact UV conic basis equivalence is not implemented".into()),
    }
    Ok(())
}

fn verify_pcurves(source:&BRepFace,face:&Face,map:&HashMap<TopologyId,u64>)->R<()>{
    // Planar legacy boundaries have no source UV data to compare. All
    // explicitly supplied UV branches must survive, including both seam uses.
    let mut by_edge=BTreeMap::<TopologyId,Vec<&EdgeOnFace>>::new();
    for p in &source.edge_curves{by_edge.entry(p.edge).or_default().push(p);}
    for (id,curves) in by_edge{
        let eid=map.get(&id).ok_or("p-curve edge has no final identity")?;
        let edge=face.iter_edge().find(|e|e.id()==*eid).ok_or("p-curve edge missing from final face")?;
        let mut actual=face.pcurves_for_edge(edge,17).map_err(|e|format!("cannot inspect final p-curves: {e:?}"))?;
        // Some OCCT versions expose the seam branch selected by the edge
        // occurrence orientation. Inspect both occurrences in the face wires
        // rather than using only the unique edge cache.
        if curves.len()==2 && edge.is_seam_on(face) {
            for wire in Shape::from_face(face).children().into_iter().filter(|s|s.kind()==ShapeKind::Wire) {
                for occurrence in wire.children().into_iter().filter(|s|s.kind()==ShapeKind::Edge && s.id()==*eid) {
                    let oriented=occurrence.try_as_edge().map_err(|e|format!("seam occurrence: {e:?}"))?;
                    for branch in face.pcurves_for_edge(&oriented,17).map_err(|e|format!("seam p-curve: {e:?}"))? {
                        let duplicate=actual.iter().any(|a|{
                            a.points.len()==branch.points.len()
                                && same(a.first,branch.first,1e-10)&&same(a.last,branch.last,1e-10)
                                && a.points.iter().zip(&branch.points).all(|(p,q)|same(p.x,q.x,1e-10)&&same(p.y,q.y,1e-10))
                        });
                        if !duplicate{actual.push(branch);}
                    }
                }
            }
        }
        if actual.len()!=curves.len()||(curves.len()==2&&!edge.is_seam_on(face)){
            return Err(format!("edge {} lost p-curve branches or seam topology",id.0));
        }
        let mut used=HashSet::new();
        for c in curves{
            let expected=(0..17).map(|i|{
                let p=c.range.start+(c.range.end-c.range.start)*i as f64/16.;
                c.curve.point_at_parameter(p).ok_or("source p-curve cannot be evaluated".to_string())
            }).collect::<R<Vec<_>>>()?;
            let match_idx=unique(actual.iter().enumerate().filter(|(idx,a)|{
                !used.contains(idx)&&a.points.len()==17&&expected.iter().zip(&a.points)
                    .all(|(e,a)|same(e.0[0],a.x,1e-6)&&same(e.0[1],a.y,1e-6))
                    && verify_pcurve_basis(c,a).is_ok()
            }).map(|(i,_)|i),&format!("edge {} UV branch (exact basis and trim)",id.0))?;
            used.insert(match_idx);
        }
    }
    Ok(())
}


#[cfg(test)]
mod curve_tests{
    use super::*;
    #[test]
    fn framed_ellipse_preserves_major_axis_and_trim(){
        let frame=ParameterFrame3{x:Direction3([0.,1.,0.]),z:Direction3([0.,0.,1.])};
        let mut frames=BRepParameterFrames::default();let id=TopologyId(3);
        frames.curves.insert(id,frame);
        let mut b=BRepTopology{vertices:vec![],edges:vec![],wires:vec![],loops:vec![],coedges:vec![],faces:vec![],shells:vec![],solids:vec![],regions:vec![],bodies:vec![],compounds:vec![]};
        b.vertices.push(BRepVertex{id:TopologyId(1),point:Point3([0.,3.,0.]),tolerance:1e-7});
        b.vertices.push(BRepVertex{id:TopologyId(2),point:Point3([-2.,0.,0.]),tolerance:1e-7});
        let e=BRepEdge{id,vertices:vec![TopologyId(1),TopologyId(2)],curve:CurveGeometry::Ellipse{center:Point3([0.,0.,0.]),axis:frame.z,major_radius:3.,minor_radius:2.},
            range:ParameterRange{start:0.,end:std::f64::consts::FRAC_PI_2},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false};
        let samples=curve_samples(&b,&frames,&e,1e-7).unwrap();
        assert!(near(samples[0],DVec3::new(0.,3.,0.),1e-7));
        assert!(near(samples[8],DVec3::new(-2f64.sqrt(),3./2f64.sqrt(),0.),1e-7));
        assert!(curve_samples(&b,&BRepParameterFrames::default(),&e,1e-7).is_err());
    }
}

#[cfg(test)]
mod uv_affine_tests{
    use super::*;
    #[test]
    fn reversed_uv_line_and_rational_spline_preserve_parameter_values(){
        let edge=BRepEdge{id:TopologyId(1),vertices:vec![],curve:CurveGeometry::Line{origin:Point3([0.,0.,0.]),direction:Direction3([1.,0.,0.])},range:ParameterRange{start:2.,end:6.},orientation:Orientation::Forward,tolerance:0.,is_closed:false};
        for curve in [Curve2D::Line{origin:Point2([2.,3.]),direction:Point2([1.,2.])},
            Curve2D::BSpline(BSplineCurve2D{degree:1,control_points:vec![Point2([1.,0.]),Point2([3.,4.])],knots:vec![10.,12.],multiplicities:vec![2,2],weights:vec![1.,2.],periodic:false,rational:true})]{
            let mut p=EdgeOnFace{edge:edge.id,curve:curve.clone(),range:ParameterRange2D{start:10.,end:12.},orientation:Orientation::Reversed};
            reparameterize_pcurve(&mut p,&edge).unwrap();
            for i in 0..=4{
                let a=p.curve.point_at_parameter(2.+i as f64).unwrap();
                let b=curve.point_at_parameter(12.-0.5*i as f64).unwrap();
                assert!(same(a.0[0],b.0[0],1e-12)&&same(a.0[1],b.0[1],1e-12));
            }
        }
    }
}
