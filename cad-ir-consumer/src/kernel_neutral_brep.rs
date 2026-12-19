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
    let (analytic_uv, spline_uv)=verify_source_uv_geometry(b,frames,tol)?;
    let certified_uv=certify_affine_support_curves(b,frames,tol)?+certify_analytic_conic_supports(b,frames,tol)?+certify_planar_spline_supports(b,frames,tol)?;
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
    result.diagnostics.push(format!("Source UV/3D spatial check: {analytic_uv} analytic and {spline_uv} NURBS support branch(es) sampled; {certified_uv} branch(es) also satisfy a full-domain coefficient bound"));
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
            // Anchor trim endpoints exactly instead of subtracting a
            // potentially large affine offset. This avoids rejecting the
            // mapped trim because its boundary knot rounded inward.
            let anchor=if reverse{p.range.end}else{p.range.start};
            let other=if reverse{p.range.start}else{p.range.end};
            for knot in &mut c.knots{
                *knot=if *knot==anchor{e.range.start}
                    else if *knot==other{e.range.end}
                    else{e.range.start+(*knot-anchor)/scale};
            }
            if c.knots.iter().any(|k|!k.is_finite()){
                return Err("nonfinite reparameterized UV knot".into());
            }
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

/// Transfer supported sheet faces with their native carriers, trimmed
/// boundaries and p-curves. No sewing or volume coercion is used.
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
    let (step,faces,edges,vertices)=step_brep::encode_sheet(b,frames,source.id,tol)?;
    let shell=step_brep::read_sheet(&step)?;
    let shape=Shape::from_shell(&shell);
    let final_faces:Vec<_>=shell.iter_face().collect();
    let mut unique_edges=BTreeMap::new();
    let mut incidence=BTreeMap::<u64,usize>::new();
    for face in &final_faces{
        for e in face.iter_edge(){unique_edges.entry(e.id()).or_insert(e);}
        for wire in Shape::from_face(face).children().into_iter().filter(|s|s.kind()==ShapeKind::Wire){
            for edge in wire.children().into_iter().filter(|s|s.kind()==ShapeKind::Edge){
                *incidence.entry(edge.id()).or_default()+=1;
            }
        }
    }
    if incidence.values().all(|n|*n!=1)||incidence.values().any(|n|*n>2){
        return Err("transferred sheet does not have a manifold open boundary".into());
    }
    verify_topology(b,frames,&faces,&edges,&vertices,&shape,final_faces,unique_edges.into_values().collect(),tol,out)?;
    let expected_open:BTreeSet<_>=closure.open_edges.iter().map(|id|out.edge_ids[id]).collect();
    let actual_open:BTreeSet<_>=incidence.iter().filter_map(|(id,n)|(*n==1).then_some(*id)).collect();
    if expected_open!=actual_open{return Err("STEP transfer changed open sheet boundary".into());}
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

/// After UV curves are normalized to the 3D edge's increasing parameter,
/// compare their lifted points on each analytic or NURBS support independently.
/// This is a spatial sampling check, not a proof of full-domain equivalence.
fn verify_source_uv_geometry(b:&BRepTopology,frames:&BRepParameterFrames,tol:f64)->R<(usize,usize)>{
    let mut analytic=0;
    let mut spline=0;
    let mut samples=HashMap::<TopologyId,Vec<DVec3>>::new();
    for face in &b.faces {
        if face.edge_curves.is_empty(){continue;}
        // Evaluate the identical explicit periodic expansion used for STEP
        // encoding. Do not wrap arbitrary native UV values or invent periods.
        let expanded=match &face.surface{
            SurfaceGeometry::BSpline(source)=>step_brep::expanded_surface(face,frames,source)?,
            _=>None,
        };
        let support=match &face.surface{
            SurfaceGeometry::BSpline(source)=>Some(expanded.as_ref().unwrap_or(source)),
            _=>None,
        };
        for (branch,uv) in face.edge_curves.iter().enumerate(){
            let edge=b.edges.iter().find(|e|e.id==uv.edge).ok_or("UV branch references missing edge")?;
            if !samples.contains_key(&edge.id){
                samples.insert(edge.id,curve_samples(b,frames,edge,tol)?);
            }
            let points=&samples[&edge.id];
            for (i,point) in points.iter().enumerate(){
                // Both domains are ascending and normalized to the same
                // curve law before this routine; no coedge sense flip here.
                let t=uv.range.start+(uv.range.end-uv.range.start)*i as f64/(points.len()-1) as f64;
                let p=uv.curve.point_at_parameter(t).ok_or_else(||format!("face {} edge {} UV branch {branch} cannot evaluate parameter {t}",face.id.0,edge.id.0))?;
                let lifted=match support{
                    Some(surface)=>nurbs_support_point(surface,p),
                    None=>analytic_support_point(face,frames,p),
                }.map_err(|err|format!("face {} edge {} UV branch {branch} at parameter {t}: {err}",face.id.0,edge.id.0))?;
                let error=(lifted-*point).length();
                if !error.is_finite()||error>tol {
                    return Err(format!("face {} edge {} UV branch {branch} differs from 3D curve at parameter {t}: residual {error}, tolerance {tol}",face.id.0,edge.id.0));
                }
            }
            if support.is_some(){spline+=1;}else{analytic+=1;}
        }
    }
    Ok((analytic,spline))
}

fn analytic_support_point(face:&BRepFace,frames:&BRepParameterFrames,uv:Point2)->R<DVec3>{
    let frame=frames.surfaces.get(&face.id).ok_or_else(||format!("face {} lacks source UV frame",face.id.0))?;
    let x=DVec3::from_array(frame.x.0);
    let z=DVec3::from_array(frame.z.0);
    let y=z.cross(x);
    let [u,v]=uv.0;
    let radial=x*u.cos()+y*u.sin();
    let point=match &face.surface {
        SurfaceGeometry::Plane{origin,..}=>DVec3::from_array(origin.0)+x*u+y*v,
        SurfaceGeometry::Cylinder{origin,radius,..}=>DVec3::from_array(origin.0)+radial*(*radius)+z*v,
        SurfaceGeometry::Cone{origin,semi_angle,..}=>{
            let radius=*frames.cone_reference_radii.get(&face.id).ok_or("cone lacks reference radius")?;
            DVec3::from_array(origin.0)+radial*(radius+v*semi_angle.sin())+z*(v*semi_angle.cos())
        },
        SurfaceGeometry::Sphere{center,radius}=>DVec3::from_array(center.0)+(radial*v.cos()+z*v.sin())*(*radius),
        SurfaceGeometry::Torus{center,major_radius,minor_radius,..}=>DVec3::from_array(center.0)+radial*(*major_radius+*minor_radius*v.cos())+z*(*minor_radius*v.sin()),
        _=>return Err("analytic UV evaluation requires an analytic support".into()),
    };
    if !point.is_finite(){return Err("nonfinite source surface sample".into());}
    Ok(point)
}

/// Nonzero B-spline basis coefficients in the active knot span.
/// This is Cox–de Boor evaluation on an explicit nonperiodic knot vector.
fn support_axis_basis(knots:&[f64],mult:&[u32],n:usize,degree:u8,t:f64)->R<(usize,Vec<f64>)>{
    let p=usize::from(degree);
    if !t.is_finite()||p==0||n<=p||knots.len()!=mult.len()
        ||knots.iter().any(|k|!k.is_finite())||knots.windows(2).any(|w|w[0]>=w[1])
        ||mult.iter().any(|m|*m==0||*m>u32::from(degree)+1){
        return Err("invalid NURBS support axis".into());
    }
    let total=mult.iter().try_fold(0usize,|sum,m|sum.checked_add(*m as usize))
        .ok_or("NURBS knot count overflow")?;
    if total!=n.checked_add(p+1).ok_or("NURBS knot count overflow")?{
        return Err("invalid NURBS support knot count".into());
    }
    let k:Vec<_>=knots.iter().zip(mult).flat_map(|(k,m)|std::iter::repeat_n(*k,*m as usize)).collect();
    if t<k[p]||t>k[n]{return Err("UV parameter outside active NURBS support domain".into());}
    let span=if t==k[n]{n-1}else{(p..n).find(|i|k[*i]<=t&&t<k[*i+1]).ok_or("missing NURBS knot span")?};
    let mut basis=vec![0.;p+1];
    let mut left=vec![0.;p+1];
    let mut right=vec![0.;p+1];
    basis[0]=1.;
    for j in 1..=p{
        left[j]=t-k[span+1-j];
        right[j]=k[span+j]-t;
        let mut saved=0.;
        for r in 0..j{
            let den=right[r+1]+left[j-r];
            let q=if den==0.{0.}else{basis[r]/den};
            basis[r]=saved+right[r+1]*q;
            saved=left[j-r]*q;
        }
        basis[j]=saved;
    }
    if basis.iter().any(|x|!x.is_finite())||(basis.iter().sum::<f64>()-1.).abs()>1e-9{
        return Err("invalid NURBS support basis values".into());
    }
    Ok((span-p,basis))
}

/// Tensor-product NURBS evaluation in homogeneous coordinates. Both U and V
/// use the original parameter units, with one common rational denominator.
fn nurbs_support_point(s:&BSplineSurface,uv:Point2)->R<DVec3>{
    if s.u_periodic||s.v_periodic{return Err("cyclic NURBS support requires explicit expansion".into());}
    let rows=s.control_points.len();
    let cols=s.control_points.first().map_or(0,Vec::len);
    if s.control_points.iter().any(|row|row.len()!=cols)
        ||(s.rational&&(s.weights.len()!=rows||s.weights.iter().any(|row|row.len()!=cols))){
        return Err("invalid NURBS support grid".into());
    }
    let (iu,bu)=support_axis_basis(&s.u_knots,&s.u_multiplicities,rows,s.u_degree,uv.0[0])?;
    let (iv,bv)=support_axis_basis(&s.v_knots,&s.v_multiplicities,cols,s.v_degree,uv.0[1])?;
    let mut numerator=DVec3::ZERO;
    let mut denominator=0.;
    for (i,u) in bu.iter().enumerate(){for (j,v) in bv.iter().enumerate(){
        let point=DVec3::from_array(s.control_points[iu+i][iv+j].0);
        let w=if s.rational{s.weights[iu+i][iv+j]}else{1.};
        if !point.is_finite()||!w.is_finite()||w<=0.{return Err("invalid NURBS support pole or weight".into());}
        let coefficient=(*u)*(*v)*w;
        numerator+=point*coefficient;
        denominator+=coefficient;
    }}
    if !denominator.is_finite()||denominator<=0.{return Err("invalid NURBS support denominator".into());}
    let point=numerator/denominator;
    if !point.is_finite(){return Err("nonfinite NURBS support sample".into());}
    Ok(point)
}

/// A sufficient full-domain certificate for affine UV restrictions of a
/// NURBS surface. Equal positive rational bases give a convex combination of
/// pole errors and thus bound the error over the entire common basis domain.
/// Arbitrary surface/curve compositions still require a different proof.
struct IsoBasis {degree:u8,knots:Vec<f64>,mult:Vec<u32>,poles:Vec<DVec3>,weights:Vec<f64>}
fn affine_iso_basis(s:&BSplineSurface,uv:&EdgeOnFace)->R<Option<IsoBasis>>{
    let Curve2D::Line{origin,direction}=&uv.curve else{return Ok(None);};
    let [du,dv]=direction.0;
    let (vary_u,offset,scale,fixed)=if dv==0.&&du!=0.{(true,origin.0[0],du,origin.0[1])}
        else if du==0.&&dv!=0.{(false,origin.0[1],dv,origin.0[0])}else{return Ok(None);};
    if !scale.is_finite()||!offset.is_finite()||s.u_periodic||s.v_periodic{return Ok(None);}
    let rows=s.control_points.len();let cols=s.control_points.first().map_or(0,Vec::len);
    let (degree,mut knots,mut mult,count,start,basis)=if vary_u{
        let (i,b)=support_axis_basis(&s.v_knots,&s.v_multiplicities,cols,s.v_degree,fixed)?;
        (s.u_degree,s.u_knots.clone(),s.u_multiplicities.clone(),rows,i,b)
    }else{
        let (i,b)=support_axis_basis(&s.u_knots,&s.u_multiplicities,rows,s.u_degree,fixed)?;
        (s.v_degree,s.v_knots.clone(),s.v_multiplicities.clone(),cols,i,b)
    };
    let mut poles=Vec::with_capacity(count);let mut weights=Vec::with_capacity(count);
    for j in 0..count{
        let mut numerator=DVec3::ZERO;let mut weight=0.;
        for (k,coefficient) in basis.iter().enumerate(){
            let (u,v)=if vary_u{(j,start+k)}else{(start+k,j)};
            let p=DVec3::from_array(s.control_points.get(u).and_then(|r|r.get(v)).ok_or("invalid iso control grid")?.0);
            let w=if s.rational{*s.weights.get(u).and_then(|r|r.get(v)).ok_or("invalid iso weight grid")?}else{1.};
            if !p.is_finite()||!w.is_finite()||w<=0.{return Err("invalid iso pole weight".into());}
            let a=*coefficient*w;
            numerator+=p*a;weight+=a;
        }
        if !weight.is_finite()||weight<=0.{return Err("invalid iso denominator".into());}
        poles.push(numerator/weight);weights.push(weight);
    }
    for knot in &mut knots{*knot=(*knot-offset)/scale;}
    if scale<0.{knots.reverse();mult.reverse();poles.reverse();weights.reverse();}
    if knots.iter().any(|k|!k.is_finite())||knots.windows(2).any(|w|w[0]>=w[1]){return Ok(None);}
    Ok(Some(IsoBasis{degree,knots,mult,poles,weights}))
}

fn certify_iso_basis(iso:&IsoBasis,e:&BRepEdge,tol:f64)->R<bool>{
    match &e.curve{
        CurveGeometry::BSpline(c)=>{
            if c.periodic||iso.degree!=c.degree||iso.knots!=c.knots||iso.mult!=c.multiplicities||iso.poles.len()!=c.control_points.len(){return Ok(false);}
            let weights=if c.rational{c.weights.clone()}else{vec![1.;c.control_points.len()]};
            if weights.len()!=iso.weights.len()||weights.is_empty(){return Ok(false);}
            // Exact proportionality in the represented floating coefficients.
            // Do not promote near-equal knot/weight sequences to a certificate.
            if weights.iter().zip(&iso.weights).any(|(a,b)|*a/weights[0]!=*b/iso.weights[0]){return Ok(false);}
            Ok(iso.poles.iter().zip(&c.control_points).all(|(a,b)|near(*a,DVec3::from_array(b.0),tol)))
        },
        CurveGeometry::Line{origin,direction}=>{
            if iso.weights.iter().any(|w|*w!=iso.weights[0]){return Ok(false);}
            let p=usize::from(iso.degree);
            let k:Vec<_>=iso.knots.iter().zip(&iso.mult).flat_map(|(k,m)|std::iter::repeat_n(*k,*m as usize)).collect();
            if p==0||k.len()!=iso.poles.len()+p+1{return Ok(false);}
            let origin=DVec3::from_array(origin.0);let direction=DVec3::from_array(direction.0);
            Ok(iso.poles.iter().enumerate().all(|(i,pole)|{
                let t=k[i+1..i+p+1].iter().sum::<f64>()/p as f64;
                near(*pole,origin+direction*t,tol)
            }))
        },
        _=>Ok(false),
    }
}

fn certify_affine_support_curves(b:&BRepTopology,frames:&BRepParameterFrames,tol:f64)->R<usize>{
    let mut count=0;
    for face in &b.faces{
        if face.edge_curves.is_empty(){continue;}
        let SurfaceGeometry::BSpline(source)=&face.surface else{continue;};
        let expanded=step_brep::expanded_surface(face,frames,source)?;
        let surface=expanded.as_ref().unwrap_or(source);
        for uv in &face.edge_curves{
            let edge=b.edges.iter().find(|e|e.id==uv.edge).ok_or("iso branch has no source edge")?;
            if let Some(iso)=affine_iso_basis(surface,uv)?{
                if certify_iso_basis(&iso,edge,tol)?{count+=1;}
            }
        }
    }
    Ok(count)
}

/// An affine planar lift commutes with rational B-spline evaluation.
/// Identical knots, degree and positive weights give a convex partition of
/// unity, so the largest pole residual bounds the error over the full trim.
fn certify_planar_spline_supports(b:&BRepTopology,frames:&BRepParameterFrames,tol:f64)->R<usize>{
    let mut count=0;
    for face in &b.faces{
        let SurfaceGeometry::Plane{origin,..}=&face.surface else{continue;};
        for uv in &face.edge_curves{
            let Curve2D::BSpline(c)=&uv.curve else{continue;};
            let edge=b.edges.iter().find(|e|e.id==uv.edge).ok_or("planar UV edge missing")?;
            let CurveGeometry::BSpline(d)=&edge.curve else{continue;};
            if c.periodic||d.periodic||c.degree!=d.degree||c.knots!=d.knots||c.multiplicities!=d.multiplicities
                ||c.control_points.len()!=d.control_points.len()||c.rational!=d.rational{continue;}
            if c.rational&&(c.weights!=d.weights||c.weights.len()!=c.control_points.len()
                ||c.weights.iter().any(|w|!w.is_finite()||*w<=0.)){continue;}
            let frame=frames.surfaces.get(&face.id).ok_or("planar spline UV frame missing")?;
            let x=DVec3::from_array(frame.x.0);let y=DVec3::from_array(frame.z.0).cross(x);
            let center=DVec3::from_array(origin.0);
            let mut max_error=0.0_f64;
            for (p,q) in c.control_points.iter().zip(&d.control_points){
                let error=(center+x*p.0[0]+y*p.0[1]-DVec3::from_array(q.0)).length();
                if !error.is_finite(){return Err("nonfinite planar spline coefficient residual".into());}
                max_error=max_error.max(error);
            }
            if max_error>tol{return Err(format!("face {} edge {} planar spline pole residual {max_error} exceeds {tol}",face.id.0,edge.id.0));}
            count+=1;
        }
    }
    Ok(count)
}

/// A conic and its lifted UV branch both have C+A cos(t)+B sin(t)
/// when the support is planar, or a fixed latitude of a revolution surface.
/// Prove a uniform spatial residual bound by comparing these coefficients;
/// this is not a fit to chart samples or a rational reparameterization.
fn certify_analytic_conic_supports(b:&BRepTopology,frames:&BRepParameterFrames,tol:f64)->R<usize>{
    let mut count=0;
    for face in &b.faces{
        for uv in &face.edge_curves{
            let edge=b.edges.iter().find(|e|e.id==uv.edge).ok_or("conic UV edge missing")?;
            let (center,major,minor)=match &edge.curve{
                CurveGeometry::Circle{center,radius,..}=>(center.0,*radius,*radius),
                CurveGeometry::Ellipse{center,major_radius,minor_radius,..}=>(center.0,*major_radius,*minor_radius),
                _=>continue,
            };
            let harmonic=match (&face.surface,&uv.curve){
                (SurfaceGeometry::Plane{..},Curve2D::Circle{..}|Curve2D::Ellipse{..})=>true,
                (SurfaceGeometry::Cylinder{..}|SurfaceGeometry::Cone{..}|SurfaceGeometry::Sphere{..}|SurfaceGeometry::Torus{..},
                    Curve2D::Line{direction,..})=>direction.0[0].abs()==1. && direction.0[1]==0.,
                _=>false,
            };
            if !harmonic{continue;}
            let frame=frames.curves.get(&edge.id).ok_or("conic lacks angular frame")?;
            let x=DVec3::from_array(frame.x.0);
            let y=DVec3::from_array(frame.z.0).cross(x);
            let lift=|t|analytic_support_point(face,frames,uv.curve.point_at_parameter(t).ok_or("invalid harmonic UV")?);
            // The matched structural form guarantees a harmonic function at
            // every t, including outside the trim. Extract its coefficients.
            let p=lift(0.)?;let q=lift(std::f64::consts::PI)?;let r=lift(std::f64::consts::FRAC_PI_2)?;
            let c=(p+q)*0.5;let a=p-c;let d=r-c;
            let bound=(c-DVec3::from_array(center)).length()+(a-x*major).length()+(d-y*minor).length();
            if !bound.is_finite()||bound>tol{
                return Err(format!("edge {} face {} harmonic UV/3D residual bound {bound} exceeds {tol}",edge.id.0,face.id.0));
            }
            count+=1;
        }
    }
    Ok(count)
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
    let end_id=e.vertices.last().ok_or("missing end vertex")?;
    let end=b.vertices.iter().find(|v|v.id==*end_id).ok_or("missing end vertex")?;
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
    if c.rational&&c.weights.len()!=n{return Err("invalid rational curve weights".into());}
    let mut work:Vec<_>=(0..=p).map(|j|{
        let i=span-p+j;let w=if c.rational{c.weights[i]}else{1.};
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
fn uv_conic_coefficients(curve:&Curve2D)->Option<[f64;6]>{
    match curve{
        Curve2D::Circle{center,radius}=>Some([center.0[0],center.0[1],*radius,0.,0.,*radius]),
        Curve2D::Ellipse{center,major_radius,minor_radius}=>Some([center.0[0],center.0[1],*major_radius,0.,0.,*minor_radius]),
        _=>None,
    }
}
fn verify_native_uv_conic(expected:[f64;6],actual:&[f64])->R<()>{
    if actual.len()!=6||actual.iter().chain(expected.iter()).any(|x|!x.is_finite()){
        return Err("missing native analytic UV conic law".into());
    }
    // A uniform residual bound follows directly from harmonic coefficients.
    let bound=(0..3).map(|i|(actual[2*i]-expected[2*i]).hypot(actual[2*i+1]-expected[2*i+1])).sum::<f64>();
    if bound>1e-7{return Err(format!("native UV conic coefficient residual {bound}"));}
    Ok(())
}
fn verify_pcurve_basis(source:&EdgeOnFace,actual:&cadrum::PCurveData)->R<()>{
    if let Some(expected)=uv_conic_coefficients(&source.curve){
        if !same(actual.first,source.range.start,1e-8)||!same(actual.last,source.range.end,1e-8){
            return Err("native UV conic angular domain changed".into());
        }
        return verify_native_uv_conic(expected,&actual.conic_coefficients);
    }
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
            let expected=if c.rational{c.weights.clone()}else{vec![1.;n]};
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
    fn native_uv_conic_certificate_rejects_phase_reversal_and_locus_only(){
        let c=Curve2D::Ellipse{center:Point2([2.,3.]),major_radius:5.,minor_radius:2.};
        let expected=uv_conic_coefficients(&c).unwrap();
        assert!(verify_native_uv_conic(expected,&expected).is_ok());
        assert!(verify_native_uv_conic(expected,&[2.,3.,5.,0.,0.,-2.]).is_err());
        assert!(verify_native_uv_conic(expected,&[2.,3.,-5.,0.,0.,-2.]).is_err());
        assert!(verify_native_uv_conic(expected,&[]).is_err());
    }


    #[test]
    fn planar_rational_spline_certificate_checks_poles_without_sampling(){
        let id=TopologyId(1);let fid=TopologyId(2);
        let spline=BSplineCurve{degree:2,control_points:vec![Point3([1.,-1.,3.]),Point3([0.5,0.,3.]),Point3([1.,1.,3.])],
            knots:vec![0.,1.],multiplicities:vec![3,3],weights:vec![1.,0.8,1.],periodic:false,rational:true};
        let uv=BSplineCurve2D{degree:2,control_points:vec![Point2([1.,-1.]),Point2([0.5,0.]),Point2([1.,1.])],
            knots:vec![0.,1.],multiplicities:vec![3,3],weights:vec![1.,0.8,1.],periodic:false,rational:true};
        let edge=BRepEdge{id,vertices:vec![],curve:CurveGeometry::BSpline(spline),range:ParameterRange{start:0.,end:1.},
            orientation:Orientation::Forward,tolerance:1e-7,is_closed:false};
        let face=BRepFace{id:fid,wires:vec![],wire_roles:vec![],edge_curves:vec![EdgeOnFace{edge:id,curve:Curve2D::BSpline(uv),
            range:ParameterRange2D{start:0.,end:1.},orientation:Orientation::Forward}],uv_bounds:None,u_periodic:false,v_periodic:false,
            surface:SurfaceGeometry::Plane{origin:Point3([0.,0.,3.]),normal:Direction3([0.,0.,1.])},orientation:Orientation::Forward,
            tolerance:1e-7,material_index:None};
        let mut b=BRepTopology{vertices:vec![],edges:vec![edge],faces:vec![face],wires:vec![],loops:vec![],coedges:vec![],
            shells:vec![],solids:vec![],regions:vec![],bodies:vec![],compounds:vec![]};
        let mut frames=BRepParameterFrames::default();
        frames.surfaces.insert(fid,ParameterFrame3{x:Direction3([1.,0.,0.]),z:Direction3([0.,0.,1.])});
        assert_eq!(certify_planar_spline_supports(&b,&frames,1e-7).unwrap(),1);
        if let Curve2D::BSpline(c)=&mut b.faces[0].edge_curves[0].curve{c.control_points[1].0[0]+=0.01;}
        assert!(certify_planar_spline_supports(&b,&frames,1e-7).is_err());
    }
    #[test]
    fn harmonic_certificate_checks_independent_plane_and_cylinder_branches(){
        let eid=TopologyId(3);let pid=TopologyId(1);let cid=TopologyId(2);
        let range=ParameterRange2D{start:0.3,end:2.1};
        let plane=BRepFace{id:pid,wires:vec![],wire_roles:vec![],
            edge_curves:vec![EdgeOnFace{edge:eid,curve:Curve2D::Circle{center:Point2([0.,0.]),radius:2.},range,orientation:Orientation::Forward}],
            uv_bounds:None,u_periodic:false,v_periodic:false,
            surface:SurfaceGeometry::Plane{origin:Point3([0.,0.,5.]),normal:Direction3([0.,0.,1.])},
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let cylinder=BRepFace{id:cid,wires:vec![],wire_roles:vec![],
            edge_curves:vec![EdgeOnFace{edge:eid,curve:Curve2D::Line{origin:Point2([std::f64::consts::TAU,5.]),direction:Point2([1.,0.])},range,orientation:Orientation::Forward}],
            uv_bounds:None,u_periodic:true,v_periodic:false,
            surface:SurfaceGeometry::Cylinder{origin:Point3([0.,0.,0.]),axis:Direction3([0.,0.,1.]),radius:2.},
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let edge=BRepEdge{id:eid,vertices:vec![],
            curve:CurveGeometry::Circle{center:Point3([0.,0.,5.]),axis:Direction3([0.,0.,1.]),radius:2.,ref_dir:Some(Direction3([1.,0.,0.]))},
            range:ParameterRange{start:range.start,end:range.end},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false};
        let mut b=BRepTopology{vertices:vec![],edges:vec![edge],faces:vec![plane,cylinder],wires:vec![],loops:vec![],coedges:vec![],
            shells:vec![],solids:vec![],regions:vec![],bodies:vec![],compounds:vec![]};
        let mut frames=BRepParameterFrames::default();
        let frame=ParameterFrame3{x:Direction3([1.,0.,0.]),z:Direction3([0.,0.,1.])};
        frames.curves.insert(eid,frame);frames.surfaces.insert(pid,frame);frames.surfaces.insert(cid,frame);
        assert_eq!(certify_analytic_conic_supports(&b,&frames,1e-7).unwrap(),2);
        if let Curve2D::Line{origin,..}=&mut b.faces[1].edge_curves[0].curve{origin.0[0]+=0.002;}
        assert!(certify_analytic_conic_supports(&b,&frames,1e-7).is_err());
    }
    #[test]
    fn source_uv_lift_checks_both_cylindrical_seam_branches(){
        let face=BRepFace{
            id:TopologyId(1),wires:vec![],wire_roles:vec![],edge_curves:vec![],
            uv_bounds:None,u_periodic:true,v_periodic:false,
            surface:SurfaceGeometry::Cylinder{origin:Point3([0.,0.,0.]),axis:Direction3([0.,0.,1.]),radius:2.},
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None,
        };
        let mut frames=BRepParameterFrames::default();
        frames.surfaces.insert(face.id,ParameterFrame3{x:Direction3([1.,0.,0.]),z:Direction3([0.,0.,1.])});
        let expected=DVec3::new(2.,0.,5.);
        let a=analytic_support_point(&face,&frames,Point2([0.,5.])).unwrap();
        let b=analytic_support_point(&face,&frames,Point2([std::f64::consts::TAU,5.])).unwrap();
        let wrong=analytic_support_point(&face,&frames,Point2([0.5,5.])).unwrap();
        assert!(near(a,expected,1e-7)&&near(b,expected,1e-7));
        assert!(!near(wrong,expected,1e-7));
        assert!(analytic_support_point(&face,&BRepParameterFrames::default(),Point2([0.,5.])).is_err());

        let mut face=face;
        let edge_id=TopologyId(3);
        for u in [0.,std::f64::consts::TAU] {
            face.edge_curves.push(EdgeOnFace{edge:edge_id,
                curve:Curve2D::Line{origin:Point2([u,0.]),direction:Point2([0.,1.])},
                range:ParameterRange2D{start:0.,end:5.},orientation:Orientation::Forward});
        }
        let mut topology=BRepTopology{
            vertices:vec![
                BRepVertex{id:TopologyId(4),point:Point3([2.,0.,0.]),tolerance:1e-7},
                BRepVertex{id:TopologyId(5),point:Point3([2.,0.,5.]),tolerance:1e-7}],
            edges:vec![BRepEdge{id:edge_id,vertices:vec![TopologyId(4),TopologyId(5)],
                curve:CurveGeometry::Line{origin:Point3([2.,0.,0.]),direction:Direction3([0.,0.,1.])},
                range:ParameterRange{start:0.,end:5.},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false}],
            faces:vec![face],wires:vec![],loops:vec![],coedges:vec![],shells:vec![],
            solids:vec![],regions:vec![],bodies:vec![],compounds:vec![],
        };
        assert_eq!(verify_source_uv_geometry(&topology,&frames,1e-7).unwrap(),(2,0));
        if let Curve2D::Line{origin,..}=&mut topology.faces[0].edge_curves[1].curve {
            origin.0[0]+=0.1;
        }
        let error=verify_source_uv_geometry(&topology,&frames,1e-7).unwrap_err();
        assert!(error.contains("UV branch 1"));
    }

    fn bilinear_support()->BSplineSurface{
        BSplineSurface{u_degree:1,v_degree:1,
            control_points:vec![vec![Point3([0.,0.,0.]),Point3([0.,1.,0.])],
                vec![Point3([1.,0.,0.]),Point3([1.,1.,2.])]],
            u_knots:vec![0.,1.],u_multiplicities:vec![2,2],
            v_knots:vec![0.,1.],v_multiplicities:vec![2,2],
            u_periodic:false,v_periodic:false,weights:vec![],rational:false}
    }

    #[test]
    fn tensor_support_preserves_weights_and_active_domain(){
        let mut s=bilinear_support();
        assert!(near(nurbs_support_point(&s,Point2([0.5,0.5])).unwrap(),DVec3::new(0.5,0.5,0.5),1e-12));
        assert!(near(nurbs_support_point(&s,Point2([1.,1.])).unwrap(),DVec3::new(1.,1.,2.),1e-12));
        s.rational=true;s.weights=vec![vec![1.,1.],vec![1.,2.]];
        assert!(near(nurbs_support_point(&s,Point2([0.5,0.5])).unwrap(),DVec3::new(0.6,0.6,0.8),1e-12));
        assert!(nurbs_support_point(&s,Point2([-0.01,0.5])).is_err());
        assert!(nurbs_support_point(&s,Point2([0.5,1.01])).is_err());
    }

    #[test]
    fn periodic_support_uses_declared_expansion_across_seam(){
        let mut s=bilinear_support();
        s.u_periodic=true;s.u_knots=vec![0.,1.,2.];s.u_multiplicities=vec![1;3];
        let face=BRepFace{id:TopologyId(20),wires:vec![],wire_roles:vec![],edge_curves:vec![],
            uv_bounds:Some(UVBounds{u:ParameterRange2D{start:-0.5,end:2.5},v:ParameterRange2D{start:0.,end:1.}}),
            u_periodic:true,v_periodic:false,surface:SurfaceGeometry::BSpline(s.clone()),
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let mut frames=BRepParameterFrames::default();
        assert!(step_brep::expanded_surface(&face,&frames,&s).is_err());
        frames.occt_compact_periodic_u.insert(face.id);
        let expanded=step_brep::expanded_surface(&face,&frames,&s).unwrap().unwrap();
        for u in [-0.5,0.,0.5]{
            let a=nurbs_support_point(&expanded,Point2([u,0.25])).unwrap();
            let b=nurbs_support_point(&expanded,Point2([u+2.,0.25])).unwrap();
            assert!(near(a,b,1e-12));
        }
    }

    #[test]
    fn independent_nurbs_supports_reject_only_the_bad_branch(){
        let first=bilinear_support();
        let mut second=first.clone();
        // Swap U/V control axes: the same 3D edge uses distinct UV curves.
        second.control_points[0][1]=first.control_points[1][0];
        second.control_points[1][0]=first.control_points[0][1];
        let edge_id=TopologyId(3);
        let make_face=|id,surface,direction|BRepFace{
            id:TopologyId(id),wires:vec![],wire_roles:vec![],
            edge_curves:vec![EdgeOnFace{edge:edge_id,curve:Curve2D::Line{origin:Point2([0.,0.]),direction:Point2(direction)},
                range:ParameterRange2D{start:0.,end:1.},orientation:Orientation::Forward}],
            uv_bounds:None,u_periodic:false,v_periodic:false,surface:SurfaceGeometry::BSpline(surface),
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let mut b=BRepTopology{
            vertices:vec![BRepVertex{id:TopologyId(4),point:Point3([0.,0.,0.]),tolerance:1e-7},
                BRepVertex{id:TopologyId(5),point:Point3([1.,0.,0.]),tolerance:1e-7}],
            edges:vec![BRepEdge{id:edge_id,vertices:vec![TopologyId(4),TopologyId(5)],
                curve:CurveGeometry::Line{origin:Point3([0.,0.,0.]),direction:Direction3([1.,0.,0.])},
                range:ParameterRange{start:0.,end:1.},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false}],
            faces:vec![make_face(1,first,[1.,0.]),make_face(2,second,[0.,1.])],
            wires:vec![],loops:vec![],coedges:vec![],shells:vec![],solids:vec![],regions:vec![],bodies:vec![],compounds:vec![]};
        let frames=BRepParameterFrames::default();
        assert_eq!(verify_source_uv_geometry(&b,&frames,1e-7).unwrap(),(0,2));
        assert_eq!(certify_affine_support_curves(&b,&frames,1e-7).unwrap(),2);
        b.faces[1].edge_curves[0].curve=Curve2D::Line{origin:Point2([0.,0.]),direction:Point2([1.,0.])};
        assert_eq!(certify_affine_support_curves(&b,&frames,1e-7).unwrap(),1);
        assert!(verify_source_uv_geometry(&b,&frames,1e-7).unwrap_err().contains("face 2 edge 3 UV branch 0"));
    }

    #[test]
    fn rational_iso_curve_matches_full_common_basis_with_reversed_uv(){
        let mut s=bilinear_support();
        s.rational=true;s.weights=vec![vec![1.,1.],vec![2.,2.]];
        let uv=EdgeOnFace{edge:TopologyId(3),
            curve:Curve2D::Line{origin:Point2([1.,0.]),direction:Point2([-1.,0.])},
            range:ParameterRange2D{start:0.,end:1.},orientation:Orientation::Forward};
        let iso=affine_iso_basis(&s,&uv).unwrap().unwrap();
        let mut edge=BRepEdge{id:TopologyId(3),vertices:vec![],
            curve:CurveGeometry::BSpline(BSplineCurve{degree:1,control_points:vec![Point3([1.,0.,0.]),Point3([0.,0.,0.])],
                knots:vec![0.,1.],multiplicities:vec![2,2],weights:vec![4.,2.],periodic:false,rational:true}),
            range:ParameterRange{start:0.,end:1.},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false};
        assert!(certify_iso_basis(&iso,&edge,1e-7).unwrap());
        if let CurveGeometry::BSpline(c)=&mut edge.curve{c.control_points[1].0[1]=0.1;}
        assert!(!certify_iso_basis(&iso,&edge,1e-7).unwrap());
    }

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

#[cfg(test)]
mod periodic_uv_affine_regressions {
    use super::*;
    #[test]
    fn reversed_periodic_rational_uv_trim_crosses_seam() {
        let source=BSplineCurve2D{degree:2,
            control_points:vec![Point2([0.,0.]),Point2([1.,0.]),Point2([1.,1.]),Point2([0.,1.])],
            knots:vec![0.1,0.2,0.3,0.4,0.7],multiplicities:vec![1;5],
            weights:vec![1.,2.,3.,4.],periodic:true,rational:true};
        let range=ParameterRange2D{start:0.45,end:0.95};
        let expanded=source.expand_occt_compact(range).unwrap();
        let edge=BRepEdge{id:TopologyId(1),vertices:vec![],
            curve:CurveGeometry::Line{origin:Point3([0.,0.,0.]),direction:Direction3([1.,0.,0.])},
            range:ParameterRange{start:2.3,end:6.7},orientation:Orientation::Forward,tolerance:0.,is_closed:false};
        let mut p=EdgeOnFace{edge:edge.id,curve:Curve2D::BSpline(expanded.clone()),range,orientation:Orientation::Reversed};
        reparameterize_pcurve(&mut p,&edge).unwrap();
        assert_eq!(p.orientation,edge.orientation);
        for i in 0..=32 {
            let f=i as f64/32.;
            let t=if i==32{edge.range.end}else{edge.range.start+f*(edge.range.end-edge.range.start)};
            let u=if i==32{range.start}else{range.end-f*(range.end-range.start)};
            let actual=p.curve.point_at_parameter(t).unwrap();
            let expected=expanded.point_at_parameter(u).unwrap();
            assert!(same(actual.0[0],expected.0[0],1e-10)&&same(actual.0[1],expected.0[1],1e-10));
        }
    }
}
