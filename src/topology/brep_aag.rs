//! Geometry-definition-local attributed adjacency graph.
//! Architecture reference: https://analysissitus.org/features/features_aag.html
//! One undirected arc per distinct face pair; all source edges retain identity.
//! No tessellation, world-coordinate copies, or external graph dependencies.
use std::collections::{BTreeMap,BTreeSet,HashMap};
use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepVertex,BRepWire,TopologyId,SurfaceGeometry,CurveGeometry,WireRole};
use crate::topology::EdgeAdjacencyKind;

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum DihedralSource { Unclassified, Occt, Legacy }
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum EdgeTopology { Unreferenced, Boundary, Seam, Manifold, NonManifold, Ambiguous }
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum SurfaceKind { Plane,Cylinder,Cone,Sphere,Torus,BSpline,Other }
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum CurveKind { Line,Circle,Ellipse,BSpline,Other }

/// Analytic carrier only. Normal is a geometric direction, not a material-side
/// claim. Dimensions remain in the native definition's units.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum AnalyticSurface {
    Plane{origin:[f64;3],normal:[f64;3]},
    Cylinder{origin:[f64;3],axis:[f64;3],radius:f64},
    Cone{origin:[f64;3],axis:[f64;3],semi_angle:f64},
    Sphere{center:[f64;3],radius:f64},
    Torus{center:[f64;3],axis:[f64;3],major_radius:f64,minor_radius:f64},
}
fn finite(v:[f64;3])->bool{v.iter().all(|x|x.is_finite())}
fn unit(v:[f64;3])->Option<[f64;3]>{
    let n=v[0].hypot(v[1]).hypot(v[2]);
    (n.is_finite()&&n>1.0e-14).then(||v.map(|x|x/n))
}
fn positive(x:f64)->bool{x.is_finite()&&x>0.0}
fn surface_attributes(s:&SurfaceGeometry)->(SurfaceKind,Option<AnalyticSurface>){
    match s{
        SurfaceGeometry::Plane{origin,normal}=>(SurfaceKind::Plane,unit(normal.0).filter(|_|finite(origin.0))
            .map(|normal|AnalyticSurface::Plane{origin:origin.0,normal})),
        SurfaceGeometry::Cylinder{origin,axis,radius}=>(SurfaceKind::Cylinder,unit(axis.0)
            .filter(|_|finite(origin.0)&&positive(*radius))
            .map(|axis|AnalyticSurface::Cylinder{origin:origin.0,axis,radius:*radius})),
        SurfaceGeometry::Cone{origin,axis,semi_angle}=>(SurfaceKind::Cone,unit(axis.0)
            .filter(|_|finite(origin.0)&&semi_angle.is_finite()&&semi_angle.abs()>1.0e-8&&semi_angle.abs()<std::f64::consts::FRAC_PI_2)
            .map(|axis|AnalyticSurface::Cone{origin:origin.0,axis,semi_angle:*semi_angle})),
        SurfaceGeometry::Sphere{center,radius}=>(SurfaceKind::Sphere,(finite(center.0)&&positive(*radius))
            .then_some(AnalyticSurface::Sphere{center:center.0,radius:*radius})),
        SurfaceGeometry::Torus{center,axis,major_radius,minor_radius}=>(SurfaceKind::Torus,unit(axis.0)
            .filter(|_|finite(center.0)&&positive(*minor_radius)&&major_radius.is_finite()&&*major_radius>*minor_radius)
            .map(|axis|AnalyticSurface::Torus{center:center.0,axis,major_radius:*major_radius,minor_radius:*minor_radius})),
        SurfaceGeometry::BSpline(_)=>(SurfaceKind::BSpline,None),
        SurfaceGeometry::Other{..}=>(SurfaceKind::Other,None),
    }
}
fn curve_attributes(e:&BRepEdge)->(CurveKind,bool,bool){
    let range_valid=e.range.start.is_finite()&&e.range.end.is_finite()&&e.range.end>=e.range.start;
    // A single topological vertex is not sufficient evidence: closed circles
    // can also have one seam vertex. Only a collapsed parameter interval is
    // classified here; geometric point-collapse needs an actual curve evaluator.
    let degenerate=range_valid&&(e.range.end-e.range.start)<=f64::EPSILON*e.range.start.abs().max(e.range.end.abs()).max(1.0);
    let carrier_valid=match &e.curve{
        CurveGeometry::Line{origin,direction}=>finite(origin.0)&&unit(direction.0).is_some(),
        CurveGeometry::Circle{center,axis,radius, ..}=>finite(center.0)&&unit(axis.0).is_some()&&positive(*radius),
        CurveGeometry::Ellipse{center,axis,major_radius,minor_radius}=>
            finite(center.0)&&unit(axis.0).is_some()&&positive(*minor_radius)&&major_radius.is_finite()&&*major_radius>=*minor_radius,
        CurveGeometry::BSpline(curve)=>curve.parameter_domain().is_some_and(|domain|
            e.range.start>=domain.start&&e.range.end<=domain.end),
        CurveGeometry::Other{..}=>false,
    };
    let kind=match &e.curve{CurveGeometry::Line{..}=>CurveKind::Line,CurveGeometry::Circle{..}=>CurveKind::Circle,
        CurveGeometry::Ellipse{..}=>CurveKind::Ellipse,CurveGeometry::BSpline(_)=>CurveKind::BSpline,CurveGeometry::Other{..}=>CurveKind::Other};
    (kind,carrier_valid&&range_valid&&!degenerate&&e.tolerance.is_finite()&&e.tolerance>=0.0,degenerate)
}
#[derive(Clone,Copy,Debug,Default,PartialEq,Eq)]
pub struct TrimAttribute{
    pub outer:usize,pub inner:usize,pub unknown:usize,pub open:usize,
}
impl TrimAttribute{
    fn add(&mut self,role:WireRole,closed:bool){
        match role{WireRole::Outer=>self.outer+=1,WireRole::Inner=>self.inner+=1,WireRole::Unknown=>self.unknown+=1}
        if !closed{self.open+=1;}
    }
    pub fn has_one_closed_outer(&self)->bool{self.outer==1&&self.unknown==0&&self.open==0}
}
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct BSplineSurfaceAttribute {
    pub u_degree:u8,pub v_degree:u8,
    pub u_poles:usize,pub v_poles:usize,
    pub u_domain:(f64,f64),pub v_domain:(f64,f64),
    pub u_periodic:bool,pub v_periodic:bool,pub rational:bool,
}
#[derive(Clone,Debug)]
pub struct FaceAttribute {
    pub tolerance:f64,
    pub spline:Option<BSplineSurfaceAttribute>,
    pub periodic:[bool;2],
    pub surface:SurfaceKind,
    pub analytic:Option<AnalyticSurface>,
    pub trim:TrimAttribute,
    pub closed_solid:bool,
    pub shells:Vec<TopologyId>,
    /// Material volume IDs: legacy Solid, or native Region if no Solid arena.
    pub solids:Vec<TopologyId>,
}
#[derive(Clone,Debug)]
pub struct EdgeAttribute {
    pub faces:Vec<TopologyId>,
    pub degenerate:bool,
    pub topology:EdgeTopology,
    pub uses:BTreeMap<TopologyId,usize>,
    #[allow(dead_code)] // Retained edge evidence for downstream consumers.
    pub tolerance:f64,
    pub closed:bool,
    pub curve:CurveKind,
    pub analytic_valid:bool,
}
#[derive(Clone,Debug)]
pub struct BrepAag {
    face_indices:HashMap<TopologyId,usize>,
    edge_indices:HashMap<TopologyId,usize>,
    vertex_indices:HashMap<TopologyId,usize>,
    wire_indices:HashMap<TopologyId,usize>,
    nodes:BTreeMap<TopologyId,FaceAttribute>,
    edges:BTreeMap<TopologyId,EdgeAttribute>,
    face_edges:BTreeMap<TopologyId,Vec<TopologyId>>,
    neighbours:BTreeMap<TopologyId,BTreeMap<TopologyId,Vec<TopologyId>>>,
    pairs:BTreeMap<(TopologyId,TopologyId),Vec<TopologyId>>,
    components:BTreeMap<TopologyId,usize>,
    dihedrals:BTreeMap<TopologyId,EdgeAdjacencyKind>,
    source:DihedralSource,
}
impl BrepAag {
    /// Builds the strict AAG for the complete source B-Rep.
    /// Invalid source topology is never repaired or silently downgraded.
    pub fn build(brep:&BRepTopology)->Result<Self,String>{
        if brep.faces.is_empty() || brep.edges.is_empty(){
            return Err("B-Rep has no usable Face/Edge topology".into());
        }
        if let Err(errors)=brep.validate_incidence(){
            let mut counts=BTreeMap::<String,usize>::new();
            let examples=errors.iter().map(|e|format!("{e:?}")).collect::<BTreeSet<_>>();
            for error in &errors{
                let name=format!("{error:?}");
                let kind=name.split('(').next().unwrap_or("Unknown");
                *counts.entry(kind.to_owned()).or_default()+=1;
            }
            let categories=counts.iter().map(|(kind,count)|format!("{kind}={count}"))
                .collect::<Vec<_>>().join("，");
            // Preserve strict rejection, but expose enough source topology to diagnose
            // importer defects without requiring the original CAD file to be uploaded.
            let mut loop_ids=BTreeSet::new();
            for error in &errors {
                if let cad_ir::topology::TopologyError::InvalidLoop(id)=error {
                    loop_ids.insert(id);
                }
            }
            let mut ownership=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
            for boundary_loop in &brep.loops {
                for coedge in &boundary_loop.coedges {
                    ownership.entry(*coedge).or_default().push(boundary_loop.id);
                }
            }
            let loop_details=brep.loops.iter().filter(|item|loop_ids.contains(&item.id))
                .take(16).map(|item|{
                    let face=brep.faces.iter().find(|face|face.id==item.face);
                    let uses=item.coedges.iter().map(|id|{
                        let coedge=brep.coedges.iter().find(|entry|entry.id==*id);
                        match coedge {
                            Some(use_)=>{
                                let pcurve_refs=face.map(|face|{
                                    use_.pcurve_indices.iter().map(|index|{
                                        match face.edge_curves.get(*index as usize) {
                                            Some(curve)=>format!("{}->Edge{}(ok)",index,curve.edge.0),
                                            None=>format!("{}->MISSING",index),
                                        }
                                    }).collect::<Vec<_>>().join(",")
                                }).unwrap_or_else(||"NO_FACE".into());
                                let owners=ownership.get(id).map(|v|format!("{:?}",v)).unwrap_or_default();
                                format!("CoEdge{}:Edge{},dir={:?},pcurves=[{}],owners={}",
                                    id.0,use_.edge.0,use_.orientation,pcurve_refs,owners)
                            }
                            None=>format!("CoEdge{}:MISSING",id.0)
                        }
                    }).collect::<Vec<_>>().join(" | ");
                    format!("Loop{}:Face{},face_exists={},role={:?},closed={},coedges=[{}],face_wires={:?},face_wire_roles={:?},face_edge_curves={}",
                        item.id.0,item.face.0,face.is_some(),item.role,item.is_closed,uses,
                        face.map(|f|f.wires.clone()),face.map(|f|f.wire_roles.clone()),
                        face.map(|f|f.edge_curves.len()).unwrap_or(0))
                }).collect::<Vec<_>>().join("；");
            return Err(format!("CAD-IR B-Rep 结构校验失败：{} 项；类型：{}；实体示例：{}；Loop取证：{}",
                errors.len(),categories,examples.iter().take(12).cloned().collect::<Vec<_>>().join("；"),
                if loop_details.is_empty(){"无 InvalidLoop 明细".into()}else{loop_details}));
        }
        Self::index(brep)
    }
    /// Builds a partial AAG by isolating faces implicated by strict validation
    /// errors. The source B-Rep is never mutated. Face/Edge IDs and original
    /// face indices are retained so downstream geometric analysis can trace
    /// every result to the source document. Machining recognition must remain
    /// disabled whenever this report contains exclusions.
    pub fn build_isolated_components(
        brep:&BRepTopology,
    )->Result<(Self,Vec<String>),String>{
        if brep.faces.is_empty()||brep.edges.is_empty(){
            return Err("B-Rep has no usable Face/Edge topology".into());
        }
        let errors=brep.validate_incidence().err().unwrap_or_default();
        if errors.is_empty(){return Self::build(brep).map(|graph|(graph,Vec::new()));}

        let mut excluded=BTreeSet::<TopologyId>::new();
        let mut diagnostics=Vec::new();
        let mut global_blocker=false;
        let edge_faces:BTreeMap<_,BTreeSet<_>>=brep.edge_face_uses().into_iter()
            .fold(BTreeMap::new(),|mut map,use_|{map.entry(use_.edge).or_insert_with(BTreeSet::new).insert(use_.face);map});
        let faces_for_edge=|edge:TopologyId|edge_faces.get(&edge).cloned().unwrap_or_default();
        for error in &errors{
            let mut affected=BTreeSet::new();
            match error{
                cad_ir::topology::TopologyError::InvalidLoop(id)
                |cad_ir::topology::TopologyError::DiscontinuousLoop(id)=>{
                    if let Some(item)=brep.loops.iter().find(|item|item.id==*id){affected.insert(item.face);}
                }
                cad_ir::topology::TopologyError::InvalidCoedge(id)=>{
                    for item in &brep.loops{
                        if item.coedges.contains(&id){affected.insert(item.face);}
                    }
                }
                cad_ir::topology::TopologyError::InvalidWire(id)=>{
                    for face in &brep.faces{if face.wires.contains(&id){affected.insert(face.id);}}
                }
                cad_ir::topology::TopologyError::InvalidEdge(id)=>{
                    affected.extend(faces_for_edge(*id));
                }
                cad_ir::topology::TopologyError::InvalidVertex(id)=>{
                    for edge in &brep.edges{if edge.vertices.contains(&id){affected.extend(faces_for_edge(edge.id));}}
                }
                cad_ir::topology::TopologyError::InvalidFace(id)=>{affected.insert(*id);}
                cad_ir::topology::TopologyError::InvalidShell(id)=>{
                    match shell_local_fault_faces(brep,*id) {
                        Some((faces,detail)) => {
                            affected.extend(faces);
                            diagnostics.push(format!("InvalidShell {}：仅隔离局部违规 Face；{}",id.0,detail));
                        }
                        None => {
                            global_blocker=true;
                            diagnostics.push(format!("InvalidShell {}：缺少可定位的边界证据，禁止猜测性隔离",id.0));
                        }
                    }
                }
                cad_ir::topology::TopologyError::InvalidSolid(id)=>{
                    if let Some(solid)=brep.solids.iter().find(|item|item.id==*id){
                        for shell_id in &solid.shells{if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}}
                    }
                }
                cad_ir::topology::TopologyError::InvalidRegion(id)=>{
                    if let Some(region)=brep.regions.iter().find(|item|item.id==*id){
                        for shell_id in std::iter::once(&region.outer_shell).chain(region.void_shells.iter()){
                            if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}
                        }
                    }
                }
                cad_ir::topology::TopologyError::InvalidBody(id)=>{
                    if let Some(body)=brep.bodies.iter().find(|item|item.id==*id){
                        for region_id in &body.regions{if let Some(region)=brep.regions.iter().find(|r|r.id==*region_id){
                            for shell_id in std::iter::once(&region.outer_shell).chain(region.void_shells.iter()){
                                if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}
                            }
                        }}
                        for shell_id in &body.shells{if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}}
                    }
                }
                cad_ir::topology::TopologyError::InvalidCompound(id)=>{
                    if let Some(compound)=brep.compounds.iter().find(|item|item.id==*id){
                        affected.extend(compound.faces.iter().copied());
                        for shell_id in &compound.shells{if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}}
                        for solid_id in &compound.solids{if let Some(solid)=brep.solids.iter().find(|s|s.id==*solid_id){
                            for shell_id in &solid.shells{if let Some(shell)=brep.shells.iter().find(|s|s.id==*shell_id){affected.extend(shell.faces.iter().copied());}}
                        }}
                    }
                }
                cad_ir::topology::TopologyError::DuplicateId(_)
                |cad_ir::topology::TopologyError::InvalidParametricTolerance=>{global_blocker=true;}
            }
            affected.retain(|id|brep.faces.iter().any(|face|face.id==*id));
            // Unowned/orphan topology records are retained in the diagnostic
            // report but do not poison unrelated face components. Duplicate IDs
            // and invalid global tolerances remain hard blockers above.
            excluded.extend(affected);
        }
        if global_blocker{
            return Err(format!("B-Rep contains non-local topology errors that cannot be safely isolated; strict errors: {}; isolation evidence: {}",
                errors.len(),diagnostics.join("；")));
        }
        let valid_faces:BTreeSet<_>=brep.faces.iter().map(|face|face.id)
            .filter(|id|!excluded.contains(id)).collect();
        if valid_faces.is_empty(){
            return Err(format!("all {} faces are implicated by {} strict topology errors; localized evidence: {}",
                brep.faces.len(),errors.len(),diagnostics.join("；")));
        }

        let mut partial=brep.clone();
        partial.faces.retain(|face|valid_faces.contains(&face.id));
        partial.loops.retain(|item|valid_faces.contains(&item.face));
        let retained_coedges:BTreeSet<_>=partial.loops.iter().flat_map(|item|item.coedges.iter().copied()).collect();
        partial.coedges.retain(|item|retained_coedges.contains(&item.id));
        for shell in &mut partial.shells{
            let original=shell.faces.len();
            shell.faces.retain(|id|valid_faces.contains(id));
            if shell.faces.len()!=original{shell.is_closed=false;}
        }
        partial.shells.retain(|shell|!shell.faces.is_empty());
        // Volume ownership cannot be asserted after cutting away a defective
        // face. Preserve source shell identity, but do not claim a valid solid.
        partial.solids.clear();
        partial.regions.clear();
        partial.bodies.clear();
        partial.compounds.clear();

        let mut graph=Self::index(&partial)?;
        graph.face_indices=brep.faces.iter().enumerate()
            .filter_map(|(index,face)|valid_faces.contains(&face.id).then_some((face.id,index)))
            .collect();
        // Connected components are computed from all shared-edge incidences,
        // not only reliable manifold arcs. A bad/non-manifold edge still joins
        // its incident faces for fault-isolation accounting.
        let mut connectivity:BTreeMap<TopologyId,BTreeSet<TopologyId>>=
            valid_faces.iter().map(|id|(*id,BTreeSet::new())).collect();
        for edge in graph.edges.values(){
            let faces:Vec<_>=edge.faces.iter().copied().filter(|id|valid_faces.contains(id)).collect();
            for &a in &faces{for &b in &faces{if a!=b{connectivity.get_mut(&a).unwrap().insert(b);}}}
        }
        graph.components.clear();
        let mut component=0usize;
        for &start in &valid_faces{
            if graph.components.contains_key(&start){continue;}
            let mut stack=vec![start];
            while let Some(id)=stack.pop(){
                if graph.components.contains_key(&id){continue;}
                graph.components.insert(id,component);
                stack.extend(connectivity.get(&id).into_iter().flatten().copied());
            }
            component+=1;
        }
        let shell_count=partial_shell_count(brep,&valid_faces);
        let invalid_ratio=excluded.len() as f64/brep.faces.len().max(1) as f64;
        diagnostics.push(format!(
            "Strict topology validation found {} errors; isolated {} invalid Face(s), retained {} valid Face(s) across {} retained Shell(s) and {} face-connected component(s); invalid-face coverage {:.2}%.",
            errors.len(),excluded.len(),valid_faces.len(),shell_count,component,invalid_ratio*100.0
        ));
        for error in &errors{diagnostics.push(format!("strict topology error: {error:?}"));}
        Ok((graph,diagnostics))
    }

    // Kept separate for legacy unit fixtures and callers that already validated.
    pub(crate) fn index(brep:&BRepTopology)->Result<Self,String>{
        let face_indices:HashMap<_,_>=brep.faces.iter().enumerate().map(|(i,f)|(f.id,i)).collect();
        let edge_indices:HashMap<_,_>=brep.edges.iter().enumerate().map(|(i,e)|(e.id,i)).collect();
        let vertex_indices:HashMap<_,_>=brep.vertices.iter().enumerate().map(|(i,v)|(v.id,i)).collect();
        let wire_indices:HashMap<_,_>=brep.wires.iter().enumerate().map(|(i,w)|(w.id,i)).collect();
        if face_indices.len()!=brep.faces.len()||edge_indices.len()!=brep.edges.len()||
            vertex_indices.len()!=brep.vertices.len()||wire_indices.len()!=brep.wires.len(){
            return Err("Duplicate source topology ID".into());
        }
        let mut nodes:BTreeMap<_,_>=brep.faces.iter().map(|f|{
            let (surface,analytic)=surface_attributes(&f.surface);
            let spline=if let SurfaceGeometry::BSpline(s)=&f.surface { s.parameter_domains().map(|(u,v)|BSplineSurfaceAttribute{
                u_degree:s.u_degree,v_degree:s.v_degree,u_poles:s.control_points.len(),
                v_poles:s.control_points.first().map_or(0,Vec::len),u_domain:(u.start,u.end),v_domain:(v.start,v.end),
                u_periodic:s.u_periodic,v_periodic:s.v_periodic,rational:s.rational}) } else {None};
            (f.id,FaceAttribute{tolerance:f.tolerance,spline,periodic:[f.u_periodic,f.v_periodic],surface,analytic,
                trim:TrimAttribute::default(),closed_solid:false,shells:Vec::new(),solids:Vec::new()})
        }).collect();
        let mut shell_solids=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
        let closed_shells:BTreeSet<_>=brep.shells.iter().filter(|s|s.is_closed).map(|s|s.id).collect();
        let mut closed_solids=BTreeSet::new();
        for solid in &brep.solids{
            for &shell in &solid.shells{shell_solids.entry(shell).or_default().push(solid.id);}
            if !solid.shells.is_empty()&&solid.shells.iter().all(|id|closed_shells.contains(id)){
                closed_solids.insert(solid.id);
            }
        }
        // Parasolid/ASM models represent each material volume with a Region
        // owned by a Body. Keep the region identity distinct from its void
        // shells and from any sheet body. Do not fabricate a Solid ID.
        if brep.solids.is_empty(){
            for region in &brep.regions{
                let owners=brep.bodies.iter().filter(|body|body.regions.contains(&region.id)).count();
                if owners!=1{continue;}
                let shells:Vec<_>=std::iter::once(region.outer_shell)
                    .chain(region.void_shells.iter().copied()).collect();
                for &shell in &shells{shell_solids.entry(shell).or_default().push(region.id);}
                if shells.iter().all(|id|closed_shells.contains(id)){
                    closed_solids.insert(region.id);
                }
            }
        }
        for shell in &brep.shells{
            for face in &shell.faces{
                let node=nodes.get_mut(face).ok_or("Shell face missing")?;
                node.shells.push(shell.id);
                if let Some(solids)=shell_solids.get(&shell.id){node.solids.extend(solids.iter().copied());}
            }
        }
        for node in nodes.values_mut(){
            node.shells.sort_unstable();node.shells.dedup();node.solids.sort_unstable();node.solids.dedup();
            // A valid solid may contain multiple closed shells (outer boundary
            // plus one or more void shells). Every shell owning this face must
            // belong to the same closed solid; requiring exactly one shell
            // incorrectly downgraded all faces of solids with cavities.
            node.closed_solid=!node.shells.is_empty()&&node.solids.len()==1
                &&node.shells.iter().all(|shell|closed_shells.contains(shell))
                &&closed_solids.contains(&node.solids[0]);
        }
        let coedges:HashMap<_,_>=brep.coedges.iter().map(|e|(e.id,e)).collect();
        let mut loops=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
        // Explicit coedge senses already describe face-relative traversal
        // (CAD-IR shell_orientation_report); do not apply face sense again.
        let mut explicit_senses=BTreeMap::<TopologyId,Vec<cad_ir::topology::Orientation>>::new();
        for boundary in &brep.loops{
            if !nodes.contains_key(&boundary.face){return Err("Loop face missing".into());}
            nodes.get_mut(&boundary.face).ok_or("Loop face missing")?.trim.add(boundary.role,boundary.is_closed);
            let ids=loops.entry(boundary.face).or_default();
            for coedge_id in &boundary.coedges{
                let coedge=coedges.get(coedge_id).ok_or("Loop coedge missing")?;
                ids.push(coedge.edge);
                explicit_senses.entry(coedge.edge).or_default().push(coedge.orientation);
            }
        }
        let mut edges:BTreeMap<_,_>=brep.edges.iter().map(|e|{
            let (curve,analytic_valid,degenerate)=curve_attributes(e);
            (e.id,EdgeAttribute{faces:Vec::new(),degenerate,topology:EdgeTopology::Unreferenced,uses:BTreeMap::new(),
                tolerance:e.tolerance,closed:e.is_closed,curve,analytic_valid})
        }).collect();
        // Match CAD-IR incidence's union of wires, loops and p-curves, but
        // count actual uses only from the most authoritative representation.
        // Indexed traversal avoids repeated linear searches of wires/coedges.
        let mut ambiguous=BTreeSet::new();
        for face in &brep.faces{
            let mut wire_uses=Vec::new();
            for (index,wire_id) in face.wires.iter().enumerate(){
                let wire=brep.wires.get(*wire_indices.get(wire_id).ok_or("Missing face wire")?).ok_or("Wire index invalid")?;
                if !loops.contains_key(&face.id){
                    let role=face.wire_roles.get(index).copied().unwrap_or(WireRole::Unknown);
                    nodes.get_mut(&face.id).ok_or("Wire face missing")?.trim.add(role,wire.is_closed);
                }
                if wire.edge_uses.is_empty(){wire_uses.extend(wire.edges.iter().copied());}
                else{wire_uses.extend(wire.edge_uses.iter().map(|e|e.edge));}
            }
            let pcurves:Vec<_>=face.edge_curves.iter().map(|e|e.edge).collect();
            let loop_uses=loops.get(&face.id).map_or(&[][..],Vec::as_slice);
            let primary=if loops.contains_key(&face.id){loop_uses}
                else if !face.wires.is_empty(){wire_uses.as_slice()}else{pcurves.as_slice()};
            let distinct:BTreeSet<_>=wire_uses.iter().chain(loop_uses).chain(pcurves.iter()).copied().collect();
            let mut counts=BTreeMap::<TopologyId,usize>::new();
            for &edge in primary{*counts.entry(edge).or_default()+=1;}
            for edge in distinct{
                let attr=edges.get_mut(&edge).ok_or("Face references missing edge")?;
                attr.faces.push(face.id);
                if let Some(&count)=counts.get(&edge){attr.uses.insert(face.id,count);}
                else{ambiguous.insert(edge);}
            }
            // If explicit loop and legacy wire disagree, neither is sufficient
            // to certify the affected connections for machining recognition.
            if loops.contains_key(&face.id)&&!face.wires.is_empty(){
                // Compare incidence multiplicity, not only edge membership.
                // A seam or repeated edge use can leave both representations
                // with the same set while disagreeing on the actual boundary.
                let explicit=incidence_multiplicity(loop_uses);
                let legacy=incidence_multiplicity(&wire_uses);
                for edge in explicit.keys().chain(legacy.keys()).copied().collect::<BTreeSet<_>>() {
                    if explicit.get(&edge)!=legacy.get(&edge) {
                        ambiguous.insert(edge);
                    }
                }
            }
        }
        let mut face_edges:BTreeMap<_,Vec<_>>=brep.faces.iter().map(|f|(f.id,Vec::new())).collect();
        let mut neighbours:BTreeMap<_,BTreeMap<_,Vec<_>>>=brep.faces.iter().map(|f|(f.id,BTreeMap::new())).collect();
        let mut pairs=BTreeMap::<(TopologyId,TopologyId),Vec<TopologyId>>::new();
        for (&edge,attr) in &mut edges{
            attr.faces.sort_unstable();attr.faces.dedup();
            for face in &attr.faces{
                face_edges.get_mut(face).ok_or("Incidence face missing")?.push(edge);
            }
            attr.topology=match attr.faces.as_slice(){
                []=>EdgeTopology::Unreferenced,
                _ if attr.faces.len()>2||attr.uses.values().any(|&count|count>2)=>EdgeTopology::NonManifold,
                _ if ambiguous.contains(&edge)||attr.uses.len()!=attr.faces.len()=>EdgeTopology::Ambiguous,
                // If two actual source uses are present, require opposite
                // senses for either a seam or a manifold shared edge. Legacy
                // membership-only wires cannot prove or disprove direction.
                _ if explicit_senses.get(&edge).is_some_and(|senses|{
                    use cad_ir::topology::Orientation::{Forward,Reversed};
                    senses.len()==2&&!matches!(senses.as_slice(),[Forward,Reversed]|[Reversed,Forward])
                })=>EdgeTopology::Ambiguous,
                [f] if attr.uses.get(f)==Some(&2)&&nodes[f].periodic.iter().any(|&v|v)=>EdgeTopology::Seam,
                [f] if attr.uses.get(f)!=Some(&1)=>EdgeTopology::Ambiguous,
                [_]=>EdgeTopology::Boundary,
                [_,_] if attr.uses.values().any(|&count|count!=1)=>EdgeTopology::NonManifold,
                [a,b] if ownership_conflict(&nodes[a].solids,&nodes[b].solids)||
                    ownership_conflict(&nodes[a].shells,&nodes[b].shells)=>EdgeTopology::Ambiguous,
                [a,b]=>{
                    neighbours.get_mut(a).unwrap().entry(*b).or_default().push(edge);
                    neighbours.get_mut(b).unwrap().entry(*a).or_default().push(edge);
                    pairs.entry((*a,*b)).or_default().push(edge);
                    EdgeTopology::Manifold
                }
                _=>EdgeTopology::NonManifold,
            };
        }
        // Component membership follows physical face connectivity through
        // every shared edge, including ambiguous/non-manifold incidences.
        // The reliable AAG arcs remain restricted to manifold edges above.
        let mut connectivity:BTreeMap<TopologyId,BTreeSet<TopologyId>>=
            nodes.keys().map(|id|(*id,BTreeSet::new())).collect();
        for attribute in edges.values(){
            for &a in &attribute.faces{
                for &b in &attribute.faces{
                    if a!=b{if let Some(neighbours)=connectivity.get_mut(&a){neighbours.insert(b);}}
                }
            }
        }
        let mut components=BTreeMap::new();let mut component=0;
        for &face in connectivity.keys(){
            if components.contains_key(&face){continue;}
            let mut stack=vec![face];
            while let Some(id)=stack.pop(){
                if components.contains_key(&id){continue;}
                components.insert(id,component);
                stack.extend(connectivity.get(&id).into_iter().flatten().copied());
            }
            component+=1;
        }
        Ok(Self{face_indices,edge_indices,vertex_indices,wire_indices,nodes,edges,face_edges,neighbours,pairs,components,
            dihedrals:BTreeMap::new(),source:DihedralSource::Unclassified})
    }
    pub fn face<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepFace>{
        brep.faces.get(*self.face_indices.get(&id)?).filter(|f|f.id==id)
    }
    pub fn edge<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepEdge>{
        brep.edges.get(*self.edge_indices.get(&id)?).filter(|e|e.id==id)
    }
    pub fn vertex<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepVertex>{
        brep.vertices.get(*self.vertex_indices.get(&id)?).filter(|v|v.id==id)
    }
    pub fn wire<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepWire>{
        brep.wires.get(*self.wire_indices.get(&id)?).filter(|w|w.id==id)
    }
    pub fn face_index(&self,id:TopologyId)->Option<usize>{self.face_indices.get(&id).copied()}
    pub fn edge_index(&self,id:TopologyId)->Option<usize>{self.edge_indices.get(&id).copied()}
    pub fn nodes(&self)->&BTreeMap<TopologyId,FaceAttribute>{&self.nodes}
    pub fn edges(&self)->&BTreeMap<TopologyId,EdgeAttribute>{&self.edges}
    pub fn edge_faces(&self,id:TopologyId)->&[TopologyId]{self.edges.get(&id).map_or(&[][..],|e|e.faces.as_slice())}
    pub fn face_edges(&self,id:TopologyId)->&[TopologyId]{self.face_edges.get(&id).map_or(&[][..],Vec::as_slice)}
    pub fn pairs(&self)->&BTreeMap<(TopologyId,TopologyId),Vec<TopologyId>>{&self.pairs}
    pub fn neighbours(&self)->&BTreeMap<TopologyId,BTreeMap<TopologyId,Vec<TopologyId>>>{&self.neighbours}
    pub fn components(&self)->&BTreeMap<TopologyId,usize>{&self.components}
    pub fn has_ambiguous_boundary(&self,face:TopologyId)->bool{
        self.face_edges(face).iter().any(|e|self.edges.get(e).is_some_and(|a|matches!(a.topology,EdgeTopology::NonManifold|EdgeTopology::Ambiguous)))
    }
    /// Raw incidence, including edges excluded from the reliable graph.
    pub fn touches(&self,a:TopologyId,b:TopologyId)->bool{
        self.face_edges(a).iter().any(|e|self.edge_faces(*e).contains(&b))
    }
    pub fn shared_edges(&self,a:TopologyId,b:TopologyId)->&[TopologyId]{
        self.pairs.get(&(a.min(b),a.max(b))).map_or(&[][..],Vec::as_slice)
    }
    pub fn source(&self)->DihedralSource{self.source}
    pub fn dihedrals(&self)->&BTreeMap<TopologyId,EdgeAdjacencyKind>{&self.dihedrals}
    pub fn set_dihedrals(&mut self,values:&BTreeMap<TopologyId,EdgeAdjacencyKind>,source:DihedralSource){
        self.dihedrals=self.edges.iter().filter_map(|(&id,e)|{
            (e.topology==EdgeTopology::Manifold).then(||(id,values.get(&id).copied().unwrap_or(EdgeAdjacencyKind::Unknown)))
        }).collect();
        self.source=source;
    }
    pub fn pair_kind(&self,a:TopologyId,b:TopologyId)->EdgeAdjacencyKind{
        let mut kinds=self.shared_edges(a,b).iter().map(|id|self.dihedrals.get(id).copied().unwrap_or(EdgeAdjacencyKind::Unknown));
        let Some(first)=kinds.next()else{return EdgeAdjacencyKind::Unknown;};
        if kinds.all(|k|k==first){first}else{EdgeAdjacencyKind::Unknown}
    }
    // Non-destructive induced subgraph: no mutation of the document graph.
    pub fn subgraph_components(&self,allowed:&BTreeSet<TopologyId>)->Vec<Vec<TopologyId>>{
        let mut seen=BTreeSet::new();let mut result=Vec::new();
        for &start in allowed{
            if !self.face_indices.contains_key(&start)||seen.contains(&start){continue;}
            let mut stack=vec![start];let mut group=Vec::new();
            while let Some(id)=stack.pop(){
                if !allowed.contains(&id)||!seen.insert(id){continue;}
                group.push(id);stack.extend(self.neighbours[&id].keys().copied());
            }
            group.sort_unstable();result.push(group);
        }
        result
    }
}

/// Attribute shell-level incidence/orientation failures to the smallest
/// face set supported by boundary evidence. Unknown/global failures stay blocked.
fn shell_local_fault_faces(brep:&BRepTopology,shell_id:TopologyId)->Option<(BTreeSet<TopologyId>,String)>{
    let shell=brep.shells.iter().find(|item|item.id==shell_id)?;
    if shell.faces.is_empty(){return None;}
    let existing:BTreeSet<_>=brep.faces.iter().map(|face|face.id).collect();
    let mut affected=BTreeSet::new();
    let mut details=Vec::new();
    let mut seen=BTreeSet::new();
    for face in &shell.faces {
        if !existing.contains(face){return None;}
        if !seen.insert(*face){
            affected.insert(*face);
            details.push(format!("重复 Face 引用 {}",face.0));
        }
    }
    // Match the strict CAD-IR validator: open or wire-only shells
    // must not lose valid boundary faces when a reference is duplicated.
    let complete_boundaries=shell.faces.iter().all(|id|
        brep.loops.iter().any(|boundary|boundary.face==*id))
        && brep.loops.iter().filter(|boundary|shell.faces.contains(&boundary.face))
            .all(|boundary|!boundary.coedges.is_empty());
    if !shell.is_closed||!complete_boundaries{
        return if affected.is_empty(){None}else{Some((affected,details.join("；")))};
    }
    let closure=brep.shell_closure_report(shell_id)?;
    for edge in &closure.edges {
        if matches!(edge.classification,
            cad_ir::topology::ShellEdgeUseKind::Open
            | cad_ir::topology::ShellEdgeUseKind::NonManifold
            | cad_ir::topology::ShellEdgeUseKind::InvalidMultiplicity)
        {
            affected.extend(edge.faces.iter().copied().filter(|id|existing.contains(id)));
            details.push(format!("Edge {} {:?} uses={} faces={:?}",edge.edge.0,
                edge.classification,edge.use_count,edge.faces.iter().map(|id|id.0).collect::<Vec<_>>()));
        }
    }
    if let Some(orientation)=brep.shell_orientation_report(shell_id){
        for edge_id in &orientation.conflicting_edges {
            if let Some(edge)=orientation.edges.iter().find(|edge|edge.edge==*edge_id){
                affected.extend(edge.uses.iter().map(|usage|usage.face).filter(|id|existing.contains(id)));
                details.push(format!("Edge {} 两侧方向冲突 faces={:?}",edge_id.0,
                    edge.uses.iter().map(|usage|usage.face.0).collect::<Vec<_>>()));
            }
        }
    }
    if affected.is_empty(){return None;}
    Some((affected,details.join("；")))
}

fn partial_shell_count(brep:&BRepTopology,valid_faces:&BTreeSet<TopologyId>)->usize{
    brep.shells.iter().filter(|shell|shell.faces.iter().any(|id|valid_faces.contains(id))).count()
}

fn incidence_multiplicity(edges:&[TopologyId])->BTreeMap<TopologyId,usize>{
    let mut counts=BTreeMap::new();
    for &edge in edges{*counts.entry(edge).or_default()+=1;}
    counts
}

fn ownership_conflict(a:&[TopologyId],b:&[TopologyId])->bool{
    if a.is_empty()&&b.is_empty(){false}else{a.len()!=1||b.len()!=1||a!=b}
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::{BRepCoedge,BRepLoop,BSplineCurve,BSplineSurface,CurveGeometry,Direction3,Orientation,ParameterRange,Point3,SurfaceGeometry,WireRole};
    fn face(id:u64,wires:Vec<TopologyId>,periodic:bool)->BRepFace{
        BRepFace{id:TopologyId(id),wire_roles:vec![WireRole::Outer;wires.len()],wires,
            edge_curves:Vec::new(),uv_bounds:None,u_periodic:periodic,v_periodic:false,
            surface:SurfaceGeometry::Plane{origin:Point3([0.0;3]),normal:Direction3([0.0,0.0,1.0])},
            orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None}
    }
    fn fixture()->BRepTopology{
        let edge=|id:u64|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Line{origin:Point3([0.0;3]),direction:Direction3([1.0,0.0,0.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false};
        let wire=|id:u64,ids:Vec<u64>|BRepWire{id:TopologyId(id),edges:ids.into_iter().map(TopologyId).collect(),
            edge_uses:Vec::new(),is_closed:false};
        BRepTopology{vertices:Vec::new(),edges:(10..16).map(edge).collect(),
            wires:vec![wire(20,vec![10,11,12,12,13,15]),wire(21,vec![10,11,15]),wire(22,vec![15])],
            faces:vec![face(1,vec![TopologyId(20)],true),face(2,vec![TopologyId(21)],false),
                face(3,vec![TopologyId(22)],false),face(4,Vec::new(),false)],
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()}
    }
    #[test]
    fn isolated_aag_excludes_invalid_loop_face_and_preserves_source_indices(){
        let mut brep=fixture();
        brep.coedges=vec![BRepCoedge{
            id:TopologyId(40),edge:TopologyId(10),orientation:Orientation::Forward,
            pcurve_indices:vec![99],
        }];
        brep.loops.push(BRepLoop{
            id:TopologyId(50),face:TopologyId(1),role:WireRole::Outer,
            coedges:vec![TopologyId(40)],is_closed:false,
        });
        let (graph,report)=BrepAag::build_isolated_components(&brep).unwrap();
        assert!(!report.is_empty());
        assert!(!graph.nodes().contains_key(&TopologyId(1)));
        assert!(graph.nodes().contains_key(&TopologyId(2)));
        assert_eq!(graph.face_index(TopologyId(2)),Some(1));
        assert!(graph.components().contains_key(&TopologyId(2)));
        assert!(brep.faces.iter().any(|face|face.id==TopologyId(1)));
    }

    #[test]
    fn open_shell_duplicate_reference_does_not_implicate_boundary_faces(){
        let mut brep=fixture();
        brep.shells.push(cad_ir::topology::BRepShell{
            id:TopologyId(60),faces:vec![TopologyId(1),TopologyId(1),TopologyId(2)],is_closed:false,
        });
        let (affected,_)=shell_local_fault_faces(&brep,TopologyId(60)).unwrap();
        assert_eq!(affected,BTreeSet::from([TopologyId(1)]));
    }

    #[test]
    fn invalid_shell_isolated_by_faulty_edges_not_entire_shell(){
        use cad_ir::topology::BRepShell;
        let mut brep=fixture();
        let edge=|id:u64|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Line{origin:Point3([0.0;3]),direction:Direction3([1.0,0.0,0.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false};
        brep.edges.extend((16..19).map(edge));
        brep.wires.push(BRepWire{id:TopologyId(23),edges:vec![16,17,18].into_iter().map(TopologyId).collect(),edge_uses:Vec::new(),is_closed:true});
        brep.wires.push(BRepWire{id:TopologyId(24),edges:vec![16,17,18].into_iter().map(TopologyId).collect(),edge_uses:Vec::new(),is_closed:true});
        brep.faces[3]=face(4,vec![TopologyId(23)],false);
        let mut fifth=face(5,vec![TopologyId(24)],false);
        fifth.orientation=Orientation::Reversed;
        brep.faces.push(fifth);
        // The strict CAD-IR shell validator only checks closure when every
        // face has explicit coedge loops. Wire-only fixtures cannot trigger it.
        for (face_id,edges) in [(1,vec![10,11,12,12,13,15]),(2,vec![10,11,15]),
            (3,vec![15]),(4,vec![16,17,18]),(5,vec![16,17,18])] {
            let mut coedges=Vec::new();
            for (index,edge_id) in edges.into_iter().enumerate(){
                let id=TopologyId(100+face_id*10+index as u64);
                brep.coedges.push(BRepCoedge{id,edge:TopologyId(edge_id),
                    orientation:if face_id==2 {Orientation::Reversed}else{Orientation::Forward},
                    pcurve_indices:vec![]});
                coedges.push(id);
            }
            brep.loops.push(BRepLoop{id:TopologyId(200+face_id),face:TopologyId(face_id),
                role:WireRole::Outer,coedges,is_closed:false});
        }
        brep.shells.push(BRepShell{id:TopologyId(60),faces:(1..=5).map(TopologyId).collect(),is_closed:true});
        assert!(brep.validate_incidence().unwrap_err().iter().any(|error|
            matches!(error,cad_ir::topology::TopologyError::InvalidShell(id) if *id==TopologyId(60))));
        let (graph,report)=BrepAag::build_isolated_components(&brep).unwrap();
        assert!(report.iter().any(|item|item.contains("InvalidShell 60")));
        for id in 1..=3 {assert!(!graph.nodes().contains_key(&TopologyId(id)));}
        assert!(graph.nodes().contains_key(&TopologyId(4)));
        assert!(graph.nodes().contains_key(&TopologyId(5)));
        assert_eq!(graph.face_index(TopologyId(4)),Some(3));
    }

    #[test]
    fn semantic_carrier_never_claims_invalid_geometry(){
        let mut brep=fixture();
        brep.faces[0].surface=SurfaceGeometry::Cylinder{origin:Point3([0.0;3]),axis:Direction3([0.0,0.0,2.0]),radius:3.0};
        let g=BrepAag::index(&brep).unwrap();
        assert_eq!(g.nodes()[&TopologyId(1)].analytic,Some(AnalyticSurface::Cylinder{
            origin:[0.0;3],axis:[0.0,0.0,1.0],radius:3.0}));
        assert_eq!(g.nodes()[&TopologyId(1)].surface,SurfaceKind::Cylinder);
        assert_eq!(g.nodes()[&TopologyId(1)].trim.open,1);
        assert_eq!(g.edges()[&TopologyId(10)].curve,CurveKind::Line);
        assert!(g.edges()[&TopologyId(10)].analytic_valid);
        brep.faces[0].surface=SurfaceGeometry::Cylinder{origin:Point3([0.0;3]),axis:Direction3([0.0;3]),radius:3.0};
        brep.edges[0].range.end=0.0;
        let g=BrepAag::index(&brep).unwrap();
        assert_eq!(g.nodes()[&TopologyId(1)].analytic,None);
        assert!(!g.edges()[&TopologyId(10)].analytic_valid);
        assert!(g.touches(TopologyId(1),TopologyId(3)));
        assert!(g.shared_edges(TopologyId(1),TopologyId(3)).is_empty());
    }
    #[test]
    fn bspline_carriers_and_degenerate_edges_are_preserved_without_guessing(){
        let mut brep=fixture();
        let points=vec![vec![Point3([0.0,0.0,0.0]),Point3([0.0,1.0,0.0])],
            vec![Point3([1.0,0.0,0.0]),Point3([1.0,1.0,0.0])]];
        brep.faces[0].surface=SurfaceGeometry::BSpline(BSplineSurface{
            u_degree:1,v_degree:1,control_points:points,u_knots:vec![0.0,1.0],
            u_multiplicities:vec![2,2],v_knots:vec![0.0,1.0],v_multiplicities:vec![2,2],
            u_periodic:false,v_periodic:false,weights:vec![vec![1.0,1.0],vec![1.0,2.0]],rational:true});
        brep.edges[0].curve=CurveGeometry::BSpline(BSplineCurve{
            degree:1,control_points:vec![Point3([0.0;3]),Point3([1.0,0.0,0.0])],
            knots:vec![0.0,1.0],multiplicities:vec![2,2],weights:vec![1.0,2.0],
            periodic:false,rational:true});
        let graph=BrepAag::index(&brep).unwrap();
        let spline=graph.nodes()[&TopologyId(1)].spline.expect("valid B-spline metadata");
        assert_eq!((spline.u_degree,spline.v_degree),(1,1));
        assert_eq!((spline.u_poles,spline.v_poles),(2,2));
        assert_eq!(spline.u_domain,(0.0,1.0));
        assert!(spline.rational);
        assert_eq!(graph.edges()[&TopologyId(10)].curve,CurveKind::BSpline);
        assert!(graph.edges()[&TopologyId(10)].analytic_valid);
        brep.edges[0].range.end=brep.edges[0].range.start;
        let graph=BrepAag::index(&brep).unwrap();
        assert!(graph.edges()[&TopologyId(10)].degenerate);
        assert!(!graph.edges()[&TopologyId(10)].analytic_valid);
        assert_eq!(graph.edges()[&TopologyId(10)].topology,EdgeTopology::Manifold);
    }
    #[test]
    fn checked_build_accepts_explicit_missing_uv_without_accepting_dangling_coedges(){
        let mut brep=fixture();
        brep.faces.truncate(3);
        brep.faces[0].u_periodic=false;
        brep.coedges=vec![
            BRepCoedge{id:TopologyId(40),edge:TopologyId(10),orientation:Orientation::Forward,pcurve_indices:vec![]},
            BRepCoedge{id:TopologyId(41),edge:TopologyId(11),orientation:Orientation::Forward,pcurve_indices:vec![]},
            BRepCoedge{id:TopologyId(42),edge:TopologyId(15),orientation:Orientation::Forward,pcurve_indices:vec![]},
        ];
        brep.loops.push(BRepLoop{id:TopologyId(50),face:TopologyId(2),role:WireRole::Outer,
            coedges:vec![TopologyId(40),TopologyId(41),TopologyId(42)],is_closed:false});
        assert!(brep.validate().is_err());
        let graph=BrepAag::build(&brep).unwrap();
        assert_eq!(graph.shared_edges(TopologyId(1),TopologyId(2)),&[TopologyId(10),TopologyId(11)]);
        brep.coedges[0].pcurve_indices.push(99);
        assert!(BrepAag::build(&brep).is_err());
        brep.coedges[0].pcurve_indices.clear();
        brep.loops[0].coedges.push(TopologyId(40));
        assert!(BrepAag::build(&brep).is_err());
    }
    #[test]
    fn native_region_ownership_is_equivalent_to_a_legacy_volume(){
        use cad_ir::topology::{BRepBody,BRepBodyKind,BRepRegion,BRepShell};
        let mut brep=fixture();
        brep.shells=vec![
            BRepShell{id:TopologyId(60),faces:vec![TopologyId(1)],is_closed:true},
            BRepShell{id:TopologyId(61),faces:vec![TopologyId(2)],is_closed:true},
        ];
        brep.regions=vec![BRepRegion{id:TopologyId(70),outer_shell:TopologyId(60),void_shells:vec![TopologyId(61)]}];
        brep.bodies=vec![BRepBody{id:TopologyId(80),kind:BRepBodyKind::Solid,regions:vec![TopologyId(70)],shells:vec![]}];
        let graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.nodes()[&TopologyId(1)].solids,vec![TopologyId(70)]);
        assert_eq!(graph.nodes()[&TopologyId(2)].solids,vec![TopologyId(70)]);
        assert!(graph.nodes()[&TopologyId(1)].closed_solid);
        assert!(graph.nodes()[&TopologyId(2)].closed_solid);
        brep.shells[1].is_closed=false;
        assert!(!BrepAag::index(&brep).unwrap().nodes()[&TopologyId(1)].closed_solid);
    }
    #[test]
    fn checked_build_rejects_duplicate_topology_ids(){
        let mut brep=fixture();
        brep.faces.push(brep.faces[0].clone());
        assert!(BrepAag::build(&brep).is_err());
        assert!(BrepAag::index(&brep).is_err());
    }
    #[test]
    fn one_arc_preserves_multiple_edges_and_rejects_conflicting_dihedrals(){
        use EdgeAdjacencyKind::*;
        let mut graph=BrepAag::index(&fixture()).unwrap();
        assert_eq!(graph.pairs().len(),1);
        assert_eq!(graph.shared_edges(TopologyId(2),TopologyId(1)),&[TopologyId(10),TopologyId(11)]);
        graph.set_dihedrals(&BTreeMap::from([(TopologyId(10),Convex),(TopologyId(11),Concave),
            (TopologyId(12),Smooth),(TopologyId(999),Convex)]),DihedralSource::Occt);
        assert_eq!(graph.pair_kind(TopologyId(1),TopologyId(2)),Unknown);
        assert_eq!(graph.dihedrals().len(),2);
        assert_eq!(graph.source(),DihedralSource::Occt);
    }
    #[test]
    fn seam_open_nonmanifold_and_isolated_are_distinct(){
        let graph=BrepAag::index(&fixture()).unwrap();
        for (id,kind) in [(12,EdgeTopology::Seam),(13,EdgeTopology::Boundary),
            (14,EdgeTopology::Unreferenced),(15,EdgeTopology::NonManifold)]{
            assert_eq!(graph.edges()[&TopologyId(id)].topology,kind);
        }
        assert!(graph.neighbours()[&TopologyId(3)].is_empty());
        assert_eq!(graph.components()[&TopologyId(1)],graph.components()[&TopologyId(3)]);
        assert_ne!(graph.components()[&TopologyId(1)],graph.components()[&TopologyId(4)]);
        let allowed=BTreeSet::from([TopologyId(2),TopologyId(3),TopologyId(4)]);
        assert_eq!(graph.subgraph_components(&allowed),vec![vec![TopologyId(2)],vec![TopologyId(3)],vec![TopologyId(4)]]);
        assert_eq!(graph.pairs().len(),1);
    }
    #[test]
    fn explicit_same_sense_shared_edges_and_seams_are_not_certified(){
        let mut brep=fixture();
        // Keep edge membership and multiplicity identical to the legacy
        // wires, but introduce independent direction faults on edge 10 and 12.
        for (face,uses) in [
            (1,vec![(10,Orientation::Forward),(11,Orientation::Forward),(12,Orientation::Forward),
                (12,Orientation::Forward),(13,Orientation::Forward),(15,Orientation::Forward)]),
            (2,vec![(10,Orientation::Forward),(11,Orientation::Reversed),(15,Orientation::Reversed)]),
        ]{
            let mut ids=Vec::new();
            for (edge,orientation) in uses{
                let id=TopologyId(100+brep.coedges.len() as u64);
                ids.push(id);
                brep.coedges.push(BRepCoedge{id,edge:TopologyId(edge),orientation,pcurve_indices:vec![]});
            }
            brep.loops.push(BRepLoop{id:TopologyId(200+face),face:TopologyId(face),role:WireRole::Outer,coedges:ids,is_closed:false});
        }
        // Reversing a Face must not compose its explicit coedges a second time.
        brep.faces[1].orientation=Orientation::Reversed;
        let mut graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.edges()[&TopologyId(10)].topology,EdgeTopology::Ambiguous);
        assert_eq!(graph.edges()[&TopologyId(12)].topology,EdgeTopology::Ambiguous);
        assert_eq!(graph.edges()[&TopologyId(11)].topology,EdgeTopology::Manifold);
        assert_eq!(graph.shared_edges(TopologyId(1),TopologyId(2)),&[TopologyId(11)]);
        graph.set_dihedrals(&BTreeMap::from([(TopologyId(10),EdgeAdjacencyKind::Convex),(TopologyId(11),EdgeAdjacencyKind::Concave)]),DihedralSource::Occt);
        assert!(!graph.dihedrals().contains_key(&TopologyId(10)));
        assert_eq!(graph.pair_kind(TopologyId(1),TopologyId(2)),EdgeAdjacencyKind::Concave);
    }

    #[test]
    fn explicit_coedges_take_precedence_over_compatibility_wire_counts(){
        let mut brep=fixture();
        // A loop and compatibility wire refer to the same boundary: do not
        // add the two representations or classify duplicate uses as seams.
        brep.coedges=vec![BRepCoedge{id:TopologyId(40),edge:TopologyId(10),orientation:Orientation::Forward,pcurve_indices:Vec::new()},
            BRepCoedge{id:TopologyId(41),edge:TopologyId(11),orientation:Orientation::Forward,pcurve_indices:Vec::new()},
            BRepCoedge{id:TopologyId(42),edge:TopologyId(15),orientation:Orientation::Forward,pcurve_indices:Vec::new()}];
        brep.loops.push(BRepLoop{id:TopologyId(50),face:TopologyId(2),role:WireRole::Outer,
            coedges:vec![TopologyId(40),TopologyId(41),TopologyId(42)],is_closed:false});
        let graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.edges()[&TopologyId(10)].uses[&TopologyId(2)],1);
        assert_eq!(graph.edges()[&TopologyId(10)].topology,EdgeTopology::Manifold);
        brep.loops[0].coedges.remove(0);
        let graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.edges()[&TopologyId(10)].topology,EdgeTopology::Ambiguous);
        assert_eq!(graph.shared_edges(TopologyId(1),TopologyId(2)),&[TopologyId(11)]);
    }
    #[test]
    fn explicit_loop_and_legacy_wire_count_mismatch_is_ambiguous_even_when_edge_sets_match(){
        let mut brep=fixture();
        brep.coedges=vec![
            BRepCoedge{id:TopologyId(40),edge:TopologyId(10),orientation:Orientation::Forward,pcurve_indices:Vec::new()},
            BRepCoedge{id:TopologyId(41),edge:TopologyId(10),orientation:Orientation::Reversed,pcurve_indices:Vec::new()},
            BRepCoedge{id:TopologyId(42),edge:TopologyId(11),orientation:Orientation::Forward,pcurve_indices:Vec::new()},
        ];
        // Legacy wire has one use of edge 10, explicit loop has two. The
        // edge sets match, but their incidence multiplicities do not.
        brep.wires[0].edges=vec![TopologyId(10),TopologyId(11)];
        brep.loops.push(BRepLoop{id:TopologyId(50),face:TopologyId(1),role:WireRole::Outer,
            coedges:vec![TopologyId(40),TopologyId(41),TopologyId(42)],is_closed:false});
        let graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.edges()[&TopologyId(10)].topology,EdgeTopology::Ambiguous);
        assert_eq!(graph.shared_edges(TopologyId(1),TopologyId(2)),&[TopologyId(11)]);
        assert!(graph.touches(TopologyId(1),TopologyId(2)));
    }

    #[test]
    fn faces_in_multiple_closed_shells_remain_part_of_one_closed_solid(){
        let mut brep=fixture();
        brep.shells=vec![
            cad_ir::topology::BRepShell{id:TopologyId(60),faces:vec![TopologyId(1)],is_closed:true},
            cad_ir::topology::BRepShell{id:TopologyId(61),faces:vec![TopologyId(2)],is_closed:true},
        ];
        brep.solids=vec![cad_ir::topology::BRepSolid{
            id:TopologyId(70),shells:vec![TopologyId(60),TopologyId(61)],
        }];
        let graph=BrepAag::index(&brep).unwrap();
        assert_eq!(graph.nodes()[&TopologyId(1)].shells.len(),1);
        assert_eq!(graph.nodes()[&TopologyId(2)].shells.len(),1);
        assert_eq!(graph.nodes()[&TopologyId(1)].solids,vec![TopologyId(70)]);
        assert_eq!(graph.nodes()[&TopologyId(2)].solids,vec![TopologyId(70)]);
        assert!(graph.nodes()[&TopologyId(1)].closed_solid);
        assert!(graph.nodes()[&TopologyId(2)].closed_solid);
    }

    #[test]
    fn different_solids_never_share_a_recognition_arc(){
        let mut brep=fixture();
        brep.shells=vec![cad_ir::topology::BRepShell{id:TopologyId(60),faces:vec![TopologyId(1)],is_closed:false},
            cad_ir::topology::BRepShell{id:TopologyId(61),faces:vec![TopologyId(2)],is_closed:false}];
        brep.solids=vec![cad_ir::topology::BRepSolid{id:TopologyId(70),shells:vec![TopologyId(60)]},
            cad_ir::topology::BRepSolid{id:TopologyId(71),shells:vec![TopologyId(61)]}];
        let graph=BrepAag::index(&brep).unwrap();
        assert!(graph.shared_edges(TopologyId(1),TopologyId(2)).is_empty());
        assert_eq!(graph.nodes()[&TopologyId(1)].solids,vec![TopologyId(70)]);
    }
}
