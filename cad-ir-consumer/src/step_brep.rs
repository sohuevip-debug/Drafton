//! In-memory STEP topology bridge for the pinned cadrum/OCCT public API.
//! No tessellation or Boolean subtraction is used. STEP entity references
//! express shared topology, oriented edge uses and multi-shell regions.
use std::collections::{BTreeMap, BTreeSet};
use cad_ir::topology::*;
use cadrum::{DVec3, Shape, ShapeKind, Shell, Solid, Step};

type R<T> = Result<T, String>;

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct RegionSpec {
    pub outer: TopologyId,
    pub voids: Vec<TopologyId>,
}

/// Explicit region metadata takes precedence. A multi-shell BRepSolid
/// without a matching region does not identify its outer/void shell roles.
pub(crate) fn regions(b: &BRepTopology) -> R<Vec<RegionSpec>> {
    let mut groups: Vec<_> = b.regions.iter().map(|r| RegionSpec {
        outer: r.outer_shell, voids: r.void_shells.clone(),
    }).collect();
    for solid in &b.solids {
        let ids: BTreeSet<_> = solid.shells.iter().copied().collect();
        if groups.iter().any(|g| std::iter::once(g.outer).chain(g.voids.iter().copied()).collect::<BTreeSet<_>>() == ids) {
            continue;
        }
        if solid.shells.len() != 1 {
            return Err(format!("solid {} lacks explicit outer/void shell roles", solid.id.0));
        }
        groups.push(RegionSpec { outer: solid.shells[0], voids: vec![] });
    }
    let mut owned = BTreeSet::new();
    for group in &groups {
        for id in std::iter::once(group.outer).chain(group.voids.iter().copied()) {
            if !owned.insert(id) { return Err(format!("shell {} has ambiguous volume ownership",id.0)); }
            let s = b.shells.iter().find(|s| s.id == id).ok_or_else(|| format!("unknown shell {}",id.0))?;
            if !s.is_closed {
                return Err(format!("shell {} is declared open; volume recovery requires a closed shell",id.0));
            }
            let closure=b.shell_closure_report(id).ok_or_else(||format!("shell {} has no closure report",id.0))?;
            if !closure.closed_by_uses {
                let bad=closure.edges.iter().filter(|edge|!matches!(edge.classification,
                    ShellEdgeUseKind::Shared|ShellEdgeUseKind::Seam)).map(|edge|format!(
                    "Edge{}:{:?},uses={},faces={:?}",edge.edge.0,edge.classification,edge.use_count,
                    edge.faces.iter().map(|face|face.0).collect::<Vec<_>>()))
                    .collect::<Vec<_>>().join(";");
                return Err(format!("shell {} is not closed by explicit boundary uses; declared_closed={}, open={:?}, non_manifold={:?}, edge_evidence=[{}]",
                    id.0,closure.declared_closed,closure.open_edges.iter().map(|v|v.0).collect::<Vec<_>>(),
                    closure.non_manifold_edges.iter().map(|v|v.0).collect::<Vec<_>>(),bad));
            }
            let orientation=b.shell_orientation_report(id).ok_or_else(||format!("shell {} has no orientation report",id.0))?;
            if !orientation.conflicting_edges.is_empty()||!orientation.unknown_edges.is_empty() {
                let bad=orientation.edges.iter().filter(|edge|matches!(edge.classification,
                    ShellOrientationKind::Conflict|ShellOrientationKind::Unknown|ShellOrientationKind::NonManifold))
                    .map(|edge|format!("Edge{}:{:?},uses={:?}",edge.edge.0,edge.classification,
                        edge.uses.iter().map(|usage|format!("Face{}:{:?}/{:?}",usage.face.0,
                            usage.local_orientation,usage.effective_orientation)).collect::<Vec<_>>()))
                    .collect::<Vec<_>>().join(";");
                return Err(format!("shell {} has ambiguous or conflicting edge orientations; conflict_edges={:?}, unknown_edges={:?}, edge_evidence=[{}]",
                    id.0,orientation.conflicting_edges.iter().map(|v|v.0).collect::<Vec<_>>(),
                    orientation.unknown_edges.iter().map(|v|v.0).collect::<Vec<_>>(),bad));
            }
        }
    }
    Ok(groups)
}

#[derive(Clone)]
struct LoopSpec { role: WireRole, uses: Vec<(TopologyId, Orientation, Vec<u32>)> }

fn loops(b: &BRepTopology, f: &BRepFace) -> R<Vec<LoopSpec>> {
    let mut result = Vec::new();
    for l in b.loops.iter().filter(|l| l.face == f.id) {
        if !l.is_closed { return Err(format!("open loop {}",l.id.0)); }
        let mut uses = Vec::new();
        for id in &l.coedges {
            let c = b.coedges.iter().find(|c| c.id == *id).ok_or_else(|| format!("unknown coedge {}",id.0))?;
            uses.push((c.edge,c.orientation,c.pcurve_indices.clone()));
        }
        result.push(LoopSpec { role:l.role, uses });
    }
    if result.is_empty() {
        for (id,role) in f.wires.iter().zip(f.wire_roles.iter()) {
            let w = b.wires.iter().find(|w| w.id == *id).ok_or_else(|| format!("unknown wire {}",id.0))?;
            if !w.is_closed || w.edge_uses.is_empty() { return Err(format!("wire {} lacks closed oriented uses",id.0)); }
            // Legacy wire-only data is allowed only for a planar face with no
            // supplied UV curves. Otherwise use explicit coedge references.
            if !matches!(&f.surface,SurfaceGeometry::Plane{..}) || !f.edge_curves.is_empty() {
                return Err(format!("face {} requires explicit coedges and p-curves",f.id.0));
            }
            result.push(LoopSpec { role:*role, uses:w.edge_uses.iter().map(|u|(u.edge,u.orientation,vec![])).collect() });
        }
    }
    if result.iter().filter(|l| l.role == WireRole::Outer).count() != 1
        || result.iter().any(|l| l.role == WireRole::Unknown || l.uses.is_empty()) {
        return Err(format!("face {} lacks one unambiguous outer loop",f.id.0));
    }
    result.sort_by_key(|l| if l.role == WireRole::Outer {0} else {1});
    // Do not allow geometric sewing to hide a source topological gap.
    for l in &result {
        for i in 0..l.uses.len() {
            let (a,ao,_) = &l.uses[i];
            let (c,co,_) = &l.uses[(i+1)%l.uses.len()];
            let a = b.edges.iter().find(|e| e.id == *a).ok_or("missing edge")?;
            let c = b.edges.iter().find(|e| e.id == *c).ok_or("missing edge")?;
            let end = a.oriented_end_vertex(*ao).ok_or("unknown edge end vertex")?;
            let start = c.oriented_start_vertex(*co).ok_or("unknown edge start vertex")?;
            if end != start { return Err(format!("face {} has a disconnected boundary",f.id.0)); }
        }
    }
    Ok(result)
}

#[derive(Default)]
struct Writer { entities: Vec<String> }
fn refs(v: impl IntoIterator<Item=usize>) -> String {
    format!("({})",v.into_iter().map(|i|format!("#{i}")).collect::<Vec<_>>().join(","))
}
fn number(x:f64)->String { format!("{x:.17E}") }
fn nums(v:impl IntoIterator<Item=f64>)->String {
    format!("({})",v.into_iter().map(number).collect::<Vec<_>>().join(","))
}
fn ints(v:&[u32])->String { format!("({})",v.iter().map(|x|x.to_string()).collect::<Vec<_>>().join(",")) }
fn flag(x:bool)->&'static str { if x {".T."} else {".F."} }
fn forward(o:Orientation)->R<bool> { match o { Orientation::Forward=>Ok(true),Orientation::Reversed=>Ok(false),_=>Err("unsupported INTERNAL/EXTERNAL orientation".into()) } }
fn vec3(v:[f64;3])->DVec3 { DVec3::from_array(v) }
fn unit(v:DVec3)->R<DVec3> { if !v.is_finite() || v.length_squared()<=1e-24 {Err("invalid direction".into())} else {Ok(v.normalize())} }

impl Writer {
    fn add(&mut self, value:String)->usize { self.entities.push(value);self.entities.len() }
    fn point(&mut self,p:&[f64])->usize { self.add(format!("CARTESIAN_POINT('',{})",nums(p.iter().copied()))) }
    fn dir(&mut self,p:&[f64])->usize { self.add(format!("DIRECTION('',{})",nums(p.iter().copied()))) }
    fn axis3(&mut self,o:[f64;3],f:ParameterFrame3)->usize {
        let p=self.point(&o);let z=self.dir(&f.z.0);let x=self.dir(&f.x.0);
        self.add(format!("AXIS2_PLACEMENT_3D('',#{p},#{z},#{x})"))
    }
    fn axis2(&mut self,o:[f64;2])->usize {
        let p=self.point(&o);let x=self.dir(&[1.,0.]);self.add(format!("AXIS2_PLACEMENT_2D('',#{p},#{x})"))
    }
    fn line(&mut self,o:&[f64],d:&[f64])->R<usize> {
        let len=d.iter().map(|x|x*x).sum::<f64>().sqrt();
        if !len.is_finite() || len<=1e-12 {return Err("zero line direction".into());}
        let p=self.point(o);let dir=self.dir(&d.iter().map(|v|v/len).collect::<Vec<_>>());
        let vector=self.add(format!("VECTOR('',#{dir},{})",number(len)));
        Ok(self.add(format!("LINE('',#{p},#{vector})")))
    }
    // A periodic compact basis is not necessarily in STEP's knot convention.
    // Non-periodic rational and polynomial bases are preserved verbatim.
    fn spline_curve(&mut self,poles:Vec<usize>,degree:u8,knots:&[f64],mult:&[u32],weights:&[f64],periodic:bool,rational:bool)->R<usize> {
        if periodic {return Err("periodic NURBS must first be exported as an exact non-periodic segment; no implicit knot conversion".into());}
        if knots.len()!=mult.len() || mult.iter().map(|x|*x as usize).sum::<usize>() != poles.len()+degree as usize+1 {return Err("invalid spline knot basis".into());}
        let poles=refs(poles);let m=ints(mult);let k=nums(knots.iter().copied());
        if rational {
            Ok(self.add(format!("(BOUNDED_CURVE() B_SPLINE_CURVE({degree},{poles},.UNSPECIFIED.,.U.,.U.) B_SPLINE_CURVE_WITH_KNOTS({m},{k},.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE({}) REPRESENTATION_ITEM(''))",nums(weights.iter().copied()))))
        } else {
            Ok(self.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',{degree},{poles},.UNSPECIFIED.,.U.,.U.,{m},{k},.UNSPECIFIED.)")))
        }
    }
    fn curve3(&mut self,e:&BRepEdge,frames:&BRepParameterFrames)->R<usize> {
        match &e.curve {
            CurveGeometry::Line{origin,direction}=>self.line(&origin.0,&direction.0),
            CurveGeometry::Circle{center,radius,..}=>{
                let f=*frames.curves.get(&e.id).ok_or_else(||format!("circle {} lacks source reference frame",e.id.0))?;
                let a=self.axis3(center.0,f);Ok(self.add(format!("CIRCLE('',#{a},{})",number(*radius))))
            },
            CurveGeometry::Ellipse{center,major_radius,minor_radius,..}=>{
                let f=*frames.curves.get(&e.id).ok_or_else(||format!("ellipse {} lacks source reference frame",e.id.0))?;
                let a=self.axis3(center.0,f);Ok(self.add(format!("ELLIPSE('',#{a},{},{})",number(*major_radius),number(*minor_radius))))
            },
            CurveGeometry::BSpline(c)=>{
                let poles=c.control_points.iter().map(|p|self.point(&p.0)).collect();
                let basis=self.spline_curve(poles,c.degree,&c.knots,&c.multiplicities,&c.weights,c.periodic,c.rational)?;
                Ok(self.add(format!("TRIMMED_CURVE('',#{basis},(PARAMETER_VALUE({})),(PARAMETER_VALUE({})),.T.,.PARAMETER.)",number(e.range.start),number(e.range.end))))
            },
            CurveGeometry::Other{type_name}=>Err(format!("unsupported curve {type_name}")),
        }
    }
    fn curve2(&mut self,c:&Curve2D)->R<usize> {
        match c {
            Curve2D::Line{origin,direction}=>self.line(&origin.0,&direction.0),
            Curve2D::Circle{center,radius}=>{let a=self.axis2(center.0);Ok(self.add(format!("CIRCLE('',#{a},{})",number(*radius))))},
            Curve2D::Ellipse{center,major_radius,minor_radius}=>{let a=self.axis2(center.0);Ok(self.add(format!("ELLIPSE('',#{a},{},{})",number(*major_radius),number(*minor_radius))))},
            Curve2D::BSpline(c)=>{
                let poles=c.control_points.iter().map(|p|self.point(&p.0)).collect();
                self.spline_curve(poles,c.degree,&c.knots,&c.multiplicities,&c.weights,c.periodic,c.rational)
            },
            Curve2D::Other{type_name}=>Err(format!("unsupported p-curve {type_name}")),
        }
    }
    fn surface(&mut self,f:&BRepFace,frames:&BRepParameterFrames)->R<usize> {
        if let SurfaceGeometry::BSpline(source)=&f.surface {
            let expanded=expanded_surface(f,frames,source)?;
            let s=expanded.as_ref().unwrap_or(source);
            let grid=format!("({})",s.control_points.iter().map(|row|refs(row.iter().map(|p|self.point(&p.0)))).collect::<Vec<_>>().join(","));
            let u=s.u_degree;let v=s.v_degree;let um=ints(&s.u_multiplicities);let vm=ints(&s.v_multiplicities);
            let uk=nums(s.u_knots.iter().copied());let vk=nums(s.v_knots.iter().copied());
            return if s.rational {
                let weights=format!("({})",s.weights.iter().map(|row|nums(row.iter().copied())).collect::<Vec<_>>().join(","));
                Ok(self.add(format!("(BOUNDED_SURFACE() B_SPLINE_SURFACE({u},{v},{grid},.UNSPECIFIED.,.U.,.U.,.U.) B_SPLINE_SURFACE_WITH_KNOTS({um},{vm},{uk},{vk},.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE({weights}) REPRESENTATION_ITEM('') SURFACE())")))
            } else {Ok(self.add(format!("B_SPLINE_SURFACE_WITH_KNOTS('',{u},{v},{grid},.UNSPECIFIED.,.U.,.U.,.U.,{um},{vm},{uk},{vk},.UNSPECIFIED.)")))};
        }
        let frame=match frames.surfaces.get(&f.id) {
            Some(frame)=>*frame,
            None if f.edge_curves.is_empty() => {
                // A plane without source UV curves has no parameter-dependent
                // trimming; choose a deterministic frame for its support only.
                let SurfaceGeometry::Plane{normal,..}=&f.surface else {return Err(format!("face {} lacks source UV frame",f.id.0));};
                let z=unit(vec3(normal.0))?;let x=unit(z.cross(if z.x.abs()<0.8 {DVec3::X}else{DVec3::Y}))?;
                ParameterFrame3{x:Direction3(x.to_array()),z:Direction3(z.to_array())}
            },
            None=>return Err(format!("face {} lacks source UV frame",f.id.0)),
        };
        let (kind,origin,extra)=match &f.surface {
            SurfaceGeometry::Plane{origin,..}=>("PLANE",origin.0,String::new()),
            SurfaceGeometry::Cylinder{origin,radius,..}=>("CYLINDRICAL_SURFACE",origin.0,format!(",{}",number(*radius))),
            SurfaceGeometry::Cone{origin,semi_angle,..}=>{
                let radius=frames.cone_reference_radii.get(&f.id).ok_or_else(||format!("cone {} lacks reference radius",f.id.0))?;
                ("CONICAL_SURFACE",origin.0,format!(",{},{}",number(*radius),number(*semi_angle)))
            },
            SurfaceGeometry::Sphere{center,radius}=>("SPHERICAL_SURFACE",center.0,format!(",{}",number(*radius))),
            SurfaceGeometry::Torus{center,major_radius,minor_radius,..}=>("TOROIDAL_SURFACE",center.0,format!(",{},{}",number(*major_radius),number(*minor_radius))),
            _=>return Err(format!("unsupported surface {}",f.id.0)),
        };
        let axis=self.axis3(origin,frame);
        Ok(self.add(format!("{kind}('',#{axis}{extra})")))
    }
}

/// Use the explicit source UV trim rectangle to choose the cyclic support
/// interval. Do not infer parameter bounds from the 3D bounding box.
pub(crate) fn expanded_surface(face:&BRepFace,frames:&BRepParameterFrames,s:&BSplineSurface)->R<Option<BSplineSurface>>{
    if !s.u_periodic&&!s.v_periodic{return Ok(None);}
    if s.u_periodic&&!frames.occt_compact_periodic_u.contains(&face.id)
        ||s.v_periodic&&!frames.occt_compact_periodic_v.contains(&face.id){
        return Err(format!("periodic surface {} lacks declared cyclic knot convention",face.id.0));
    }
    let bounds=face.uv_bounds.ok_or("periodic surface requires explicit UV trim bounds")?;
    let u=s.u_periodic.then_some(ParameterRange{start:bounds.u.start,end:bounds.u.end});
    let v=s.v_periodic.then_some(ParameterRange{start:bounds.v.start,end:bounds.v.end});
    Ok(Some(s.expand_occt_compact(u,v)?))
}

/// Source-local length values are encoded with a synthetic millimetre unit and
/// read back in mm, preserving numeric coordinates. Document-level unit scaling
/// is still performed once by the existing consumer, not by the bridge.
pub(crate) fn encode_region(b:&BRepTopology,frames:&BRepParameterFrames,g:&RegionSpec,tol:f64)->R<(String,BTreeSet<TopologyId>,BTreeSet<TopologyId>,BTreeSet<TopologyId>)> {
    encode_topology(b,frames,g,tol,false)
}

pub(crate) fn encode_sheet(b:&BRepTopology,frames:&BRepParameterFrames,shell:TopologyId,tol:f64)->R<(String,BTreeSet<TopologyId>,BTreeSet<TopologyId>,BTreeSet<TopologyId>)>{
    encode_topology(b,frames,&RegionSpec{outer:shell,voids:vec![]},tol,true)
}

fn encode_topology(b:&BRepTopology,frames:&BRepParameterFrames,g:&RegionSpec,tol:f64,sheet:bool)->R<(String,BTreeSet<TopologyId>,BTreeSet<TopologyId>,BTreeSet<TopologyId>)>{
    let mut w=Writer::default();
    let ctx2=w.add("(GEOMETRIC_REPRESENTATION_CONTEXT(2) REPRESENTATION_CONTEXT('',''))".into());
    let shell_ids:Vec<_>=std::iter::once(g.outer).chain(g.voids.iter().copied()).collect();
    let mut face_ids=BTreeSet::new();
    let mut edge_ids=BTreeSet::new();
    let mut vertex_ids=BTreeSet::new();
    let mut face_loops=BTreeMap::new();
    let mut surfaces=BTreeMap::new();
    // Collect p-curve branch data per shared edge, once per face-local index.
    let mut associated=BTreeMap::<TopologyId,Vec<(TopologyId,u32,usize)>>::new();
    for sid in &shell_ids {
        let shell=b.shells.iter().find(|s|s.id==*sid).ok_or("missing shell")?;
        for fid in &shell.faces {
            if !face_ids.insert(*fid) {return Err("face belongs to multiple shells in one region".into());}
            let f=b.faces.iter().find(|f|f.id==*fid).ok_or("missing face")?;
            let surface=w.surface(f,frames)?;
            surfaces.insert(*fid,surface);
            let ls=loops(b,f)?;
            for l in &ls {for (eid,_,indices) in &l.uses {
                edge_ids.insert(*eid);
                for index in indices {
                    let c=f.edge_curves.get(*index as usize).ok_or("missing p-curve")?;
                    if c.edge!=*eid {return Err("p-curve owner mismatch".into());}
                    if associated.get(eid).is_some_and(|v|v.iter().any(|(face,i,_)|face==fid&&i==index)){continue;}
                    // STEP p-curves use native UV parameters, not 3D chord lengths.
                    // The current schema cannot encode an independent reversal
                    // without changing the curve basis; reject that case.
                    let edge=b.edges.iter().find(|e|e.id==*eid).ok_or("missing source edge")?;
                    if c.orientation!=edge.orientation {return Err(format!("edge {} p-curve was not normalized to its 3D parameter direction",eid.0));}
                    let curve=w.curve2(&c.curve)?;
                    let rep=w.add(format!("DEFINITIONAL_REPRESENTATION('',(#{curve}),#{ctx2})"));
                    let p=w.add(format!("PCURVE('',#{surface},#{rep})"));
                    associated.entry(*eid).or_default().push((*fid,*index,p));
                }
            }}
            face_loops.insert(*fid,ls);
        }
    }
    let mut step_vertices=BTreeMap::new();
    for eid in &edge_ids {
        let e=b.edges.iter().find(|e|e.id==*eid).ok_or("missing edge")?;
        if e.vertices.is_empty() || e.range.end<=e.range.start {return Err(format!("edge {} has missing vertices or degenerate parameter range",eid.0));}
        for vid in &e.vertices { if vertex_ids.insert(*vid) {
            let p=b.vertices.iter().find(|v|v.id==*vid).ok_or("missing vertex")?;
            let cp=w.point(&p.point.0);let v=w.add(format!("VERTEX_POINT('',#{cp})"));step_vertices.insert(*vid,v);
        }}
    }
    let mut step_edges=BTreeMap::new();
    for eid in &edge_ids {
        let e=b.edges.iter().find(|e|e.id==*eid).ok_or("missing edge")?;
        let same=forward(e.orientation)?;
        let v0=step_vertices[&e.vertices[0]];
        let v1=step_vertices[e.vertices.last().ok_or("missing edge endpoint")?];
        let mut c=w.curve3(e,frames)?;
        if let Some(p)=associated.get(eid) {
            if p.len()>2 {return Err(format!("edge {} has more than two p-curve branches",eid.0));}
            let seam=p.len()==2&&p[0].0==p[1].0;
            let mut branches=p.clone();
            if seam {
                let ls=&face_loops[&p[0].0];
                // The source forward traversal must identify its primary
                // p-curve; both use records must agree about branch membership.
                let uses:Vec<_>=ls.iter().flat_map(|l|l.uses.iter()).filter(|(id,_,_)|id==eid).collect();
                if uses.len()!=2 || uses[0].1==uses[1].1 {return Err("seam lacks two opposite coedge uses".into());}
                let primary=uses.iter().find(|u|u.1==Orientation::Forward).and_then(|u|u.2.first()).ok_or("seam lacks forward primary branch")?;
                let secondary=uses.iter().find(|u|u.1==Orientation::Reversed).and_then(|u|u.2.first()).ok_or("seam lacks reverse primary branch")?;
                if primary==secondary || !branches.iter().any(|x|x.1==*primary) || !branches.iter().any(|x|x.1==*secondary) {
                    return Err("seam p-curve branches cannot be assigned unambiguously".into());
                }
                branches.sort_by_key(|x| if x.1==*primary {0}else{1});
            }
            let kind=if seam {"SEAM_CURVE"}else{"SURFACE_CURVE"};
            c=w.add(format!("{kind}('',#{c},{},.CURVE_3D.)",refs(branches.iter().map(|x|x.2))));
        }
        let entity=w.add(format!("EDGE_CURVE('',#{v0},#{v1},#{c},{})",flag(same)));
        step_edges.insert(*eid,entity);
    }
    let mut step_shells=Vec::new();
    for sid in &shell_ids {
        let shell=b.shells.iter().find(|s|s.id==*sid).ok_or("missing shell")?;
        let mut faces=Vec::new();
        for fid in &shell.faces {
            let f=b.faces.iter().find(|f|f.id==*fid).ok_or("missing face")?;
            let same=forward(f.orientation)? ^ (*sid!=g.outer);
            let mut bounds=Vec::new();
            for l in &face_loops[fid] {
                let oriented:Vec<_>=l.uses.iter().map(|(eid,o,_)| {
                    let e=step_edges[eid];Ok(w.add(format!("ORIENTED_EDGE('',*,*,#{e},{})",flag(forward(*o)?))))
                }).collect::<R<_>>()?;
                let loop_id=w.add(format!("EDGE_LOOP('',{})",refs(oriented)));
                let kind=if l.role==WireRole::Outer {"FACE_OUTER_BOUND"}else{"FACE_BOUND"};
                bounds.push(w.add(format!("{kind}('',#{loop_id},{})",flag(same))));
            }
            let surface=surfaces[fid];
            faces.push(w.add(format!("ADVANCED_FACE('',{},#{surface},{})",refs(bounds),flag(same))));
        }
        let kind=if sheet{"OPEN_SHELL"}else{"CLOSED_SHELL"};
        step_shells.push(w.add(format!("{kind}('',{})",refs(faces))));
    }
    let outer=step_shells[0];
    let solid=if sheet{w.add(format!("SHELL_BASED_SURFACE_MODEL('',(#{outer}))"))}
    else if step_shells.len()==1 {w.add(format!("MANIFOLD_SOLID_BREP('',#{outer})"))}
    else {
        let voids:Vec<_>=step_shells[1..].iter().map(|s|w.add(format!("ORIENTED_CLOSED_SHELL('',*,#{s},.F.)"))).collect();
        w.add(format!("BREP_WITH_VOIDS('',#{outer},{})",refs(voids)))
    };
    let length=w.add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
    let angle=w.add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))".into());
    let solid_angle=w.add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())".into());
    let unc=w.add(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{length},'distance_accuracy_value','')",number(tol)));
    let ctx=w.add(format!("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solid_angle})) REPRESENTATION_CONTEXT('',''))"));
    let app=w.add("APPLICATION_CONTEXT('automotive design')".into());
    w.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"));
    let prod_ctx=w.add(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
    let product=w.add(format!("PRODUCT('Drafton IR','Drafton IR','',(#{prod_ctx}))"));
    let formation=w.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
    let def_ctx=w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
    let pd=w.add(format!("PRODUCT_DEFINITION('design','',#{formation},#{def_ctx})"));
    let pds=w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
    let rep_kind=if sheet{"MANIFOLD_SURFACE_SHAPE_REPRESENTATION"}else{"ADVANCED_BREP_SHAPE_REPRESENTATION"};
    let rep=w.add(format!("{rep_kind}('',(#{solid}),#{ctx})"));
    w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})"));
    let mut file=String::from("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Drafton kernel-neutral B-Rep'),'2;1');\nFILE_NAME('recovery.step','',(''),(''),'Drafton','Drafton','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n");
    for (i,e) in w.entities.iter().enumerate(){file.push_str(&format!("#{}={};\n",i+1,e));}
    file.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    Ok((file,face_ids,edge_ids,vertex_ids))
}

pub(crate) fn read_region(file:&str)->R<Solid> {
    let mut solids=Solid::read_step(&mut std::io::Cursor::new(file.as_bytes()),Step::default())
        .map_err(|e|format!("OCCT STEP transfer failed: {e:?}"))?;
    if solids.len()!=1 {return Err(format!("expected one region solid, OCCT produced {}",solids.len()));}
    let solid=solids.pop().ok_or("empty OCCT result")?;
    if !solid.is_valid() || !solid.volume().is_finite() || solid.volume()<=0.0 {
        return Err("OCCT region failed BRepCheck or positive-volume validation".into());
    }
    Ok(solid)
}


/// Transfer a sheet with its original topology. STEP may return a single
/// face directly, which is wrapped into a shell without sewing or copying.
pub(crate) fn read_sheet(file:&str)->R<Shell>{
    let mut root=Shape::read_step(&mut std::io::Cursor::new(file.as_bytes()),Step::default())
        .map_err(|e|format!("OCCT STEP sheet transfer failed: {e:?}"))?;
    while root.kind()==ShapeKind::Compound{
        let mut children=root.children();
        if children.len()!=1{return Err("STEP sheet produced multiple root shapes".into());}
        root=children.pop().ok_or("empty STEP sheet compound")?;
    }
    let shell=match root.kind(){
        ShapeKind::Shell=>root.try_as_shell().map_err(|e|format!("STEP shell cast: {e:?}"))?,
        ShapeKind::Face=>{
            let face=root.try_as_face().map_err(|e|format!("STEP face cast: {e:?}"))?;
            Shape::wrap_face_as_shell(&face).map_err(|e|format!("STEP face wrapping: {e:?}"))?
        },
        _=>return Err("STEP sheet did not produce a shell or face".into()),
    };
    if !shell.is_valid(){return Err("STEP sheet failed BRepCheck".into());}
    Ok(shell)
}
