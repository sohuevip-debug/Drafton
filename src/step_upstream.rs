//! Original Haecceity STEP reader, with an independent OCCT-to-source identity
//! proof. No analytic carrier or recognizer is reconstructed from the snapshot.
use std::{collections::{BTreeMap,BTreeSet},path::Path,sync::Arc};
use cad_ir::{Document,GeometryId};
use cad_ir::topology::{BRepTopology,CurveGeometry,SurfaceGeometry,TopologyId};
use quiddity::kernel::{brep::Part,geom::{self,Curve,Surface},step::{StepFile,Placement},sampling::edge_interval};
use serde_json::{Value,json};
use crate::topology::brep_aag::BrepAag;

const NS:&str="drafton.step.identity-witness.v1";

pub(crate) fn reference(snapshot:&crate::step_snapshot::Snapshot)->Value {
    json!({"faces":snapshot.signatures,"edges":snapshot.edge_witnesses.iter()
        .map(|(id,points)|json!([id.0,points])).collect::<Vec<_>>(),
        // In native snapshot v4 the zero-witness flag is written only for
        // BRep_Tool::Degenerated, not for missing or failed curve sampling.
        "occt_pole_edge_ids":snapshot.edge_witnesses.iter().filter(|(_,points)|points.is_empty())
            .map(|(id,_)|id.0).collect::<Vec<_>>()})
}
/// XDE supplies independent world matrices for each occurrence of this
/// definition. The geometry snapshot remains in definition-local coordinates.
pub(crate) fn definition_reference(snapshot:&crate::step_snapshot::Snapshot,definition_id:usize,solid_index:usize,solid_count:usize,placements:&[cadrum::DMat4])->Value {
    let mut value=reference(snapshot);
    value["xde_definition_id"]=json!(definition_id);
    value["xde_solid_index"]=json!(solid_index);
    value["xde_solid_count"]=json!(solid_count);
    value["definition_placements"]=json!(placements.iter().map(|matrix|{
        let c=matrix.to_cols_array();
        [[c[0],c[4],c[8],c[12]],[c[1],c[5],c[9],c[13]],[c[2],c[6],c[10],c[14]]]
    }).collect::<Vec<_>>());
    value
}

// Compare an unordered multiset, not names or occurrence traversal order.
// Each upstream occurrence consumes one XDE occurrence, including duplicates.
fn placement_match(source:&[Placement],candidate:&[Placement])->bool {
    if source.is_empty()||source.len()!=candidate.len(){return false;}
    let mut used=vec![false;candidate.len()];
    for matrix in source {
        let found=candidate.iter().enumerate().position(|(i,other)|!used[i]&&
            (0..3).all(|r|(0..4).all(|c|{
                let a=matrix[r][c];let b=other[r][c];
                let tolerance=if c==3 {1e-5} else {1e-9};
                a.is_finite()&&b.is_finite()&&(a-b).abs()<=tolerance
            })));
        let Some(i)=found else{return false;};
        used[i]=true;
    }
    true
}

pub(crate) fn store_reference(document:&mut Document,id:GeometryId,reference:Value) {
    use cad_ir::attributes::{AttributeOwner,AttributeExactness,NativeAttribute,NativeAttributeSet,NativeValue};
    document.native_attributes.push(NativeAttributeSet{owner:AttributeOwner::Geometry(id),
        format:document.source.format.clone(),namespace:NS.into(),object_type:None,
        attributes:vec![NativeAttribute{name:"witness".into(),value:NativeValue::String(reference.to_string()),
            source:None,exactness:AttributeExactness::Derived}]});
}
pub(crate) fn document_reference(document:&Document,id:GeometryId)->Result<Value,String>{
    use cad_ir::attributes::{AttributeOwner,NativeValue};
    let mut entries=document.native_attributes.iter().filter(|s|s.owner==AttributeOwner::Geometry(id)&&s.namespace==NS);
    let set=entries.next().ok_or("STEP identity witness missing; reopen the source file")?;
    if entries.next().is_some() || set.format!=document.source.format {return Err("duplicate or invalid STEP identity witness".into());}
    let entry=set.attributes.iter().find(|a|a.name=="witness").ok_or("missing STEP identity witness value")?;
    let NativeValue::String(value)=&entry.value else{return Err("invalid STEP identity witness type".into());};
    serde_json::from_str(value).map_err(|e|e.to_string())
}

#[derive(Clone,Copy)]
enum Candidate {
    Local(usize),
    Placed { definition:usize, instance:usize, local_from:Option<Placement> },
}
pub(crate) struct StepEngine {
    file:StepFile,
    local:bool,
    candidates:Vec<Candidate>,
    cache:BTreeMap<usize,Result<Arc<Part>,String>>,
    // (definition_id, candidate index) -> placement multiset matched; avoids
    // re-running the O(n^2) placement comparison for every solid in a compound.
    placement_cache:BTreeMap<(u64,u64,usize),bool>,
    // A definition may hold multiple solids but must always resolve to the
    // same original product; different XDE definitions cannot claim it.
    definition_bindings:BTreeMap<u64,u64>,
    body_bindings:BTreeMap<(u64,u64),usize>,
}
pub(crate) struct MappedStep {
    pub part:Arc<Part>,
    // Physical Face/Edge prefix follows the original Part. Certified OCCT-only
    // pole edges are retained at the end for display and source incidence.
    pub brep:BRepTopology,
    pub graph:BrepAag,
    product_definition:Option<u64>,
    placements_verified:bool,
}
impl MappedStep {
    pub(crate) fn source_map(&self)->Value{
        json!({"product_definition":self.product_definition,"definition_placements_verified":self.placements_verified,"faces":self.brep.faces.iter().enumerate().map(|(i,f)|{
            let source=self.part.face_source(i);
            json!({"topology_id":f.id.0,"step_entity":source.map(|s|s.entity),"instance":source.map(|s|s.instance)})
        }).collect::<Vec<_>>(),"edges":self.brep.edges.iter().take(self.part.edges.len()).enumerate().map(|(i,e)|{
            let source=self.part.edge_source(i);
            json!({"topology_id":e.id.0,"step_entity":source.map(|s|s.entity),"instance":source.map(|s|s.instance)})
        }).collect::<Vec<_>>(),
        "original_step_edge_bijection":self.brep.edges.len()==self.part.edges.len(),
        "native_only_pole_edges":self.brep.edges.iter().skip(self.part.edges.len()).map(|e|json!({
            "topology_id":e.id.0,"incident_face_ids":self.graph.edge_faces(e.id).iter().map(|id|id.0).collect::<Vec<_>>(),
            "step_entity":null,"provenance":"OCCT degenerated edge; original singular boundary"
        })).collect::<Vec<_>>()})
    }
}
impl StepEngine {
    pub(crate) fn open(path:&Path,local:bool)->Result<Self,String>{
        let bytes=quiddity::kernel::step::decode_step_file_bytes(path,std::fs::read(path).map_err(|e|e.to_string())?)
            .map_err(|e|e.to_string())?;
        Self::from_bytes(&bytes,local)
    }
    fn from_bytes(bytes:&[u8],local:bool)->Result<Self,String>{
        let file=StepFile::read(bytes).map_err(|e|format!("Haecceity STEP: {e}"))?;
        let mut candidates=Vec::new();let mut seen=BTreeSet::new();
        for (i,def) in file.parts.iter().enumerate(){
            if local {
                if let Some(first)=def.placements.first(){
                    if first.instances.len()==1 {candidates.push(Candidate::Local(i));}
                    else {
                        for &instance in &first.instances {candidates.push(Candidate::Placed{definition:i,instance,local_from:Some(first.placement)});}
                    }
                }
            }else{
                for placement in &def.placements {for &instance in &placement.instances{
                    if seen.insert(instance){candidates.push(Candidate::Placed{definition:i,instance,local_from:None});}
                }}
            }
        }
        if candidates.is_empty(){return Err("Haecceity STEP contains no selectable bodies".into());}
        Ok(Self{file,local,candidates,cache:BTreeMap::new(),placement_cache:BTreeMap::new(),definition_bindings:BTreeMap::new(),body_bindings:BTreeMap::new()})
    }
    fn load(&mut self,i:usize)->Result<Arc<Part>,String>{
        if let Some(result)=self.cache.get(&i){return result.clone();}
        let result=(||{
            let part=match self.candidates[i] {
                Candidate::Local(index)=>self.file.part(index).map_err(|e|e.to_string())?,
                Candidate::Placed{instance,local_from:placement,..}=>{
                    let p=self.file.placed(&[instance]).map_err(|e|e.to_string())?;
                    if let Some(at)=placement{
                        // Inverse rigid placement; transformed() checks orthogonality
                        // and refuses reflections/scaling instead of guessing.
                        let mut inv=[[0.;4];3];
                        for i in 0..3{
                            for j in 0..3{inv[i][j]=at[j][i];}
                            inv[i][3]=-(0..3).map(|j|inv[i][j]*at[j][3]).sum::<f64>();
                        }
                        p.transformed(&inv).map_err(|e|e.to_string())?
                    }else{p}
                }
            };
            if part.solids.len()!=1{return Err("STEP candidate is not exactly one solid".into());}
            if !part.unresolved_faces().is_empty()||!part.unresolved_edges().is_empty(){
                return Err(format!("unresolved STEP entities: faces {:?}, edges {:?}",part.unresolved_faces(),part.unresolved_edges()));
            }
            Ok(Arc::new(part))
        })();
        self.cache.insert(i,result.clone());result
    }
    pub(crate) fn map(&mut self,brep:&BRepTopology,reference:&Value)->Result<MappedStep,String>{
        let placements=reference.get("definition_placements").map(|v|
            serde_json::from_value::<Vec<Placement>>(v.clone()).map_err(|e|format!("invalid XDE placement witness: {e}"))
        ).transpose()?;
        let definition_id=reference.get("xde_definition_id").map(|v|
            v.as_u64().ok_or("invalid XDE definition identity")).transpose()?;
        let body_index=reference.get("xde_solid_index").map(|v|v.as_u64().ok_or("invalid XDE solid index")).transpose()?;
        let body_count=reference.get("xde_solid_count").map(|v|v.as_u64().ok_or("invalid XDE solid count")).transpose()?;
        if placements.is_some()!=definition_id.is_some()||definition_id.is_some()!=body_index.is_some()
            ||body_index.is_some()!=body_count.is_some()||body_index.zip(body_count).is_some_and(|(i,n)|i>=n){
            return Err("incomplete or invalid XDE definition/body witness".into());
        }
        if placements.is_some()&&!self.local{return Err("definition-local placement witness used with world-space STEP engine".into());}
        if self.local&&placements.as_ref().is_some_and(Vec::is_empty){return Err("XDE definition has no occurrence placements".into());}
        let mut hits=Vec::new();let mut rejects=Vec::new();
        let mut placement_hits=0;
        for i in 0..self.candidates.len(){
            let index=match self.candidates[i]{
                Candidate::Local(index)=>index,
                Candidate::Placed{definition,..}=>definition,
            };
            let def=&self.file.parts[index];
            if let Some(expected)=&placements{
                // The cached verdict is only valid for the same witness placement
                // multiset; fold it into the key so a different/corrupt witness is
                // never answered from an earlier call's cache entry.
                let fingerprint=expected.iter()
                    .flat_map(|p|p.iter().flat_map(|row|row.iter()))
                    .fold(1469598103934665603u64,|h,v|(h^v.to_bits()).wrapping_mul(1099511628211));
                let key=(definition_id.unwrap_or(u64::MAX),fingerprint,i);
                let matched=if let Some(cached)=self.placement_cache.get(&key){*cached}else{
                    let actual=def.placements.iter().map(|p|p.placement).collect::<Vec<_>>();
                    let mut ok=placement_match(expected,&actual);
                    if ok{
                        if let Some(n)=body_count{
                            if def.placements.iter().any(|p|p.instances.len() as u64!=n){ok=false;}
                        }
                    }
                    self.placement_cache.insert(key,ok);
                    ok
                };
                if !matched{continue;}
            }
            placement_hits+=1;
            if matches!(self.candidates[i],Candidate::Local(_))&&
                (def.faces.len()!=brep.faces.len()||def.edges.len()>brep.edges.len()){continue;}
            let product_definition=def.product_definition;
            if let Some(id)=definition_id{
                if self.definition_bindings.get(&id).is_some_and(|bound|*bound!=product_definition)
                    || self.definition_bindings.iter().any(|(other,bound)|*other!=id&&*bound==product_definition){
                    continue;
                }
            }
            if let Some(key)=definition_id.zip(body_index){
                if self.body_bindings.get(&key).is_some_and(|bound|*bound!=i)
                    ||self.body_bindings.iter().any(|(other,bound)|*other!=key&&*bound==i){continue;}
            }
            match self.load(i).and_then(|part|align(brep,reference,part)){
                Ok(mut mapped)=>{
                    mapped.product_definition=Some(product_definition);
                    mapped.placements_verified=placements.is_some();
                    hits.push((i,mapped));
                },
                Err(error)=>{if rejects.len()<4{rejects.push(error);}}
            }
            if hits.len()>1{
                // A compound definition may hold coincident duplicate bodies (the same
                // geometry written twice). When every hit belongs to the same definition
                // and maps the identical snapshot topology onto geometrically identical
                // bodies, the choice is immaterial for the projection contract; any other
                // ambiguity is refused.
                let extent=brep_extent(brep);
                let def_of=|i:usize|match self.candidates[i]{Candidate::Local(d)|Candidate::Placed{definition:d,..}=>d};
                let (first_index,first)=&hits[0];
                let equivalent=hits.iter().skip(1).all(|(i,other)|
                    def_of(*i)==def_of(*first_index)&&coincident_mappings(first,other,extent));
                if !equivalent{return Err("multiple STEP bodies have the same identity evidence; refusing arbitrary assignment".into());}
                hits.truncate(1);
            }
        }
        let (candidate,mapped)=hits.pop().ok_or_else(||if placements.is_some()&&placement_hits==0{
            "no Haecceity definition has the same XDE occurrence-placement multiset".into()
        }else{format!("no independently aligned Haecceity STEP body: {}",rejects.join("; "))})?;
        if let (Some(id),Some(product))=(definition_id,mapped.product_definition){
            self.definition_bindings.insert(id,product);
        }
        if let Some(key)=definition_id.zip(body_index){self.body_bindings.insert(key,candidate);}
        Ok(mapped)
    }
}

fn surface_matches(s:&SurfaceGeometry,t:&Surface)->bool{
    matches!((s,t),
        (SurfaceGeometry::Plane{..},Surface::Plane{..})|
        (SurfaceGeometry::Cylinder{..},Surface::Cylinder{..})|
        (SurfaceGeometry::Cone{..},Surface::Cone{..})|
        (SurfaceGeometry::Sphere{..},Surface::Sphere{..})|
        (SurfaceGeometry::Torus{..},Surface::Torus{..})|
        (SurfaceGeometry::BSpline(_),Surface::Freeform{..})|
        (SurfaceGeometry::Other{..},_))
}
fn curve_matches(s:&CurveGeometry,t:&Curve)->bool{
    matches!((s,t),(CurveGeometry::Line{..},Curve::Line{..})|
        (CurveGeometry::Circle{..},Curve::Circle{..})|
        (CurveGeometry::Ellipse{..},Curve::Ellipse{..})|
        (CurveGeometry::BSpline(_),Curve::Nurbs(_))|
        (CurveGeometry::Other{..},_))
}
fn xyz(v:&Value)->Option<[f64;3]>{
    let a=v.as_array()?;if a.len()!=3{return None;}
    let p=[a[0].as_f64()?,a[1].as_f64()?,a[2].as_f64()?];
    p.iter().all(|x|x.is_finite()).then_some(p)
}
// The only permitted unmatched OCCT edge is an explicitly degenerated,
 // one-vertex, face-local pole of an original analytic spherical/conical face.
 // Verify using Haecceity's own inverse/singular-line/value queries and its
 // actual loop endpoints; no new singularity calculation or edge is invented.
// A freeform (NURBS) carrier may collapse a whole parameter boundary onto the
// pole point (a surface of revolution reaching its axis); that collapsed
// boundary is certified from the kernel's own parameterization and values.
fn pole_line(part:&Part,face:usize,point:[f64;3],tol:f64)->Option<(u8,f64)>{
    let f=part.faces.get(face)?;
    let near=|p|geom::dist(p,point)<=tol;
    let on_boundary=f.loops.iter().any(|lp|lp.vertex.is_some_and(|p|near(p))||
        lp.edges.iter().any(|&(i,_)|part.edges.get(i).is_some_and(|e|near(e.start)||near(e.end))));
    if !on_boundary{return None;}
    match &f.surface {
        Surface::Sphere{..}|Surface::Cone{..}=>{
            let (u,v)=f.surface.parameters(point,None)?;
            let line=f.surface.singular_v(v)?;
            if !line.is_finite()||!(geom::dist(point,f.surface.value(u,line))<=tol){return None;}
            Some((0,line))
        }
        Surface::Freeform{surface,..}=>{
            let (u,v)=f.surface.parameters(point,None)?;
            if !(geom::dist(point,f.surface.value(u,v))<=tol){return None;}
            let (u0,u1,v0,v1)=surface.domain();
            let su=(u1-u0).max(1e-12);let sv=(v1-v0).max(1e-12);
            let near_side=|t:f64,lo:f64,hi:f64,span:f64| (t-lo).abs()<=span*1e-6||(hi-t).abs()<=span*1e-6;
            let collapsed_v=|line:f64| (0..=4).all(|k|geom::dist(surface.value(u0+su*k as f64/4.0,line),point)<=tol);
            let collapsed_u=|line:f64| (0..=4).all(|k|geom::dist(surface.value(line,v0+sv*k as f64/4.0),point)<=tol);
            if near_side(v,v0,v1,sv){
                if (v-v0).abs()<=(v1-v).abs()&&collapsed_v(v0){return Some((0,v0));}
                if (v1-v).abs()<(v-v0).abs()&&collapsed_v(v1){return Some((0,v1));}
            }
            if near_side(u,u0,u1,su){
                if (u-u0).abs()<=(u1-u).abs()&&collapsed_u(u0){return Some((1,u0));}
                if (u1-u).abs()<(u-u0).abs()&&collapsed_u(u1){return Some((1,u1));}
            }
            None
        }
        _=>None,
    }
}
fn pole_shape(e:&cad_ir::topology::BRepEdge)->bool{
    e.is_closed&&e.is_topologically_degenerate()&&matches!(&e.curve,CurveGeometry::Other{..})
}

fn brep_extent(brep:&BRepTopology)->f64{
    let mut hi=1.0_f64;
    for v in &brep.vertices{for x in v.point.0{hi=hi.max(x.abs());}}
    hi
}
// Two independently read bodies are the same solid when, for every snapshot
// face and edge they both map, their carrier kinds and measured geometry
// agree; only used to accept coincident duplicate bodies of one definition.
fn coincident_mappings(a:&MappedStep,b:&MappedStep,extent:f64)->bool{
    if a.brep.faces.len()!=b.brep.faces.len()||a.brep.edges.len()!=b.brep.edges.len()||
        a.part.faces.len()!=b.part.faces.len()||a.part.edges.len()!=b.part.edges.len(){return false;}
    let center_tol=1e-6*extent;
    let b_faces:BTreeMap<_,_>=b.brep.faces.iter().enumerate().map(|(i,f)|(f.id,i)).collect();
    for (i,f) in a.brep.faces.iter().enumerate(){
        let Some(&j)=b_faces.get(&f.id)else{return false;};
        if std::mem::discriminant(&a.part.faces[i].surface)!=std::mem::discriminant(&b.part.faces[j].surface){return false;}
        let (Some(ma),Some(mb))=(a.part.face_moments(i),b.part.face_moments(j))else{return false;};
        if (ma.area-mb.area).abs()>ma.area.abs()*1e-6+1e-12||geom::dist(ma.centroid,mb.centroid)>center_tol{return false;}
    }
    let b_edges:BTreeMap<_,_>=b.brep.edges.iter().enumerate().map(|(i,e)|(e.id,i)).collect();
    for (i,e) in a.brep.edges.iter().enumerate(){
        let Some(&j)=b_edges.get(&e.id)else{return false;};
        if i>=a.part.edges.len(){continue;}
        let (ea,eb)=(&a.part.edges[i],&b.part.edges[j]);
        if std::mem::discriminant(&ea.curve)!=std::mem::discriminant(&eb.curve){return false;}
        let same=geom::dist(ea.start,eb.start)<=center_tol&&geom::dist(ea.end,eb.end)<=center_tol;
        let flipped=geom::dist(ea.start,eb.end)<=center_tol&&geom::dist(ea.end,eb.start)<=center_tol;
        if !(same||flipped){return false;}
    }
    true
}

/// Validate the ordered adapter domain again at recognition/HLR entry. A
/// neutral B-Rep conversion still requires exact equality. Only a sourced
/// original STEP Part may have a suffix of certified face-local pole edges.
pub(crate) fn validate_ordered_domain(brep:&BRepTopology,part:&Part)->Result<(),String>{
    if part.faces.len()!=brep.faces.len()||part.edges.len()>brep.edges.len(){
        return Err("Haecceity source identity count mismatch".into());
    }
    if part.edges.len()==brep.edges.len(){return Ok(());}
    if (0..part.faces.len()).any(|i|part.face_source(i).is_none())||
        (0..part.edges.len()).any(|i|part.edge_source(i).is_none()){
        return Err("only an original STEP Part may have native-only pole edges".into());
    }
    let graph=BrepAag::build(brep)?;
    let mut poles=BTreeSet::new();
    for e in brep.edges.iter().skip(part.edges.len()){
        if !pole_shape(e){return Err("unmapped physical OCCT edge".into());}
        let [face]=graph.edge_faces(e.id) else{return Err("OCCT pole edge is not face-local".into());};
        let i=graph.face_index(*face).ok_or("missing pole face")?;
        let vertex=graph.vertex(brep,e.vertices[0]).ok_or("missing pole vertex")?;
        let tol=(e.tolerance*8.).max(1e-5);
        let (axis,line)=pole_line(part,i,vertex.point.0,tol).ok_or("OCCT pole not present on original singular boundary")?;
        if !poles.insert((i,axis,line.to_bits())){return Err("duplicate native-only pole edge on original face".into());}
    }
    Ok(())
}

fn align(brep:&BRepTopology,reference:&Value,part:Arc<Part>)->Result<MappedStep,String>{
    if part.faces.len()!=brep.faces.len()||part.edges.len()>brep.edges.len(){
        return Err(format!("STEP topology count mismatch: OCCT F/E={}/{}; original F/E={}/{}",brep.faces.len(),brep.edges.len(),part.faces.len(),part.edges.len()));
    }
    // Original STEP identity is unique inside a placed instance. A repeated
    // source entity with a different instance is legitimate, but never a
    // repeated (entity, instance) pair within one arena.
    let verify_sources = |sources: Vec<Option<quiddity::kernel::brep::Source>>, kind: &str| {
        let mut seen = BTreeSet::new();
        for source in sources {
            let source = source.ok_or_else(|| format!("original STEP {kind} source missing"))?;
            if !seen.insert((source.entity, source.instance)) {
                return Err(format!("duplicate original STEP {kind} source ({}, {})",source.entity,source.instance));
            }
        }
        Ok::<(),String>(())
    };
    verify_sources((0..part.faces.len()).map(|i|part.face_source(i)).collect(),"Face")?;
    verify_sources((0..part.edges.len()).map(|i|part.edge_source(i)).collect(),"Edge")?;
    let graph=BrepAag::build(brep)?;
    let rows=reference["faces"].as_array().ok_or("missing independent face witnesses")?;
    let witnesses=reference["edges"].as_array().ok_or("missing independent edge witnesses")?;
    if rows.len()!=brep.faces.len()||witnesses.len()!=brep.edges.len(){return Err("incomplete STEP reference witnesses".into());}
    let mut rows_by_id=BTreeMap::new();
    for row in rows{
        let id=TopologyId(row["face_id"].as_u64().ok_or("invalid witness Face ID")?);
        if rows_by_id.insert(id,row).is_some(){return Err("duplicate witness Face ID".into());}
    }
    let mut edge_points=BTreeMap::new();
    for row in witnesses{
        let pair=row.as_array().filter(|p|p.len()==2).ok_or("invalid edge witness row")?;
        let id=TopologyId(pair[0].as_u64().ok_or("invalid witness Edge ID")?);
        let points=pair[1].as_array().ok_or("missing edge witness points")?.iter().map(|p|xyz(p).ok_or("invalid witness point")).collect::<Result<Vec<_>,_>>()?;
        if edge_points.insert(id,points).is_some(){return Err("duplicate witness Edge ID".into());}
    }
    let declared_poles=reference.get("occt_pole_edge_ids").map(|v|
        serde_json::from_value::<Vec<u64>>(v.clone()).map_err(|e|format!("invalid native pole evidence: {e}"))).transpose()?.unwrap_or_default();
    let pole_ids:BTreeSet<_>=declared_poles.iter().copied().map(TopologyId).collect();
    if pole_ids.len()!=declared_poles.len()||pole_ids.iter().any(|&id|
        !graph.edge(brep,id).is_some_and(pole_shape)||!edge_points.get(&id).is_some_and(Vec::is_empty)){
        return Err("invalid explicit OCCT degenerated edge evidence".into());
    }
    if part.edges.len()+pole_ids.len()!=brep.edges.len(){
        return Err(format!("physical STEP edge count mismatch: native={}, original={}, certified native pole edges={}",brep.edges.len(),part.edges.len(),pole_ids.len()));
    }
    // Use the original kernel's curve parameter/value/interval queries to
    // precompute independent OCCT-edge identity candidates. No edge carrier
    // or trimming curve is reconstructed. Face matching can then distinguish
    // equal areas/centroids by actual boundary geometry.
    let vertices:BTreeMap<_,_>=brep.vertices.iter().map(|v|(v.id,v.point.0)).collect();
    let mut edge_candidates=Vec::with_capacity(part.edges.len());
    for (edge_index,e) in part.edges.iter().enumerate(){
        let hits:BTreeSet<_>=brep.edges.iter().filter(|source|{
            let Some(points)=edge_points.get(&source.id)else{return false;};
            let Some(p)=source.vertices.first().and_then(|id|vertices.get(id))else{return false;};
            let Some(q)=source.vertices.last().and_then(|id|vertices.get(id))else{return false;};
            let tol=(source.tolerance*8.).max(1e-5);
            let near=|p,q|geom::dist(p,q)<=tol;
            if !curve_matches(&source.curve,&e.curve)||e.is_closed()!=source.is_closed
                || !(near(*p,e.start)&&near(*q,e.end)||near(*p,e.end)&&near(*q,e.start)){return false;}
            // A missing witness must never let a degenerate or other curve
            // match an unrelated analytic edge on the same endpoints.
            if points.len()!=3{return false;}
            let (a,b)=edge_interval(&e.curve,e.start,e.end,e.same_sense,e.is_closed());
            let (lo,hi)=(a.min(b),a.max(b));
            points.iter().all(|p|{
                let t=e.curve.parameter(*p);
                let in_trim=|t:f64| t.is_finite()&&t>=lo-1e-6&&t<=hi+1e-6&&near(*p,e.curve.value(t));
                in_trim(t)||e.curve.period().is_some_and(|period|{
                    let t=lo+(t-lo).rem_euclid(period);
                    in_trim(t)||in_trim(t-period)||in_trim(t+period)
                })
            })
        }).map(|e|e.id).collect();
        if hits.is_empty(){
            return Err(format!("STEP edge {} has no geometric identity candidates",edge_candidates.len()));
        }
        edge_candidates.push(hits);
    }
    let moments=(0..part.faces.len()).map(|i|part.face_moments(i).ok_or_else(||format!("Haecceity face {i} has no certified moments"))).collect::<Result<Vec<_>,_>>()?;
    let mut faces=Vec::new();let mut used=BTreeSet::new();
    for (i,f) in part.faces.iter().enumerate(){
        let m=&moments[i];
        let upstream_edges=part.face_edges(i);
        let mut matches=Vec::new();
        for source in brep.faces.iter(){
            let Some(row)=rows_by_id.get(&source.id)else{continue;};
            let Some(area)=row["area_mm2"].as_f64()else{continue;};
            let Some(center)=xyz(&row["center_mm"])else{continue;};
            let tol=(source.tolerance*8.).max(1e-5);
            // Face area and centroid come from two independent numerical
            // integrators (OCCT BRepGProp's adaptive quadrature and Haecceity's
            // certified moments). Their agreement is bounded by integration
            // accuracy, not by the B-Rep tolerance alone, so scale the moment
            // comparison with the face size while keeping the boundary-edge
            // identity proof exact.
            let area_tol=area.abs()*1e-3+tol*tol;
            let center_tol=tol.max(2e-3*area.max(0.).sqrt());
            let all_boundary=graph.face_edges(source.id);
            let boundary:Vec<_>=all_boundary.iter().copied().filter(|id|!pole_ids.contains(id)).collect();
            if !surface_matches(&source.surface,&f.surface){continue;}
            if boundary.len()!=upstream_edges.len(){continue;}
            if !((m.area-area).abs()<=area_tol&&geom::dist(m.centroid,center)<=center_tol){continue;}
            if !all_boundary.iter().filter(|id|pole_ids.contains(*id)).all(|&id|{
                let Some(edge)=graph.edge(brep,id)else{return false;};
                let Some(&point)=vertices.get(&edge.vertices[0])else{return false;};
                graph.edge_faces(id)==&[source.id]&&pole_line(&part,i,point,(edge.tolerance*8.).max(1e-5)).is_some()
            }){
                continue;
            }
            if !upstream_edges.iter().all(|&e|boundary.iter().any(|id|edge_candidates[e].contains(id))){continue;}
            if !boundary.iter().all(|id|upstream_edges.iter().any(|&e|edge_candidates[e].contains(id))){continue;}
            matches.push(source);
        }
        if matches.len()!=1{return Err(format!("STEP face {i} identity ambiguous or missing after boundary check ({} candidates)",matches.len()));}
        let source=matches[0];
        if !used.insert(source.id){return Err("duplicate mapped source Face".into());}
        faces.push((*source).clone());
    }
    let mut edges=Vec::new();used.clear();
    for (i,candidates) in edge_candidates.iter().enumerate(){
        let incident:BTreeSet<_>=part.edge_faces()[i].iter().map(|&f|faces[f].id).collect();
        let hits:Vec<_>=candidates.iter().filter(|&&id|
            graph.edge_faces(id).iter().copied().collect::<BTreeSet<_>>()==incident).collect();
        if hits.len()!=1{return Err(format!("STEP edge {i} identity ambiguous or missing after incidence check ({} candidates)",hits.len()));}
        let id=*hits[0];
        if !used.insert(id){return Err("duplicate mapped source Edge".into());}
        edges.push(graph.edge(brep,id).ok_or("mapped source Edge lookup failed")?.clone());
    }
    // Retain native pole topology without inventing a corresponding STEP
    // edge number or passing it to Quiddity/HLR as a physical curve.
    for &id in &pole_ids{
        edges.push(graph.edge(brep,id).ok_or("missing native pole edge")?.clone());
    }
    let mut ordered=brep.clone();ordered.faces=faces;ordered.edges=edges;
    validate_ordered_domain(&ordered,&part)?;
    let graph=BrepAag::build(&ordered)?;
    // Verify every source incidence against the now-ordered original Part.
    for (i,e) in ordered.edges.iter().take(part.edges.len()).enumerate(){
        let actual:BTreeSet<_>=part.edge_faces()[i].iter().map(|&j|ordered.faces[j].id).collect();
        if actual!=graph.edge_faces(e.id).iter().copied().collect(){return Err("STEP mapped incidence mismatch".into());}
    }
    Ok(MappedStep{part,brep:ordered,graph,product_definition:None,placements_verified:false})
}

#[cfg(test)]
mod tests {
    use super::*;
    use cadrum::{DVec3,Solid};
    use crate::machining::legacy_quiddity::ProjectionView;
    fn exercise(solid:Solid, expected_family:Option<&str>){
        exercise_with_unit(solid,expected_family,cadrum::Unit::Millimeter);
    }
    fn exercise_with_unit(solid:Solid, expected_family:Option<&str>,unit:cadrum::Unit){
        let mut bytes=Vec::new();
        Solid::write_step([&solid],&mut bytes,cadrum::Step{unit,..Default::default()}).expect("write original STEP fixture");
        // Take the independent OCCT snapshot from the very STEP file the upstream reader consumes.
        let assembly=Solid::read_step_assembly(&mut std::io::Cursor::new(&bytes)).expect("OCCT STEP");
        let snapshot=crate::step_snapshot::extract(&assembly.solids[0].1).expect("OCCT identity reference");
        let mut shuffled=snapshot.brep.clone();shuffled.faces.reverse();shuffled.edges.reverse();
        let mut engine=StepEngine::from_bytes(&bytes,false).expect("original STEP");
        let mapped=engine.map(&shuffled,&reference(&snapshot)).expect("non-ordinal identity map");
        assert_eq!(mapped.brep.faces.len(),snapshot.brep.faces.len());
        assert!(mapped.source_map()["faces"].as_array().unwrap().iter().all(|r|r["step_entity"].is_u64()));
        let views=crate::upstream_hlr::project_part_views(&mapped.brep,&mapped.part,&ProjectionView::ALL,&[]).unwrap();
        assert_eq!(views.len(),4);
        let recognition=crate::machining::legacy_quiddity::recognize_mapped_part(
            &mapped.brep,&mapped.graph,&mapped.part,1.0,vec![]).unwrap();
        assert_eq!(recognition.recognizer_failure_count,0,"{:?}",recognition.diagnostics);
        // Independent direct call to the original recognizer, no Drafton adapter.
        let direct=quiddity::evidence_with(&mapped.part,false,&quiddity::RecognitionOptions::default()).unwrap();
        crate::machining::legacy_quiddity::verify_evidence_inventory(&direct,&recognition,Some(&mapped.brep)).unwrap();
        if let Some(family)=expected_family {
            assert!(direct.features.iter().any(|f|f.family==family),"original Quiddity missed {family}");
            assert!(recognition.features.iter().any(|f|f.family==family),"Drafton dropped {family}");
        }
        if !recognition.features.is_empty(){
            let mut missing=recognition.clone();missing.features.pop();
            assert!(crate::machining::legacy_quiddity::verify_evidence_inventory(&direct,&missing,Some(&mapped.brep)).is_err());
            let mut changed=recognition.clone();changed.features[0].parameters=json!({"corrupt":true});
            assert!(crate::machining::legacy_quiddity::verify_evidence_inventory(&direct,&changed,Some(&mapped.brep)).is_err());
            let mut wrong_face=recognition.clone();wrong_face.features[0].defining_faces.push(TopologyId(u64::MAX));
            assert!(crate::machining::legacy_quiddity::verify_evidence_inventory(&direct,&wrong_face,Some(&mapped.brep)).is_err());
        }
        let mut bad=reference(&snapshot);
        if let Some(i)=bad["edges"].as_array().unwrap().iter().position(|r|
            r[1].as_array().is_some_and(|v|!v.is_empty())){
            bad["edges"][i][1]=json!([]);
            assert!(engine.map(&shuffled,&bad).is_err());
        }
        if mapped.brep.edges.len()>mapped.part.edges.len(){
            let report=mapped.source_map();
            assert_eq!(report["original_step_edge_bijection"],json!(false));
            assert!(report["native_only_pole_edges"].as_array().unwrap().iter().all(|e|e["step_entity"].is_null()));
            let mut unsupported=reference(&snapshot);
            unsupported["occt_pole_edge_ids"]=json!([]);
            assert!(engine.map(&shuffled,&unsupported).is_err());
            let mut altered=mapped.brep.clone();
            altered.edges.last_mut().unwrap().curve=CurveGeometry::Line{
                origin:cad_ir::topology::Point3([0.,0.,0.]),
                direction:cad_ir::topology::Direction3([1.,0.,0.])};
            assert!(validate_ordered_domain(&altered,&mapped.part).is_err());
        }
    }
    #[test]
    fn step_cube_original_reader_to_recognition_and_hlr(){
        exercise(Solid::cube(DVec3::ZERO,DVec3::new(3.,5.,8.)),None);
    }
    #[test]
    fn step_cylinder_original_reader_with_periodic_seam(){
        exercise(Solid::cylinder(4.,DVec3::new(0.,0.,12.)),None);
    }
    #[test]
    fn step_through_hole_preserves_original_recognition_and_face_ids(){
        let block=Solid::cube(DVec3::ZERO,DVec3::new(30.,24.,10.));
        let tool=Solid::cylinder(3.,DVec3::Z*14.).translate(DVec3::new(15.,12.,-2.));
        let drilled:Solid=(&block-&tool).build().expect("construct exact through hole");
        exercise(drilled,Some("holes"));
    }
    #[test]
    fn step_sphere_preserves_original_poles_without_fabricating_edges(){
        exercise(Solid::sphere(8.).translate(DVec3::new(11.,17.,23.)),None);
    }
    #[test]
    fn step_cone_apex_preserves_original_boundary(){
        exercise(Solid::cone(8.,0.,DVec3::Z*12.),None);
    }
    #[test]
    fn step_frustum_preserves_original_conic_face(){
        exercise(Solid::cone(8.,3.,DVec3::Z*12.),None);
    }
    #[test]
    fn step_torus_preserves_original_periodic_boundary(){
        exercise(Solid::torus(12.,4.,DVec3::Z),None);
    }
    #[test]
    fn step_inch_hole_keeps_original_mm_geometry(){
        let block=Solid::cube(DVec3::ZERO,DVec3::new(3.,2.4,1.));
        let tool=Solid::cylinder(0.3,DVec3::Z*1.4).translate(DVec3::new(1.5,1.2,-0.2));
        let drilled:Solid=(&block-&tool).build().expect("construct inch through hole");
        exercise_with_unit(drilled,Some("holes"),cadrum::Unit::Inch);
    }
    #[test]
    fn occurrence_multiset_rejects_missing_duplicate_and_changed_placements(){
        let a:Placement=[[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.]];
        let mut b=a;b[0][3]=20.;
        assert!(placement_match(&[a,b],&[b,a]));
        assert!(placement_match(&[a,a,b],&[b,a,a]));
        assert!(!placement_match(&[a,b],&[a,a]));
        assert!(!placement_match(&[a,b],&[a]));
        let mut changed=b;changed[1][1]=0.999;
        assert!(!placement_match(&[a,b],&[a,changed]));
    }
    #[test]
    fn original_step_distinguishes_identical_definitions_and_repeated_occurrences(){
        // Two independent solids with identical local geometry. Only their
        // occurrence placements distinguish their definition ownership.
        let first=Solid::cube(DVec3::ZERO,DVec3::new(3.,5.,8.));
        let second=Solid::cube(DVec3::ZERO,DVec3::new(3.,5.,8.));
        let bodies=[first.shallow().translate(DVec3::X*30.),
            first.shallow().translate(DVec3::Y*40.),
            second.shallow().translate(DVec3::Z*50.)];
        let mut bytes=Vec::new();
        Solid::write_step(&bodies,&mut bytes,cadrum::Step{assembly:cadrum::WriteAssembly::On,..Default::default()}).unwrap();
        let xde=Solid::read_step_assembly_instances(&mut std::io::Cursor::new(&bytes)).unwrap();
        assert_eq!(xde.definitions.len(),2,"fixture must retain two distinct definitions");
        let mut engine=StepEngine::from_bytes(&bytes,true).unwrap();
        let mut products=BTreeSet::new();
        let mut count=0;
        for definition in &xde.definitions{
            let placements=xde.nodes.iter().filter(|n|n.definition_id==Some(definition.id))
                .map(|n|n.transform).collect::<Vec<_>>();
            count+=placements.len();
            let snapshot=crate::step_snapshot::extract(&definition.solids[0]).unwrap();
            let witness=definition_reference(&snapshot,definition.id,0,definition.solids.len(),&placements);
            let mapped=engine.map(&snapshot.brep,&witness).expect("map distinct definition by placement and topology");
            assert!(mapped.placements_verified);
            assert!(products.insert(mapped.product_definition.unwrap()));
            let recognition=crate::machining::legacy_quiddity::recognize_mapped_part(
                &mapped.brep,&mapped.graph,&mapped.part,1.,vec![]).unwrap();
            assert_eq!(recognition.recognizer_failure_count,0,"{:?}",recognition.diagnostics);
            let mut wrong_owner=witness.clone();
            wrong_owner["xde_definition_id"]=json!(99999);
            assert!(engine.map(&snapshot.brep,&wrong_owner).is_err());
            let mut corrupt=witness;
            corrupt["definition_placements"][0][0][3]=json!(99999.);
            assert!(engine.map(&snapshot.brep,&corrupt).is_err());
        }
        assert_eq!(count,3);
        assert_eq!(products.len(),2);
    }
}
