//! Drafton-side source adapter for exchange v1. Install as a module in
//! Drafton, NOT in the Tolerance workspace. No parser or OCCT re-read.
//! Requires the already imported Document, ConsumedScene and canonical
//! ExactGeometryBundle from the same document revision.
use cad_ir::{Document,GeometryData,topology::SurfaceGeometry};
use cad_ir_consumer::{ConsumedScene,ConsumedModelRef};
use crate::exact_geometry::ExactGeometryBundle;
use serde_json::{json,Value};
use cadrum::{DVec3,SurfaceKind};
use std::collections::HashSet;
#[path = "tolerance_trim.rs"]
mod tolerance_trim;
#[path = "tolerance_parametric.rs"]
mod tolerance_parametric;
#[path = "tolerance_interference.rs"]
mod tolerance_interference;
pub use tolerance_interference::run_cli as run_interference_cli;

pub fn build_exchange(document_key:&str,doc:&Document,scene:&ConsumedScene,bundle:&ExactGeometryBundle)->Result<Value,String>{
    if document_key.trim().is_empty(){return Err("document revision key required".into())}
    let mut rows=Vec::new();
    let mut diagnostics=scene.diagnostics.clone();
    diagnostics.extend(bundle.notes.iter().cloned());
    let mut occurrence_keys=HashSet::new();
    for placed in &scene.exact_geometries {
        // Stable document-scoped instance key. Definitions are not instances.
        let key=match placed.identity {
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{key}/geometry/{}",placed.geometry_id.0);
        if !occurrence_keys.insert(key.clone()){return Err(format!("duplicate placed record {key}"))}
        if placed.viewport_model_index.and_then(|idx|scene.models.get(idx)).is_some_and(|model|model.suppressed){
            diagnostics.push(format!("{key}: suppressed occurrence skipped"));continue
        }
        let Some(entry)=bundle.entries.get(&placed.geometry_id) else {
            diagnostics.push(format!("{key}: exact geometry unavailable"));continue
        };
        if !entry.capabilities.exact_solid||!entry.capabilities.complete_topology||!entry.capabilities.face_identity_map||
            entry.capabilities.display_mesh_only {
            diagnostics.push(format!("{key}: exact solid/topology mapping unavailable"));continue
        }
        let Some(geometry)=doc.geometries.get(&placed.geometry_id) else {return Err(format!("{key}: missing geometry"))};
        let brep=match &geometry.data {
            GeometryData::BRep(brep)|GeometryData::Hybrid{brep,..}=>brep,
            _=>{diagnostics.push(format!("{key}: no canonical B-Rep descriptors"));continue}
        };
        if placed.unit_scale_to_mm!=Some(1.)||!tolerance_trim::rigid(&placed.world_transform.matrix){diagnostics.push(format!("{key}: native-mm rigid placement required"));continue}
        let [solid]=entry.solids.as_slice() else {diagnostics.push(format!("{key}: single exact solid required"));continue};
        let native_faces:std::collections::HashMap<_,_>=solid.iter_face().map(|f|(f.id(),f)).collect();
        let mut ids=HashSet::new();
        let mut faces=Vec::new();
        for face in &brep.faces {
            let Some(&occt_id)=entry.occt_face_ids.get(&face.id) else {return Err(format!("{key}: missing face witness {}",face.id.0))};
            if !ids.insert(occt_id){return Err(format!("{key}: ambiguous reverse face mapping"))}
            let Some(native)=native_faces.get(&occt_id) else {return Err(format!("{key}: missing mapped native face"))};
            let tol=face.tolerance;
            if !tol.is_finite()||tol<0.||tol>1e-4{diagnostics.push(format!("{key}/face/{}: invalid tolerance",face.id.0));continue}
            let tol=tol.max(1e-8);
            if matches!(&face.surface,SurfaceGeometry::Cone{..}|SurfaceGeometry::Sphere{..}|SurfaceGeometry::Torus{..}|SurfaceGeometry::BSpline(_)) {
                if !entry.capabilities.edge_identity_map {diagnostics.push(format!("{key}/face/{}: missing edge identity",face.id.0));continue}
                if let Some(candidate)=tolerance_parametric::candidate(face,brep,native,&entry.occt_edge_ids){
                    faces.push(json!({"topology_id":face.id.0,"occt_tshape_id":occt_id,"geometry_tolerance":face.tolerance,"surface":candidate}));
                }else{diagnostics.push(format!("{key}/face/{}: parametric native inventory unsupported",face.id.0));}
                continue;
            }
            let Some(surface)=native.surface() else{continue};
            if !surface.origin.is_finite(){continue}
            let Some(native_axis)=surface.axis_z.try_normalize() else{continue};
            let descriptor=match (&face.surface,surface.kind) {
                (SurfaceGeometry::Plane{origin,normal},SurfaceKind::Plane)=>{
                    let Some(n)=DVec3::from_array(normal.0).try_normalize() else{continue};
                    if native_axis.cross(n).length()>1e-10||(surface.origin-DVec3::from_array(origin.0)).dot(n).abs()>tol{None}
                    else{Some(json!({"kind":"plane","point":origin.0,"normal":normal.0}))}
                }
                (SurfaceGeometry::Cylinder{origin,axis,radius},SurfaceKind::Cylinder{radius:native_radius})=>{
                    let Some(n)=DVec3::from_array(axis.0).try_normalize() else{continue};
                    if native_axis.cross(n).length()>1e-10||(surface.origin-DVec3::from_array(origin.0)).cross(n).length()>tol||
                        !radius.is_finite()||*radius<=0.||!native_radius.is_finite()||(native_radius-radius).abs()>tol{None}
                    else{Some(json!({"kind":"cylinder","axis_point":origin.0,"axis":axis.0,"radius":radius}))}
                }
                _=>None,
            };
            let Some(surface)=descriptor else{diagnostics.push(format!("{key}/face/{}: unsupported or native support mismatch",face.id.0));continue};
            faces.push(json!({"topology_id":face.id.0,"occt_tshape_id":occt_id,"geometry_tolerance":face.tolerance,"surface":surface}));
        }
        rows.push(json!({"occurrence_key":key,"geometry_id":placed.geometry_id.0,
            "scale_to_mm":placed.unit_scale_to_mm,"world_from_local":placed.world_transform.matrix,
            "exact_solid":true,"complete_topology":true,"faces":faces}));
    }
    Ok(json!({"schema_version":1,"document_key":document_key,"producer":"Drafton canonical CAD-IR + verified exact bundle",
        "occurrences":rows,"diagnostics":diagnostics}))
}

/// Export already placed Drafton display triangles, not a new tessellator.
 /// Only mapped verified analytic face IDs may drive Tolerance selection.
pub fn build_display_mesh(document_key:&str,scene:&ConsumedScene,exchange:&Value)->Result<Value,String>{
    if scene.viewport_units!=cad_ir::UnitSystem::Millimeter{return Err("display mesh requires verified millimetre viewport units".into())}
    let mut by_model=std::collections::HashMap::new();
    for placed in &scene.exact_geometries{
        if let Some(i)=placed.viewport_model_index{
            if by_model.insert(i,placed).is_some(){return Err("ambiguous viewport model mapping".into())}
        }
    }
    let mut analytic=std::collections::HashMap::<(&str,u64),std::collections::HashMap<u64,u64>>::new();
    for occ in exchange["occurrences"].as_array().ok_or("invalid exchange occurrences")?{
        let key=occ["occurrence_key"].as_str().ok_or("missing occurrence key")?;
        let geometry=occ["geometry_id"].as_u64().ok_or("missing geometry id")?;
        let mut map=std::collections::HashMap::new();
        for face in occ["faces"].as_array().ok_or("missing exchange faces")?{
            // Legacy display validator accepts only faces in ValidatedScene.
            // Parametric candidates and reviewed patches are not in that catalog.
            if !matches!(face["surface"]["kind"].as_str(),Some("plane"|"cylinder")){continue}
            map.insert(face["occt_tshape_id"].as_u64().ok_or("missing native face id")?,face["topology_id"].as_u64().ok_or("missing topology id")?);
        }
        analytic.insert((key,geometry),map);
    }
    let mut parts=Vec::new();let mut diagnostics=Vec::new();let mut vertices=0usize;let mut triangles=0usize;let mut mapped=0usize;
    let mut keys=HashSet::new();
    for (i,model) in scene.models.iter().enumerate(){
        if model.suppressed||!model.visible{continue}
        let (owner,id)=match model.identity{
            ConsumedModelRef::Node{node_id,geometry_id,..}=>(format!("node/{}",node_id.0),geometry_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,geometry_id,..}=>(format!("occurrence/{}",occurrence_id.0),geometry_id.0),
        };
        let key=format!("{owner}/geometry/{id}");
        if !keys.insert(key.clone()){return Err(format!("duplicate display occurrence {key}"))}
        let m=&model.mesh;let count=m.indices.len()/3;
        if count==0{continue}
        if m.indices.len()%3!=0||m.vertices.iter().any(|p|!p.is_finite())||m.indices.iter().any(|&j|j>=m.vertices.len()){
            diagnostics.push(format!("{key}: invalid display triangle buffer"));continue
        }
        if vertices.saturating_add(m.vertices.len())>500_000||triangles.saturating_add(count)>250_000{
            diagnostics.push(format!("{key}: display export budget exceeded"));continue
        }
        let mapped_namespace=by_model.get(&i).is_some_and(|p|p.geometry_id.0==id&&p.viewport_uses_occt_face_ids&&!p.viewport_uses_source_mesh);
        let mapping=if mapped_namespace&&m.face_ids.len()==count{analytic.get(&(key.as_str(),id))}else{None};
        let face_ids:Vec<Option<u64>>=(0..count).map(|j|mapping.and_then(|map|map.get(&m.face_ids[j]).copied())).collect();
        mapped+=face_ids.iter().filter(|x|x.is_some()).count();
        let positions:Vec<_>=m.vertices.iter().map(|p|p.to_array()).collect();
        let indices:Vec<_>=m.indices.chunks_exact(3).map(|t|[t[0],t[1],t[2]]).collect();
        vertices+=positions.len();triangles+=indices.len();
        parts.push(json!({"occurrence_key":key,"geometry_id":id,"name":model.name,
            "vertices_mm":positions,"triangles":indices,"analytic_topology_ids":face_ids}));
    }
    Ok(json!({"schema_version":1,"document_key":document_key,"producer":"Drafton placed viewport mesh",
        "units":"mm","display_only":true,"vertex_count":vertices,"triangle_count":triangles,
        "mapped_triangle_count":mapped,"diagnostics":diagnostics,"parts":parts}))
}

/// Headless entry point for the existing canonical STEP import path. The caller
/// supplies a revision identifier; use the source file digest/PLM revision in
/// production. Refuse implicit overwrite of input or prior export.
pub fn run_cli(args:&[std::ffi::OsString])->Result<(),String>{
    if !(5..=8).contains(&args.len()) {return Err("usage: drafton --tolerance-export model.step output.json document-revision-key [planar-trim.json [cylinder-trim.json [display-mesh.json]]]".into())}
    let path=std::path::Path::new(&args[2]);
    let output=std::path::Path::new(&args[3]);
    let revision=args[4].to_str().ok_or("revision key must be UTF-8")?;
    if revision.trim().is_empty(){return Err("document revision key required".into())}
    if output.exists(){return Err(format!("output already exists: {}",output.display()))}
    let trim_output=args.get(5).map(std::path::Path::new);
    if trim_output.is_some_and(|p|p.exists()||p==output){return Err("trim output must be a separate new file".into())}
    let cylinder_output=args.get(6).map(std::path::Path::new);
    if cylinder_output.is_some_and(|p|p.exists()||p==output||Some(p)==trim_output){return Err("cylinder output must be a separate new file".into())}
    let mesh_output=args.get(7).map(std::path::Path::new);
    if mesh_output.is_some_and(|p|p.exists()||p==output||Some(p)==trim_output||Some(p)==cylinder_output){return Err("display output must be a separate new file".into())}
    let doc=crate::step_ir_import::import_step(path)?;
    let scene=cad_ir_consumer::consume(&doc).map_err(|errors|format!("consume failed: {errors:#?}"))?;
    let bundle=ExactGeometryBundle::build(&doc,&scene.exact_geometries);
    let value=build_exchange(revision,&doc,&scene,&bundle)?;
    let trim=if trim_output.is_some(){Some(tolerance_trim::build_planar_trim(revision,&doc,&scene,&bundle)?)}else{None};
    let cylinders=if cylinder_output.is_some(){Some(tolerance_trim::build_cylinder_trim(revision,&doc,&scene,&bundle)?)}else{None};
    let display=if mesh_output.is_some(){Some(build_display_mesh(revision,&scene,&value)?)}else{None};
    let file=std::fs::OpenOptions::new().write(true).create_new(true).open(output).map_err(|e|e.to_string())?;
    serde_json::to_writer_pretty(file,&value).map_err(|e|e.to_string())?;
    if let (Some(path),Some(trim))=(trim_output,trim){
        let file=std::fs::OpenOptions::new().write(true).create_new(true).open(path).map_err(|e|e.to_string())?;
        serde_json::to_writer_pretty(file,&trim).map_err(|e|e.to_string())?;
    }
    if let (Some(path),Some(cylinders))=(cylinder_output,cylinders){
        let file=std::fs::OpenOptions::new().write(true).create_new(true).open(path).map_err(|e|e.to_string())?;
        serde_json::to_writer_pretty(file,&cylinders).map_err(|e|e.to_string())?;
    }
    if let (Some(path),Some(display))=(mesh_output,display){
        let file=std::fs::OpenOptions::new().write(true).create_new(true).open(path).map_err(|e|e.to_string())?;
        serde_json::to_writer(file,&display).map_err(|e|e.to_string())?;
    }
    Ok(())
}
