//! P0 native hole migration slice.
//! A cylindrical face is only a candidate until opening, material-side and
//! bottom evidence is available. This module deliberately avoids classifying
//! every cylinder as a hole.
use serde_json::json;
use cad_ir::{GeometryId, topology::{BRepTopology, TopologyId}};
use crate::native_feature_document::{EvidenceStatus, FeatureDocument, FeatureRecord, RecognitionEvidence};
use crate::topology::brep_aag::{AnalyticSurface, BrepAag, SurfaceKind};

fn dot(a:[f64;3],b:[f64;3])->f64{a[0]*b[0]+a[1]*b[1]+a[2]*b[2]}
fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn norm(a:[f64;3])->f64{dot(a,a).sqrt()}
fn parallel(a:[f64;3],b:[f64;3])->bool{norm(cross(a,b))<=1e-7}
fn axis_distance(a_origin:[f64;3],a_axis:[f64;3],b_origin:[f64;3])->f64{norm(cross([b_origin[0]-a_origin[0],b_origin[1]-a_origin[1],b_origin[2]-a_origin[2]],a_axis))}
fn perpendicular(a:[f64;3],b:[f64;3])->bool{dot(a,b).abs()<=1e-7}

fn next_id(document:&FeatureDocument)->u64{document.features.iter().map(|f|f.id).max().unwrap_or(0)+1}

/// Publish conservative cylindrical-hole candidates and group coaxial segments.
/// A candidate remains Partial until a GeometryQuery can prove openings,
/// material side and bottom/through evidence.
pub(crate) fn publish_hole_candidates(geometry_id:GeometryId,brep:&BRepTopology,graph:&BrepAag,document:&mut FeatureDocument)->Result<(),String>{
    let cylinders=graph.nodes().iter().filter_map(|(id,attribute)|{
        if attribute.surface!=SurfaceKind::Cylinder{return None;}
        let Some(AnalyticSurface::Cylinder{origin,axis,radius})=attribute.analytic else{return None;};
        Some((*id,origin,axis,radius,attribute))
    }).collect::<Vec<_>>();
    let mut used=std::collections::BTreeSet::<TopologyId>::new();
    let mut id=next_id(document);
    for (face,origin,axis,radius,attribute) in cylinders.iter(){
        if used.contains(face){continue;}
        let mut members=Vec::new();
        for (other,other_origin,other_axis,other_radius,_) in cylinders.iter(){
            if parallel(*axis,*other_axis)&&axis_distance(*origin,*axis,*other_origin)<=1e-7{
                members.push(*other);used.insert(*other);
            }
        }
        members.sort_unstable();
        let edges=members.iter().flat_map(|member|graph.face_edges(*member).iter().copied()).collect::<std::collections::BTreeSet<_>>().into_iter().collect::<Vec<_>>();
        let adjacent=members.iter().flat_map(|member|graph.face_edges(*member).iter().flat_map(|edge|graph.edge_faces(*edge).iter().copied())).filter(|other|!members.contains(other)).collect::<std::collections::BTreeSet<_>>();
        let opening_rims=adjacent.iter().filter(|other|graph.nodes().get(other).is_some_and(|node|matches!(node.analytic,Some(AnalyticSurface::Plane{normal,..}) if perpendicular(normal,*axis)))).copied().collect::<Vec<_>>();
        let bottom_faces=adjacent.iter().filter(|other|graph.nodes().get(other).is_some_and(|node|matches!(node.analytic,Some(AnalyticSurface::Plane{normal,..}) if parallel(normal,*axis)))).copied().collect::<Vec<_>>();
        let countersink_faces=adjacent.iter().filter(|other|graph.nodes().get(other).is_some_and(|node|matches!(node.analytic,Some(AnalyticSurface::Cone{axis:cone_axis,..}) if parallel(cone_axis,*axis)))).copied().collect::<Vec<_>>();
        let mut radii=members.iter().filter_map(|member|graph.nodes().get(member).and_then(|node|match node.analytic{Some(AnalyticSurface::Cylinder{radius,..})=>Some(radius),_=>None})).collect::<Vec<_>>();
        radii.sort_by(f64::total_cmp);radii.dedup_by(|a,b|(*a-*b).abs()<=1e-7);
        let kind=if !countersink_faces.is_empty(){"countersink_candidate"}else if radii.len()>1&&opening_rims.len()>=1{"counterbore_candidate"}else if opening_rims.len()>=2&&bottom_faces.is_empty(){"through_hole_candidate"}else{"blind_or_open_hole_candidate"};
        // A cylinder without any boundary, bottom, or coaxial cone evidence is
        // treated as an external shaft/surface and is not published as a hole.
        if opening_rims.is_empty() && bottom_faces.is_empty() && countersink_faces.is_empty() { continue; }
        let status=if attribute.closed_solid{EvidenceStatus::Partial}else{EvidenceStatus::Unsupported};
        let shell_orientation_consistent=members.iter().all(|member|brep.shells.iter().filter(|shell|shell.faces.contains(member)).any(|shell|brep.shell_orientation_report(shell.id).is_some_and(|report|report.conflicting_edges.is_empty()&&report.unknown_edges.is_empty())));
        let material_side=members.iter().all(|member|brep.faces.iter().any(|face|face.id==*member&&matches!(face.orientation,cad_ir::topology::Orientation::Forward|cad_ir::topology::Orientation::Reversed)));
        document.features.push(FeatureRecord{
            id,geometry_id,solid_id:attribute.solids.first().copied(),family:"hole_candidate".into(),kind:kind.into(),faces:members.clone(),edges:edges.clone(),
            parameters:json!({"axis":axis,"origin":origin,"radius":radius,"radii":radii,"segment_count":members.len(),"opening_rim_faces":opening_rims.iter().map(|id|id.0).collect::<Vec<_>>(),"bottom_faces":bottom_faces.iter().map(|id|id.0).collect::<Vec<_>>(),"countersink_faces":countersink_faces.iter().map(|id|id.0).collect::<Vec<_>>(),"material_side":if shell_orientation_consistent{"shell_orientation_consistent"}else if material_side{"orientation_metadata_present"}else{"unknown"},"classification":"material_side_and_boundary_evidence_required","bottom":if bottom_faces.is_empty(){"unknown"}else{"candidate"}}),
            parent:None,children:Vec::new(),status,
            evidence:vec![RecognitionEvidence{rule:"native.hole.cylindrical_candidate".into(),detail:format!("圆柱面轴线、半径和同轴分段来自 AAG；孔口环={}、孔底候选={}、沉头锥面={}；壳体方向一致={}，Face方向元数据={}，仍保留候选状态",opening_rims.len(),bottom_faces.len(),countersink_faces.len(),shell_orientation_consistent,material_side),faces:members,edges}],
        });
        id+=1;
    }
    document.validate()
}

/// Group separate hole candidates with the same nominal radius. This is only
/// a pattern candidate until spacing, direction, count and missing-member
/// evidence are proven from their local frames.
pub(crate) fn publish_hole_pattern_candidates(geometry_id:GeometryId,document:&mut FeatureDocument)->Result<(),String>{
    let candidates=document.features.iter().filter(|feature|feature.family=="hole_candidate").cloned().collect::<Vec<_>>();
    let mut groups=std::collections::BTreeMap::<String,Vec<FeatureRecord>>::new();
    for feature in candidates {
        let radius=feature.parameters.get("radius").and_then(|value|value.as_f64());
        let Some(radius)=radius else{continue};
        let axis=feature.parameters.get("axis").and_then(|value|value.as_array()).and_then(|values|Some([values.first()?.as_f64()?,values.get(1)?.as_f64()?,values.get(2)?.as_f64()?]));
        let Some(axis)=axis else{continue};
        let axis_norm=(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]).sqrt();
        if !axis_norm.is_finite()||axis_norm<=1e-12{continue;}
        let axis=[axis[0]/axis_norm,axis[1]/axis_norm,axis[2]/axis_norm];
        groups.entry(format!("{}:{radius:.9}:{:.6}:{:.6}:{:.6}",feature.kind,axis[0].abs(),axis[1].abs(),axis[2].abs())).or_default().push(feature);
    }
    let mut id=next_id(document);
    for (key,members) in groups {
        if members.len()<2{continue;}
        let origins=members.iter().filter_map(|feature|feature.parameters.get("origin").and_then(|value|value.as_array()).and_then(|values|Some([values.first()?.as_f64()?,values.get(1)?.as_f64()?,values.get(2)?.as_f64()?]))).collect::<Vec<_>>();
        let distinct_origins=origins.iter().enumerate().any(|(index,origin)|origins.iter().skip(index+1).any(|other|((origin[0]-other[0]).powi(2)+(origin[1]-other[1]).powi(2)+(origin[2]-other[2]).powi(2)).sqrt()>1e-6));
        if !distinct_origins{continue;}
        let faces=members.iter().flat_map(|feature|feature.faces.iter().copied()).collect::<std::collections::BTreeSet<_>>().into_iter().collect::<Vec<_>>();
        let edges=members.iter().flat_map(|feature|feature.edges.iter().copied()).collect::<std::collections::BTreeSet<_>>().into_iter().collect::<Vec<_>>();
        let member_ids=members.iter().map(|feature|feature.id).collect::<Vec<_>>();
        document.features.push(FeatureRecord{id,geometry_id,solid_id:None,family:"hole_pattern_candidate".into(),kind:"unresolved_pattern".into(),faces:faces.clone(),edges:edges.clone(),parameters:json!({"group":key,"members":member_ids,"pattern":"parallel_axis_candidates","spacing_and_count":"not_proven"}),parent:None,children:members.iter().map(|feature|feature.id).collect(),status:EvidenceStatus::Ambiguous,evidence:vec![RecognitionEvidence{rule:"native.hole.pattern.group".into(),detail:"孔候选轴向一致且位置不同，但尚未证明线性/圆形阵列的间距、方向和完整成员集合".into(),faces,edges}]});
        id+=1;
    }
    document.validate()
}
