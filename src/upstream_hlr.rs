//! Thin Haecceity HLR adapter. Visibility, contour tracing and exact curves are
//! provided by the pinned upstream kernel; we only map source IDs and units.
use std::collections::{BTreeMap, BTreeSet};
use cad_ir::topology::{BRepParameterFrames,BRepTopology, TopologyId};
use quiddity::kernel::hlr::{self, Class, Plane, Projected, ProjectionOrigin, View};
use crate::machining::legacy_quiddity::{
    build_haecceity_part_with_frames, BRepProjectedCurve, ProjectionCurveClass, ProjectionCurveId,
    ProjectionSource, ProjectionView,
};

pub(crate) type Views = Vec<(ProjectionView, Vec<BRepProjectedCurve>)>;

fn camera(kind: ProjectionView) -> Result<View,String> {
    if kind==ProjectionView::Custom {
        return Err("自定义视图方向需要显式提供相机方向".into());
    }
    let (direction,up)=kind.camera();
    View::new(direction,up).ok_or_else(||"Invalid Haecceity HLR camera".into())
}

fn map_curves(brep: &BRepTopology, original_edge_count:usize, view: ProjectionView, projected: Vec<(Projected,ProjectionOrigin)>)
    -> Result<Vec<BRepProjectedCurve>,String> {
    let mut ordinals = BTreeMap::<ProjectionSource,usize>::new();
    let mut out = Vec::with_capacity(projected.len());
    for (curve,origin) in projected {
        let source = match origin {
            ProjectionOrigin::Edge(index) if index<original_edge_count => ProjectionSource::Edge(brep.edges.get(index)
                .ok_or("Haecceity HLR edge origin outside source domain")?.id),
            ProjectionOrigin::Face(index) => ProjectionSource::Face(brep.faces.get(index)
                .ok_or("Haecceity HLR face origin outside source domain")?.id),
            _ => return Err("Unknown Haecceity projection origin".into()),
        };
        let class = match curve.class {
            Class::Sharp => ProjectionCurveClass::Sharp,
            Class::Smooth => ProjectionCurveClass::Smooth,
            Class::Outline => ProjectionCurveClass::Outline,
            _ => return Err("Unknown Haecceity HLR line class".into()),
        };
        if curve.points.len()<2 || curve.points.iter().flatten().any(|p|!p.is_finite()) {
            return Err(format!("Invalid Haecceity points for {source:?}"));
        }
        if let Some(exact)=&curve.exact{
            crate::drawing_engine::validate_native_exact(exact,&curve.points)
                .map_err(|e|format!("{e} for {source:?}"))?;
        }
        let segment_index=ordinals.entry(source).or_default();
        out.push(BRepProjectedCurve{
            id:ProjectionCurveId{view,source,segment_index:*segment_index},
            source, segment_index:*segment_index, visible:curve.visible,class,
            points:curve.points,exact:curve.exact,
        });
        *segment_index+=1;
    }
    Ok(out)
}

fn validate_part(brep:&BRepTopology,part:&quiddity::kernel::brep::Part) -> Result<(),String> {
    // build_haecceity_part constructs both arrays in source order; no traversal
    // or STEP round trip can renumber them. The namespace must be bijective.
    crate::step_upstream::validate_ordered_domain(brep,part)?;
    if brep.faces.iter().map(|f|f.id).collect::<BTreeSet<TopologyId>>().len()!=brep.faces.len()
        || brep.edges.iter().map(|e|e.id).collect::<BTreeSet<TopologyId>>().len()!=brep.edges.len() {
        return Err("Haecceity source identity mismatch".into());
    }
    // Upstream omits loose sheets when the Part contains solids. Do not silently
    // drop them; the OCCT compatibility backend can handle mixed geometry.
    if hlr::drawn_faces(part).len()!=part.faces.len() {
        return Err("Haecceity omits loose sheets in mixed solid/shell input".into());
    }
    Ok(())
}

pub(crate) fn project_views(brep:&BRepTopology,scale:f64,views:&[ProjectionView],frames:&BRepParameterFrames) -> Result<Views,String> {
    let built=build_haecceity_part_with_frames(brep,scale,frames)?;
    project_part_views(brep,&built.part,views,&built.diagnostics)
}

pub(crate) fn project_part_views(brep:&BRepTopology,part:&quiddity::kernel::brep::Part,views:&[ProjectionView],diagnostics:&[String])->Result<Views,String>{
    validate_part(brep,part)?;
    let mut result=Vec::with_capacity(views.len());
    for &view in views {
        let native=hlr::project_with_origin(part,&camera(view)?)
            .map_err(|e|format!("{} Haecceity HLR: {e}; input: {}",view.label(),diagnostics.join("; ")))?;
        let curves=map_curves(brep,part.edges.len(),view,native)?;
        if curves.is_empty() {return Err(format!("{} Haecceity returned no curves",view.label()));}
        result.push((view,curves));
    }
    Ok(result)
}

/// Project one view with an explicit camera direction supplied by the 3D
/// viewport. The result is tagged as `ProjectionView::Custom`.
pub(crate) fn project_part_custom_view(
    brep:&BRepTopology, part:&quiddity::kernel::brep::Part,
    toward:[f64;3], up:[f64;3],
) -> Result<Vec<BRepProjectedCurve>,String> {
    validate_part(brep,part)?;
    if toward.iter().chain(up.iter()).any(|v|!v.is_finite()) {
        return Err("自定义视图相机方向包含非有限值".into());
    }
    let camera=View::new(toward,up).ok_or("自定义视图相机方向无效")?;
    let native=hlr::project_with_origin(part,&camera)
        .map_err(|e|format!("当前视图 Haecceity HLR: {e}"))?;
    let curves=map_curves(brep,part.edges.len(),ProjectionView::Custom,native)?;
    if curves.is_empty(){return Err("当前视图 Haecceity 未返回曲线".into());}
    Ok(curves)
}

/// The plane origin is expressed in source units, the normal is dimensionless.
/// Contour points and projected exact intervals are in millimetres.
#[allow(dead_code)] // Retained for neutral-adapter regression tests.
pub(crate) fn project_section(brep:&BRepTopology,scale:f64,view:ProjectionView,
    origin:[f64;3],normal:[f64;3],frames:&BRepParameterFrames) -> Result<(Vec<BRepProjectedCurve>,Vec<Vec<[f64;3]>>),String> {
    let built=build_haecceity_part_with_frames(brep,scale,frames)?;
    project_part_section(brep,&built.part,scale,view,origin,normal)
}

pub(crate) fn project_part_section(brep:&BRepTopology,part:&quiddity::kernel::brep::Part,scale:f64,view:ProjectionView,
    origin:[f64;3],normal:[f64;3])->Result<(Vec<BRepProjectedCurve>,Vec<Vec<[f64;3]>>),String>{
    validate_part(brep,part)?;
    if origin.iter().chain(normal.iter()).any(|v|!v.is_finite()) {
        return Err("Invalid section plane".into());
    }
    let plane=Plane::new(origin.map(|v|v*scale),normal).ok_or("Invalid section plane normal")?;
    let curves=hlr::project_section_with_origin(part,&camera(view)?,&plane)
        .map_err(|e|format!("Haecceity section projection: {e}"))?;
    let contours=hlr::section(part,&plane).map_err(|e|format!("Haecceity section contours: {e}"))?;
    if contours.iter().flatten().flatten().any(|v|!v.is_finite()) {
        return Err("Haecceity section returned invalid contour points".into());
    }
    Ok((map_curves(brep,part.edges.len(),view,curves)?,contours))
}

/// Map original 3D section traces with the same upstream view as HLR.
pub(crate) fn section_view_points(view:ProjectionView,contours:&[Vec<[f64;3]>])->Result<Vec<Vec<[f64;2]>>,String>{
    let camera=camera(view)?;
    let points=contours.iter().map(|path|path.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
    if points.iter().flatten().flatten().any(|v|!v.is_finite()){return Err("Haecceity 剖切轮廓投影包含非有限值".into());}
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cube_projection_preserves_origins_and_exact_curves() {
        let solid=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::new(4.,6.,8.));
        let snap=crate::step_snapshot::extract(&solid).expect("source snapshot");
        let result=project_views(&snap.brep,1.0,&ProjectionView::ALL,&snap.frames).expect("Haecceity HLR");
        assert_eq!(result.len(),4);
        let reference=crate::drawing_engine::project_occt_views_with_source(
            &[solid],&[],&snap.edges,&snap.faces,1.0,&ProjectionView::ALL).expect("OCCT HLR baseline");
        assert_eq!(reference.len(), result.len());
        for ((v,curves),(ref_view,reference_curves)) in result.iter().zip(reference.iter()) {
            assert_eq!(v,ref_view);
            fn bounds(curves:&[BRepProjectedCurve])->[f64;2] {
                let mut lo=[f64::INFINITY;2];let mut hi=[f64::NEG_INFINITY;2];
                for p in curves.iter().flat_map(|c|c.points.iter()) {
                    for i in 0..2 {lo[i]=lo[i].min(p[i]);hi[i]=hi[i].max(p[i]);}
                }
                [hi[0]-lo[0],hi[1]-lo[1]]
            }
            let a=bounds(curves);let b=bounds(reference_curves);
            assert!((a[0]-b[0]).abs()<0.1 && (a[1]-b[1]).abs()<0.1,"{v:?}: {a:?} vs {b:?}");
        }
        for (_,curves) in result {
            assert!(!curves.is_empty());
            assert!(curves.iter().any(|c|c.exact.is_some()));
            for c in curves {
                match c.source {
                    ProjectionSource::Edge(id)=>assert!(snap.brep.edges.iter().any(|e|e.id==id)),
                    ProjectionSource::Face(id)=>assert!(snap.brep.faces.iter().any(|f|f.id==id)),
                }
            }
        }
        let (_,contours)=project_section(&snap.brep,1.0,ProjectionView::Front,
            [0.,3.,0.],[0.,-1.,0.],&snap.frames).expect("Haecceity section");
        assert!(!contours.is_empty());
    }
}
