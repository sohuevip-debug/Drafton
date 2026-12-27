//! Native exact support inventory. No unreviewed trim or regularity claim.
use cad_ir::topology::{BRepFace,BRepTopology,SurfaceGeometry,TopologyId};
use cadrum::{Face,Shape,ShapeKind,ShapeOrientation,SurfaceKind};
use serde_json::{json,Value};
use std::collections::{HashMap,HashSet};
fn expand(k:&[f64],m:&[i32])->Option<Vec<f64>>{
    if k.len()!=m.len()||k.len()>1024||!k.iter().all(|x|x.is_finite())||
        !k.windows(2).all(|w|w[0]<w[1])||!m.iter().all(|n|(1..=32).contains(n)){return None}
    Some(k.iter().zip(m).flat_map(|(x,n)|std::iter::repeat(*x).take(*n as usize)).collect())
}
pub fn candidate(face:&BRepFace,brep:&BRepTopology,native:&Face,ids:&HashMap<TopologyId,u64>)->Option<Value>{
    let shape=Shape::from_face(native);
    let orientation=match shape.orientation(){ShapeOrientation::Forward=>1,ShapeOrientation::Reversed=>-1,_=>return None};
    let wires=shape.children();
    if wires.is_empty()||wires.iter().any(|w|w.kind()!=ShapeKind::Wire){return None}
    let mut evidence=Vec::new();
    let mut native_ids=HashSet::new();
    let mut ranges=[[f64::INFINITY,f64::NEG_INFINITY];2];
    for ne in native.iter_edge(){
        if !native_ids.insert(ne.id()){continue}
        let mut matches=ids.iter().filter(|(_,id)|**id==ne.id());
        let (source,_)=matches.next()?;if matches.next().is_some(){return None}
        if !brep.edges.iter().any(|e|e.id==*source){return None}
        let topo=ne.topology_data();
        let mut curves=Vec::new();
        for pc in native.pcurves_for_edge(ne,2).ok()?{
            if !pc.first.is_finite()||!pc.last.is_finite()||!pc.basis_first.is_finite()||!pc.basis_last.is_finite()||
                pc.control_points.iter().any(|p|!p.is_finite())||
                pc.weights.iter().any(|w|!w.is_finite())||pc.knots.iter().any(|k|!k.is_finite())||
                pc.conic_coefficients.iter().any(|c|!c.is_finite()){return None}
            for p in &pc.control_points{
                for (j,x) in p.to_array().into_iter().enumerate(){
                    ranges[j][0]=ranges[j][0].min(x);ranges[j][1]=ranges[j][1].max(x);
                }
            }
            curves.push(json!({"rank":pc.index,"range":[pc.first,pc.last],"basis_range":[pc.basis_first,pc.basis_last],
                "reversed":pc.reversed,"degree":pc.degree,"periodic":pc.periodic,"rational":pc.rational,
                "nurbs_found":pc.nurbs_found,"poles":pc.control_points.iter().map(|p|p.to_array()).collect::<Vec<_>>(),
                "weights":pc.weights,"knots":pc.knots,"multiplicities":pc.multiplicities,"conic_coefficients":pc.conic_coefficients}));
        }
        if curves.is_empty(){return None}
        evidence.push(json!({"topology_id":source.0,"occt_tshape_id":ne.id(),"seam":ne.is_seam_on(native),
            "degenerated":topo.degenerated,"same_parameter":topo.same_parameter,"same_range":topo.same_range,"pcurves":curves}));
    }
    if evidence.is_empty(){return None}
    let surface=if let SurfaceGeometry::BSpline(_)=&face.surface {
        let n=native.nurbs_surface_data()?;
        if n.u_periodic||n.v_periodic{return None}
        let nu=n.nu as usize;let nv=n.nv as usize;
        if nu==0||nv==0||nu>256||nv>256||nu*nv>16384||
            n.control_points.len()!=nu*nv||n.weights.len()!=nu*nv||
            n.control_points.iter().any(|p|!p.is_finite())||n.weights.iter().any(|w|!w.is_finite()||*w<=0.){return None}
        ranges=[n.u_trim,n.v_trim];
        let poles=n.control_points.chunks_exact(nv).map(|r|r.iter().map(|p|p.to_array()).collect::<Vec<_>>()).collect::<Vec<_>>();
        let weights=n.weights.chunks_exact(nv).map(|r|r.to_vec()).collect::<Vec<_>>();
        json!({"kind":"nurbs","data":{"degree":[n.u_degree,n.v_degree],
            "knots":[expand(&n.u_knots,&n.u_multiplicities)?,expand(&n.v_knots,&n.v_multiplicities)?],
            "poles":poles,"weights":weights,"normal_derivative_bound":[0.,0.],"regularity_evidence":""}})
    }else{
        let s=native.surface()?;
        let o=s.origin.to_array();let z=s.axis_z.try_normalize()?;let x=s.axis_x.try_normalize()?;
        if !s.origin.is_finite()||z.dot(x).abs()>1e-10{return None}
        let axis=z.to_array();let x=x.to_array();
        let tol=face.tolerance.max(1e-8);
        match (&face.surface,s.kind){
            (SurfaceGeometry::Cone{semi_angle,..},SurfaceKind::Cone{radius,semi_angle:a}) if
                radius.is_finite()&&radius>=0.&&a.is_finite()&&(semi_angle.abs()-a.abs()).abs()<=1e-10=>
                json!({"kind":"cone","origin":o,"axis":axis,"x":x,"radius":radius,"semi_angle":a}),
            (SurfaceGeometry::Sphere{center,radius:r},SurfaceKind::Sphere{radius}) if
                radius.is_finite()&&radius>0.&&(r-radius).abs()<=tol&&s.origin.distance(cadrum::DVec3::from_array(center.0))<=tol=>
                json!({"kind":"sphere","origin":o,"axis":axis,"x":x,"radius":radius}),
            (SurfaceGeometry::Torus{center,axis:ir_axis,major_radius:mr,minor_radius:rr},SurfaceKind::Torus{major_radius,minor_radius}) if
                major_radius.is_finite()&&minor_radius.is_finite()&&major_radius>minor_radius&&minor_radius>0.&&
                (mr-major_radius).abs()<=tol&&(rr-minor_radius).abs()<=tol&&
                s.origin.distance(cadrum::DVec3::from_array(center.0))<=tol&&
                cadrum::DVec3::from_array(ir_axis.0).try_normalize()?.cross(z).length()<=1e-10=>
                json!({"kind":"torus","origin":o,"axis":axis,"x":x,"major":major_radius,"minor":minor_radius}),
            _=>return None,
        }
    };
    if !ranges.iter().all(|r|r[0].is_finite()&&r[1].is_finite()&&r[0]<r[1]){return None}
    Some(json!({"kind":"parametric_candidate","candidate":{"surface":surface,"native_u":ranges[0],"native_v":ranges[1],
        "orientation":orientation,"native_wire_count":wires.len(),"edges":evidence,
        "producer_evidence":"Drafton mapped native OCCT support and pcurve inventory; requires domain, parameter frame and regularity review"}}))
}
