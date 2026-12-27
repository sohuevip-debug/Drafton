//! Native exact support inventory. No unreviewed trim or regularity claim.
use cad_ir::topology::{BRepFace,BRepTopology,SurfaceGeometry,TopologyId,BSplineSurface,Point3,ParameterRange};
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
        let nu=n.nu as usize;let nv=n.nv as usize;
        if nu==0||nv==0||nu>256||nv>256||nu*nv>16384||
            n.control_points.len()!=nu*nv||n.weights.len()!=nu*nv||
            n.control_points.iter().any(|p|!p.is_finite())||n.weights.iter().any(|w|!w.is_finite()||*w<=0.){return None}
        // Preserve the producer's native bounds and every pcurve control
        // hull before expanding periodic support. No fitting or approximation.
        for (j,r) in [n.u_trim,n.v_trim].into_iter().enumerate(){
            if !r[0].is_finite()||!r[1].is_finite()||r[0]>=r[1]{return None}
            ranges[j][0]=ranges[j][0].min(r[0]);ranges[j][1]=ranges[j][1].max(r[1]);
        }
        let poles=n.control_points.chunks_exact(nv).map(|r|r.iter().map(|p|Point3(p.to_array())).collect::<Vec<_>>()).collect::<Vec<_>>();
        let weights=n.weights.chunks_exact(nv).map(|r|r.to_vec()).collect::<Vec<_>>();
        let mut data=BSplineSurface{u_degree:u8::try_from(n.u_degree).ok()?,v_degree:u8::try_from(n.v_degree).ok()?,
            control_points:poles,weights,u_knots:n.u_knots,v_knots:n.v_knots,
            u_multiplicities:n.u_multiplicities.iter().map(|m|u32::try_from(*m)).collect::<Result<Vec<_>,_>>().ok()?,
            v_multiplicities:n.v_multiplicities.iter().map(|m|u32::try_from(*m)).collect::<Result<Vec<_>,_>>().ok()?,
            u_periodic:n.u_periodic,v_periodic:n.v_periodic,rational:true};
        if data.u_periodic||data.v_periodic{
            // Reuse CAD-IR's exact compact cyclic expansion; bound the
            // output size before entering the native geometry utility.
            let range=|j:usize,periodic:bool,k:&[f64],count:usize,degree:u8|->Option<Option<ParameterRange>>{
                if !periodic{return Some(None)}
                let period=*k.last()?-*k.first()?;
                let cycles=((ranges[j][1]-*k.first()?)/period).ceil()-((ranges[j][0]-*k.first()?)/period).floor();
                if !period.is_finite()||period<=0.||!cycles.is_finite()||cycles<1.||cycles>8.||
                    (cycles+2.)*count as f64+degree as f64+1.>256.{return None}
                Some(Some(ParameterRange{start:ranges[j][0],end:ranges[j][1]}))
            };
            let u=range(0,data.u_periodic,&data.u_knots,nu,data.u_degree)?;
            let v=range(1,data.v_periodic,&data.v_knots,nv,data.v_degree)?;
            data=data.expand_occt_compact(u,v).ok()?;
        }
        let rows=data.control_points.len();let cols=data.control_points.first()?.len();
        if rows>256||cols>256||rows*cols>16384{return None}
        let mult=|m:&[u32]|m.iter().map(|v|i32::try_from(*v)).collect::<Result<Vec<_>,_>>().ok();
        let poles=data.control_points.iter().map(|r|r.iter().map(|p|p.0).collect::<Vec<_>>()).collect::<Vec<_>>();
        json!({"kind":"nurbs","data":{"degree":[data.u_degree,data.v_degree],
            "knots":[expand(&data.u_knots,&mult(&data.u_multiplicities)?)?,expand(&data.v_knots,&mult(&data.v_multiplicities)?)?],
            "poles":poles,"weights":data.weights,"normal_derivative_bound":[0.,0.],"regularity_evidence":""}})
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
