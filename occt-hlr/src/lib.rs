#[cxx::bridge(namespace = "drafton_hlr")]
mod ffi {
    unsafe extern "C++" {
        include!("hlr.h");
        fn extract_single_solid_topology(payload: &[u8]) -> Result<Vec<f64>>;
        fn classify_solid_edges(payload: &[u8]) -> Result<Vec<u8>>;
        fn classify_shell_edges(payload: &[u8]) -> Result<Vec<u8>>;
        fn recognize_cylindrical_segments(payload: &[u8]) -> Result<Vec<f64>>;
        fn recognize_partial_bore_walls(payload: &[u8]) -> Result<Vec<f64>>;
        fn recognize_external_frusta(payload: &[u8]) -> Result<Vec<f64>>;
        fn recognize_round_recesses(payload: &[u8]) -> Result<Vec<f64>>;
        fn project_brep(
            solids_brep: &[u8],
            shells_brep: &[u8],
            dx: f64, dy: f64, dz: f64,
            ux: f64, uy: f64, uz: f64,
            chord_tolerance: f64,
            angular_tolerance: f64,
        ) -> Result<Vec<f64>>;
    }
}

/// Analytic recognition-only topology snapshot (versioned numeric protocol).
pub fn extract_single_solid_topology(payload:&[u8])->Result<Vec<f64>,String>{
    ffi::extract_single_solid_topology(payload).map_err(|e|e.to_string())
}

/// Per-solid unique edge traversal: 0 unknown, 1 convex, 2 concave, 3 smooth.
pub fn classify_solid_edges(payload: &[u8]) -> Result<Vec<u8>, String> {
    let result = ffi::classify_solid_edges(payload).map_err(|e| e.to_string())?;
    if result.iter().any(|&kind| kind > 3) { return Err("Invalid OCCT dihedral code".into()); }
    Ok(result)
}

/// Open shell: only verified G1 (3) or unknown (0); no material-side claims.
pub fn classify_shell_edges(payload: &[u8]) -> Result<Vec<u8>, String> {
    let result = ffi::classify_shell_edges(payload).map_err(|e| e.to_string())?;
    if result.iter().any(|&kind| kind != 0 && kind != 3) {
        return Err("Invalid OCCT shell dihedral code".into());
    }
    Ok(result)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CylindricalKind { BoreWall, ShaftWall }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CylinderEnd { Unknown, Open, FlatCap }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoreKind { Unresolved, Through, FlatBlind }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConicalEndKind { PointedBottom, WideningEntry }
#[derive(Clone, Copy, Debug)]
pub struct ConicalEnd {
    pub kind: ConicalEndKind,
    pub face_index: usize,
    pub length: f64,
    pub far_radius: f64,
    pub included_angle: f64,
}

#[derive(Clone, Debug)]
pub struct CylindricalSegment {
    pub face_index: usize,
    pub kind: CylindricalKind,
    pub radius: f64,
    pub length: f64,
    pub axis: [f64; 3],
    pub center: [f64; 3],
    pub tolerance: f64,
    pub ends: [CylinderEnd; 2],
    pub interior_clear: bool,
    pub cones: [Option<ConicalEnd>;2],
}

impl CylindricalSegment {
    pub fn bore_kind(&self) -> BoreKind {
        use CylinderEnd::*;
        if self.kind != CylindricalKind::BoreWall || !self.interior_clear { return BoreKind::Unresolved; }
        match self.ends {
            [Open, Open] => BoreKind::Through,
            [Open, FlatCap] | [FlatCap, Open] => BoreKind::FlatBlind,
            _ => BoreKind::Unresolved,
        }
    }
}

#[derive(Clone,Debug)]
pub struct PartialBoreWall{
    pub face_index:usize,pub radius:f64,pub axial_bounds_span:f64,pub angular_bounds_span:f64,
    pub axis:[f64;3],pub center:[f64;3],pub tolerance:f64,pub samples:usize,
}
pub fn recognize_partial_bore_walls(payload:&[u8])->Result<(usize,Vec<PartialBoreWall>),String>{
    let raw=ffi::recognize_partial_bore_walls(payload).map_err(|e|e.to_string())?;
    parse_partial_bore_walls(&raw)
}
fn parse_partial_bore_walls(raw:&[f64])->Result<(usize,Vec<PartialBoreWall>),String>{
    let Some((&count,body))=raw.split_first()else{return Err("Missing partial bore header".into());};
    if !count.is_finite()||count<0.||count.fract()!=0.||count>=usize::MAX as f64||body.len()%12!=0{
        return Err("Invalid partial bore header".into());
    }
    let mut seen=std::collections::BTreeSet::new();let mut out=Vec::new();
    for v in body.chunks_exact(12){
        if v.iter().any(|x|!x.is_finite())||v[0]<0.||v[0].fract()!=0.||v[0]>=count||
            v[1]<=0.||v[2]<=0.||v[3]<=0.||v[3]>std::f64::consts::TAU+1e-6||
            (v[4]*v[4]+v[5]*v[5]+v[6]*v[6]-1.).abs()>1e-6||v[10]<=0.||
            v[11].fract()!=0.||!(12.0..=81.0).contains(&v[11])||!seen.insert(v[0] as usize){
            return Err("Invalid partial bore evidence".into());
        }
        out.push(PartialBoreWall{face_index:v[0] as usize,radius:v[1],axial_bounds_span:v[2],
            angular_bounds_span:v[3],axis:[v[4],v[5],v[6]],center:[v[7],v[8],v[9]],
            tolerance:v[10],samples:v[11] as usize});
    }
    Ok((count as usize,out))
}

pub fn recognize_cylindrical_segments(payload: &[u8]) -> Result<(usize, Vec<CylindricalSegment>), String> {
    let raw = ffi::recognize_cylindrical_segments(payload).map_err(|e| e.to_string())?;
    let Some((&count, body)) = raw.split_first() else { return Err("Missing OCCT cylinder face count".into()) };
    if !count.is_finite() || count < 0.0 || count.fract() != 0.0 || count >= usize::MAX as f64
        || body.len() % 24 != 0 {
        return Err("Invalid OCCT cylinder record header".into());
    }
    let count = count as usize;
    let mut seen = std::collections::BTreeSet::new();
    let mut records = Vec::new();
    for r in body.chunks_exact(24) {
        if r.iter().any(|v| !v.is_finite()) || r[0] < 0.0 || r[0].fract() != 0.0
            || r[0] >= count as f64 || r[2] <= 0.0 || r[3] <= 0.0 || r[10] <= 0.0
            || ((r[4]*r[4]+r[5]*r[5]+r[6]*r[6])-1.0).abs() > 1.0e-6
            || !seen.insert(r[0] as usize) {
            return Err("Invalid OCCT cylinder source identity or geometry".into());
        }
        let kind = match r[1] { 1.0 => CylindricalKind::BoreWall, 2.0 => CylindricalKind::ShaftWall,
            _ => return Err("Invalid OCCT cylinder material-side code".into()) };
        fn parse_end(value: f64) -> Result<CylinderEnd,String> {
            match value {
                0.0 => Ok(CylinderEnd::Unknown), 1.0 => Ok(CylinderEnd::Open),
                2.0 => Ok(CylinderEnd::FlatCap), _ => Err("Invalid OCCT cylinder end code".into()),
            }
        }
        let ends=[parse_end(r[11])?,parse_end(r[12])?];
        if kind==CylindricalKind::ShaftWall && ends!=[CylinderEnd::Unknown;2] {
            return Err("Unexpected bore end on shaft wall".into());
        }
        let interior_clear=match r[13] { 0.0=>false, 1.0=>true, _=>return Err("Invalid OCCT cylinder clearance code".into()) };
        if (kind==CylindricalKind::ShaftWall && interior_clear) ||
            (!interior_clear && ends!=[CylinderEnd::Unknown;2]) {
            return Err("Inconsistent OCCT cylinder clearance and end evidence".into());
        }
        let mut cones=[None;2];
        for end in 0..2 {
            let q=&r[14+end*5..19+end*5];
            if q[0]==0.0 {
                if q[1..].iter().any(|&x|x!=0.0) {return Err("Nonempty unresolved cone record".into());}
                continue;
            }
            let cone_kind=match q[0] {1.0=>ConicalEndKind::PointedBottom,2.0=>ConicalEndKind::WideningEntry,
                _=>return Err("Invalid cone kind".into())};
            if !interior_clear || kind!=CylindricalKind::BoreWall || ends[end]!=CylinderEnd::Unknown
                || q[1]<0.0 || q[1].fract()!=0.0 || q[1]>=count as f64 || q[1]==r[0]
                || q[2]<=0.0 || q[4]<=0.0 || q[4]>=std::f64::consts::PI
                || (cone_kind==ConicalEndKind::PointedBottom && q[3]!=0.0)
                || (cone_kind==ConicalEndKind::WideningEntry && q[3]<=r[2]) {
                return Err("Invalid conical end geometry or source".into());
            }
            let slope=q[2]*(q[4]*0.5).tan();
            if !slope.is_finite() || (slope-(q[3]-r[2]).abs()).abs()>8.0*r[10].max(1.0e-7) {
                return Err("Conical end angle/radius/depth mismatch".into());
            }
            cones[end]=Some(ConicalEnd {kind:cone_kind,face_index:q[1] as usize,length:q[2],far_radius:q[3],included_angle:q[4]});
        }
        if cones[0].is_some() && cones[1].is_some() && cones[0].unwrap().face_index==cones[1].unwrap().face_index {
            return Err("Repeated conical end identity".into());
        }
        records.push(CylindricalSegment {
            face_index:r[0] as usize, kind, radius:r[2], length:r[3],
            axis:[r[4],r[5],r[6]], center:[r[7],r[8],r[9]], tolerance:r[10], ends, interior_clear, cones,
        });
    }
    Ok((count,records))
}

/// Complete exterior conical frustum; ends follow the native cone axis.
#[derive(Clone,Debug)]
pub struct ExternalFrustum {
    pub face_index:usize,
    pub radii:[f64;2],
    pub length:f64,
    pub axis:[f64;3],
    pub start:[f64;3],
    pub tolerance:f64,
    pub included_angle:f64,
}
impl ExternalFrustum {
    pub fn endpoint(&self,end:usize)->[f64;3] {
        std::array::from_fn(|i| self.start[i]+if end==0 {0.0}else{self.axis[i]*self.length})
    }
}
pub fn recognize_external_frusta(payload:&[u8])->Result<(usize,Vec<ExternalFrustum>),String> {
    let raw=ffi::recognize_external_frusta(payload).map_err(|e|e.to_string())?;
    let Some((&count,body))=raw.split_first() else{return Err("Missing frustum face count".into());};
    if !count.is_finite()||count<0.0||count.fract()!=0.0||count>=usize::MAX as f64||body.len()%12!=0{
        return Err("Invalid frustum record header".into());
    }
    let count=count as usize;
    let mut seen=std::collections::BTreeSet::new();
    let mut out=Vec::new();
    for r in body.chunks_exact(12) {
        if r.iter().any(|v|!v.is_finite())||r[0]<0.0||r[0].fract()!=0.0||r[0]>=count as f64||
            !seen.insert(r[0] as usize)||r[1]<=0.0||r[2]<=0.0||r[3]<=0.0||r[10]<=0.0||
            r[11]<=0.0||r[11]>=std::f64::consts::PI||
            (r[4]*r[4]+r[5]*r[5]+r[6]*r[6]-1.0).abs()>1.0e-6||
            (r[1]-r[2]).abs()<=r[10]*8.0||
            ((r[1]-r[2]).abs()-r[3]*(r[11]*0.5).tan()).abs()>r[10]*8.0 {
            return Err("Invalid frustum source or geometry".into());
        }
        out.push(ExternalFrustum{face_index:r[0] as usize,radii:[r[1],r[2]],length:r[3],
            axis:[r[4],r[5],r[6]],start:[r[7],r[8],r[9]],tolerance:r[10],included_angle:r[11]});
    }
    Ok((count,out))
}

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum RoundRecessSide { External, Internal }

#[derive(Clone,Debug)]
pub struct RoundRecess {
    pub side:RoundRecessSide,
    pub face_index:usize,
    pub major_radius:f64,
    pub minor_radius:f64,
    pub flank_radius:f64,
    pub root_radius:f64,
    pub width:f64,
    pub axis:[f64;3],
    pub center:[f64;3],
    pub tolerance:f64,
}
impl RoundRecess {
    pub fn depth(&self)->f64{(self.root_radius-self.flank_radius).abs()}
    pub fn endpoint(&self,end:usize)->[f64;3]{
        let sign=if end==0{-0.5}else{0.5};
        std::array::from_fn(|i|self.center[i]+sign*self.width*self.axis[i])
    }
}
pub fn recognize_round_recesses(payload:&[u8])->Result<(usize,Vec<RoundRecess>),String>{
    let raw=ffi::recognize_round_recesses(payload).map_err(|e|e.to_string())?;
    decode_round_recesses(&raw)
}
fn decode_round_recesses(raw:&[f64])->Result<(usize,Vec<RoundRecess>),String>{
    let Some((&count,body))=raw.split_first()else{return Err("Missing round recess face count".into());};
    if !count.is_finite()||count<0.0||count.fract()!=0.0||count>=usize::MAX as f64||body.len()%14!=0{
        return Err("Invalid round recess header".into());
    }
    let count=count as usize;
    let mut seen=std::collections::BTreeSet::new();let mut out=Vec::new();
    for r in body.chunks_exact(14){
        let tol=r[12];
        let side=match r[13]{
            1.0=>RoundRecessSide::External,2.0=>RoundRecessSide::Internal,
            _=>return Err("Invalid round recess material side".into()),
        };
        let radial_ok=match side{
            RoundRecessSide::External=>r[3]-r[4]>tol*100.0&&r[3]<=r[1]+tol*4.0&&
                (r[1]-r[2]-r[4]).abs()<=tol*4.0,
            RoundRecessSide::Internal=>r[4]-r[3]>tol*100.0&&r[3]>=r[1]-tol*4.0&&
                (r[1]+r[2]-r[4]).abs()<=tol*4.0,
        };
        if r.iter().any(|v|!v.is_finite())||r[0]<0.0||r[0].fract()!=0.0||r[0]>=count as f64||
            !seen.insert(r[0] as usize)||tol<=0.0||r[1]<=r[2]||r[2]<=0.0||r[4]<=0.0||
            !radial_ok||r[3]<=0.0||r[5]<=tol*200.0||r[5]*0.5>r[2]+tol*4.0||
            ((r[3]-r[1]).hypot(r[5]*0.5)-r[2]).abs()>tol*4.0||
            (r[6]*r[6]+r[7]*r[7]+r[8]*r[8]-1.0).abs()>1.0e-6{
            return Err("Invalid round recess geometry or source".into());
        }
        out.push(RoundRecess{side,face_index:r[0] as usize,major_radius:r[1],minor_radius:r[2],
            flank_radius:r[3],root_radius:r[4],width:r[5],axis:[r[6],r[7],r[8]],
            center:[r[9],r[10],r[11]],tolerance:tol});
    }
    Ok((count,out))
}

/// One exact OCCT HLR curve. Source indices refer to the unique source-edge
/// and source-face traversal orders returned by Cadrum for the same B-Rep.
#[derive(Clone, Debug)]
pub struct Curve {
    pub source_kind: SourceKind,
    pub source_index: usize,
    pub class: CurveClass,
    pub points: Vec<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceKind { Edge, Face }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurveClass {
    VisibleSharp,
    HiddenSharp,
    VisibleSmooth,
    HiddenSmooth,
    VisibleOutline,
    HiddenOutline,
    VisibleSewn,
    HiddenSewn,
}

pub struct Projection {
    pub source_edge_count: usize,
    pub source_face_count: usize,
    pub curves: Vec<Curve>,
}

pub fn project(
    solids_brep: &[u8],
    shells_brep: &[u8],
    direction: [f64; 3],
    up: [f64; 3],
    chord_tolerance: f64,
    angular_tolerance: f64,
) -> Result<Projection, String> {
    if solids_brep.is_empty() && shells_brep.is_empty() {
        return Err("OCCT HLR received no solid or shell B-Rep payload".into());
    }
    if !direction.iter().chain(up.iter()).all(|v| v.is_finite()) {
        return Err("OCCT HLR camera vectors must be finite".into());
    }
    if !chord_tolerance.is_finite() || chord_tolerance <= 0.0
        || !angular_tolerance.is_finite() || angular_tolerance <= 0.0 {
        return Err("OCCT HLR approximation tolerances must be positive and finite".into());
    }
    let raw = ffi::project_brep(
        solids_brep, shells_brep, direction[0], direction[1], direction[2],
        up[0], up[1], up[2], chord_tolerance, angular_tolerance,
    ).map_err(|e| e.to_string())?;
    if raw.len() < 3 || raw[0] != -1.0 {
        return Err("OCCT HLR returned no source-topology count header".into());
    }
    if !raw[1].is_finite() || !raw[2].is_finite()
        || raw[1] < 0.0 || raw[2] < 0.0
        || raw[1].fract() != 0.0 || raw[2].fract() != 0.0
        || raw[1] > usize::MAX as f64 || raw[2] > usize::MAX as f64 {
        return Err("OCCT HLR returned invalid source-topology counts".into());
    }
    let source_edge_count = raw[1] as usize;
    let source_face_count = raw[2] as usize;
    let mut curves = Vec::new();
    let mut cursor = 3usize;
    while cursor < raw.len() {
        if raw.len() - cursor < 4 { return Err("OCCT HLR returned a truncated curve header".into()); }
        let kind_value = raw[cursor]; cursor += 1;
        let source_index_value = raw[cursor]; cursor += 1;
        let class_value = raw[cursor]; cursor += 1;
        let count_value = raw[cursor]; cursor += 1;
        if !kind_value.is_finite() || kind_value.fract() != 0.0 || !(0.0..=1.0).contains(&kind_value)
            || !source_index_value.is_finite() || source_index_value < 0.0
            || source_index_value.fract() != 0.0 || source_index_value > usize::MAX as f64
            || !class_value.is_finite() || class_value.fract() != 0.0
            || !(0.0..=7.0).contains(&class_value)
            || !count_value.is_finite() || count_value < 2.0
            || count_value.fract() != 0.0 || count_value > usize::MAX as f64
        {
            return Err("OCCT HLR returned invalid source identity or point count".into());
        }
        let kind = kind_value as u8;
        let source_index = source_index_value as usize;
        let class = match class_value as u8 {
            0 => CurveClass::VisibleSharp,
            1 => CurveClass::HiddenSharp,
            2 => CurveClass::VisibleSmooth,
            3 => CurveClass::HiddenSmooth,
            4 => CurveClass::VisibleOutline,
            5 => CurveClass::HiddenOutline,
            6 => CurveClass::VisibleSewn,
            7 => CurveClass::HiddenSewn,
            value => return Err(format!("OCCT HLR returned unknown curve class {value}")),
        };
        let count = count_value as usize;
        let source_limit = if kind == 0 { source_edge_count } else { source_face_count };
        if source_index >= source_limit || count > (raw.len() - cursor) / 2 {
            return Err("OCCT HLR returned out-of-range source index or truncated point data".into());
        }
        let mut points = Vec::with_capacity(count);
        for pair in raw[cursor..cursor + count * 2].chunks_exact(2) {
            if !pair[0].is_finite() || !pair[1].is_finite() {
                return Err("OCCT HLR returned non-finite projected coordinates".into());
            }
            points.push([pair[0], pair[1]]);
        }
        cursor += count * 2;
        curves.push(Curve {
            source_kind: if kind == 0 { SourceKind::Edge } else { SourceKind::Face },
            source_index, class, points,
        });
    }
    Ok(Projection { source_edge_count, source_face_count, curves })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn project_solids(solids: &[cadrum::Solid]) -> Projection {
        let mut payload = Vec::new();
        cadrum::Solid::write_brep(solids.iter(), &mut payload).unwrap();
        project(
            &payload,
            &[],
            [1.0, 1.0, 1.0],
            [0.0, 0.0, 1.0],
            0.01,
            0.05,
        ).expect("native OCCT HLR fixture should project")
    }

    #[test]
    fn open_shell_does_not_claim_material_side() {
        let cube = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0));
        let shell = cadrum::Shell::sew(cube.iter_face().take(5), 1.0e-7).unwrap();
        let mut payload = Vec::new();
        cadrum::Shell::write_brep([&shell], &mut payload).unwrap();
        let kinds = classify_shell_edges(&payload).unwrap();
        assert_eq!(kinds.len(), 12);
        assert!(kinds.iter().all(|&kind| kind == 0));
    }

    #[test]
    fn open_fillet_shell_retains_smooth_edges() {
        let cube = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0));
        let rounded = cube.fillet_edges(1.0, cube.iter_edge()).expect("fillet fixture");
        let count = rounded.iter_face().count();
        assert!(count > 2);
        let shell = cadrum::Shell::sew(rounded.iter_face().take(count - 1), 1.0e-7).unwrap();
        let mut payload = Vec::new();
        cadrum::Shell::write_brep([&shell], &mut payload).unwrap();
        let kinds = classify_shell_edges(&payload).unwrap();
        assert!(kinds.contains(&3), "smooth boundaries: {kinds:?}");
        assert!(kinds.iter().all(|&kind| kind == 0 || kind == 3));
    }

    #[test]
    fn native_cylinder_recognizes_outer_wall() {
        let solid = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 12.0);
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&solid], &mut payload).unwrap();
        let (faces, segments) = recognize_cylindrical_segments(&payload).unwrap();
        assert_eq!(faces, solid.iter_face().count());
        assert_eq!(segments.len(), 1, "{segments:?}");
        assert_eq!(segments[0].kind, CylindricalKind::ShaftWall);
        assert!((segments[0].radius - 3.0).abs() < 1.0e-6);
        assert!((segments[0].length - 12.0).abs() < 1.0e-6);
    }

    #[test]
    fn native_cylinder_recognizes_bore_wall_not_a_shaft() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 24.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, -2.0));
        let part = (&block - &cutter).build().expect("through-hole fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&part], &mut payload).unwrap();
        let (_, segments) = recognize_cylindrical_segments(&payload).unwrap();
        assert_eq!(segments.len(), 1, "{segments:?}");
        assert_eq!(segments[0].kind, CylindricalKind::BoreWall);
        assert!((segments[0].radius - 3.0).abs() < 1.0e-6);
        assert!((segments[0].length - 20.0).abs() < 1.0e-6);
        assert_eq!(segments[0].bore_kind(), BoreKind::Through);
    }

    #[test]
    fn native_cylinder_blind_bore_remains_wall_evidence() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 12.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, 10.0));
        let part = (&block - &cutter).build().expect("blind bore fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&part], &mut payload).unwrap();
        let (_, segments) = recognize_cylindrical_segments(&payload).unwrap();
        assert_eq!(segments.len(), 1, "{segments:?}");
        assert_eq!(segments[0].kind, CylindricalKind::BoreWall);
        assert!((segments[0].length - 10.0).abs() < 1.0e-6);
        assert_eq!(segments[0].bore_kind(), BoreKind::FlatBlind);
    }

    #[test]
    fn enclosed_cylindrical_void_is_not_an_accessible_hole() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 8.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, 6.0));
        let part = (&block - &cutter).build().expect("enclosed void fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&part], &mut payload).unwrap();
        let (_,segments)=recognize_cylindrical_segments(&payload).unwrap();
        assert_eq!(segments.len(),1,"{segments:?}");
        assert_eq!(segments[0].kind,CylindricalKind::BoreWall);
        assert_eq!(segments[0].bore_kind(),BoreKind::Unresolved);
    }

    #[test]
    fn counterbore_segments_are_not_independent_simple_holes() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        let drill = cadrum::Solid::cylinder(2.0, cadrum::DVec3::Z * 24.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, -2.0));
        let counterbore = cadrum::Solid::cylinder(4.0, cadrum::DVec3::Z * 6.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, 16.0));
        let drilled=(&block - &drill).build().expect("drill fixture");
        let part=(&drilled - &counterbore).build().expect("counterbore fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&part], &mut payload).unwrap();
        let (_,segments)=recognize_cylindrical_segments(&payload).unwrap();
        assert_eq!(segments.len(),2,"{segments:?}");
        assert!(segments.iter().all(|s|s.bore_kind()==BoreKind::Unresolved),"{segments:?}");
    }

    #[test]
    fn partial_bore_parser_rejects_bad_sample_counts_and_source_ids() {
        let row=[1.,3.,20.,std::f64::consts::PI,0.,0.,1.,10.,10.,10.,1e-7,24.];
        let mut raw=vec![2.];raw.extend(row);
        let (n,walls)=parse_partial_bore_walls(&raw).unwrap();
        assert_eq!(n,2);assert_eq!(walls.len(),1);assert_eq!(walls[0].face_index,1);
        assert_eq!(walls[0].samples,24);
        let mut bad=raw.clone();bad[12]=11.;assert!(parse_partial_bore_walls(&bad).is_err());
        let mut bad=raw.clone();bad[5]=2.;assert!(parse_partial_bore_walls(&bad).is_err());
        let mut bad=raw.clone();bad[1]=2.;assert!(parse_partial_bore_walls(&bad).is_err());
        let mut bad=raw.clone();bad.extend(row);assert!(parse_partial_bore_walls(&bad).is_err());
        assert!(parse_partial_bore_walls(&raw[..12]).is_err());
    }

    #[test]
    fn partial_bore_native_cross_cut_keeps_observed_walls_without_full_bores() {
        let block=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::splat(20.0));
        let a=cadrum::Solid::cylinder(3.0,cadrum::DVec3::Z*24.0)
            .translate(cadrum::DVec3::new(10.0,10.0,-2.0));
        let b=cadrum::Solid::cylinder(2.0,cadrum::DVec3::X*24.0)
            .translate(cadrum::DVec3::new(-2.0,10.0,10.0));
        let first=(&block-&a).build().expect("first bore");
        let part=(&first-&b).build().expect("intersecting bore fixture");
        assert!(part.is_valid());
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (count,full)=recognize_cylindrical_segments(&payload).unwrap();
        let (partial_count,partial)=recognize_partial_bore_walls(&payload).unwrap();
        assert_eq!(count,partial_count);
        assert!(partial.iter().any(|w|(w.radius-3.).abs()<1e-6&&w.axis[2].abs()>0.999999
            &&!full.iter().any(|f|f.face_index==w.face_index)),"{partial:?}");
        assert!(partial.iter().any(|w|(w.radius-2.).abs()<1e-6&&w.axis[0].abs()>0.999999
            &&!full.iter().any(|f|f.face_index==w.face_index)),"{partial:?}");
        let shaft=cadrum::Solid::cylinder(3.0,cadrum::DVec3::Z*20.);
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&shaft],&mut payload).unwrap();
        assert!(recognize_partial_bore_walls(&payload).unwrap().1.is_empty());
    }

    #[test]
    fn native_cylinder_rejects_edge_open_partial_bore() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 24.0)
            .translate(cadrum::DVec3::new(0.0, 10.0, -2.0));
        let part = (&block - &cutter).build().expect("edge-open cut fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&part], &mut payload).unwrap();
        assert!(recognize_cylindrical_segments(&payload).unwrap().1.is_empty());
        let (_,partial)=recognize_partial_bore_walls(&payload).unwrap();
        assert!(partial.iter().any(|w|(w.radius-3.).abs()<1e-6&&w.angular_bounds_span<std::f64::consts::TAU-1e-6));
    }

    #[test]
    fn native_drill_point_blind_bore_has_conical_bottom() {
        let block=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::splat(20.0));
        let tip=cadrum::Solid::cone(0.0,3.0,cadrum::DVec3::Z*4.0)
            .translate(cadrum::DVec3::new(10.0,10.0,6.0));
        let drill=cadrum::Solid::cylinder(3.0,cadrum::DVec3::Z*12.0)
            .translate(cadrum::DVec3::new(10.0,10.0,10.0));
        let cutter=(&tip+&drill).build().expect("joined drill tip and wall");
        let part=(&block-&cutter).build().expect("pointed blind bore");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (_,segments)=recognize_cylindrical_segments(&payload).unwrap();
        let s=segments.iter().find(|s|s.kind==CylindricalKind::BoreWall).expect("bore wall");
        let (end,cone)=s.cones.iter().enumerate().find_map(|(i,c)|c.map(|c|(i,c))).expect("conical bottom");
        assert_eq!(cone.kind,ConicalEndKind::PointedBottom);
        assert_eq!(s.ends[1-end],CylinderEnd::Open);
        assert!((cone.length-4.0).abs()<1.0e-6);
        assert!((cone.included_angle-2.0*0.75_f64.atan()).abs()<1.0e-6);
    }

    #[test]
    fn native_countersink_has_accessible_widening_cone() {
        let block=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::splat(20.0));
        let drill=cadrum::Solid::cylinder(2.0,cadrum::DVec3::Z*24.0)
            .translate(cadrum::DVec3::new(10.0,10.0,-2.0));
        let flare=cadrum::Solid::cone(1.0,5.0,cadrum::DVec3::Z*8.0)
            .translate(cadrum::DVec3::new(10.0,10.0,14.0));
        let cutter=(&drill+&flare).build().expect("countersink cutter");
        let part=(&block-&cutter).build().expect("countersunk through bore");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (_,segments)=recognize_cylindrical_segments(&payload).unwrap();
        let s=segments.iter().find(|s|s.kind==CylindricalKind::BoreWall).expect("bore wall");
        let (end,cone)=s.cones.iter().enumerate().find_map(|(i,c)|c.map(|c|(i,c))).expect("widening mouth");
        assert_eq!(cone.kind,ConicalEndKind::WideningEntry);
        assert_eq!(s.ends[1-end],CylinderEnd::Open);
        assert!((cone.far_radius-4.0).abs()<1.0e-6);
        assert!((cone.length-4.0).abs()<1.0e-6);
        assert!((cone.included_angle-2.0*0.5_f64.atan()).abs()<1.0e-6);
        assert!(recognize_external_frusta(&payload).unwrap().1.is_empty(),"inward mouth is not exterior taper");
    }

    #[test]
    fn external_cone_and_shaft_do_not_form_a_bore() {
        let shaft=cadrum::Solid::cylinder(3.0,cadrum::DVec3::Z*10.0);
        let cone=cadrum::Solid::cone(3.0,1.0,cadrum::DVec3::Z*4.0)
            .translate(cadrum::DVec3::Z*10.0);
        let part=(&shaft+&cone).build().expect("external taper");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (_,segments)=recognize_cylindrical_segments(&payload).unwrap();
        assert!(segments.iter().any(|s|s.kind==CylindricalKind::ShaftWall));
        assert!(segments.iter().all(|s|s.cones.iter().all(Option::is_none)));
        let (count,frusta)=recognize_external_frusta(&payload).unwrap();
        assert_eq!(count,part.iter_face().count());
        assert_eq!(frusta.len(),1,"{frusta:?}");
        assert!((frusta[0].length-4.0).abs()<1.0e-6);
        assert!((frusta[0].radii[0].max(frusta[0].radii[1])-3.0).abs()<1.0e-6);
        assert!((frusta[0].radii[0].min(frusta[0].radii[1])-1.0).abs()<1.0e-6);
        assert!((frusta[0].included_angle-2.0*0.5_f64.atan()).abs()<1.0e-6);
    }

    #[test]
    fn exterior_v_recess_has_two_full_frusta() {
        let left=cadrum::Solid::cylinder(4.0,cadrum::DVec3::Z*5.0);
        let a=cadrum::Solid::cone(4.0,2.0,cadrum::DVec3::Z*2.0)
            .translate(cadrum::DVec3::Z*5.0);
        let b=cadrum::Solid::cone(2.0,4.0,cadrum::DVec3::Z*2.0)
            .translate(cadrum::DVec3::Z*7.0);
        let right=cadrum::Solid::cylinder(4.0,cadrum::DVec3::Z*5.0)
            .translate(cadrum::DVec3::Z*9.0);
        let first=(&left+&a).build().expect("first joined flank");
        let middle=(&first+&b).build().expect("second joined flank");
        let part=(&middle+&right).build().expect("V recess fixture");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (_,frusta)=recognize_external_frusta(&payload).unwrap();
        assert_eq!(frusta.len(),2,"{frusta:?}");
        for f in frusta {
            assert!((f.length-2.0).abs()<1.0e-6);
            assert!((f.radii[0].min(f.radii[1])-2.0).abs()<1.0e-6);
            assert!((f.radii[0].max(f.radii[1])-4.0).abs()<1.0e-6);
        }
    }

    #[test]
    fn native_round_recess_measures_torus_cut_in_shaft() {
        let shaft=cadrum::Solid::cylinder(5.0,cadrum::DVec3::Z*12.0);
        let cutter=cadrum::Solid::torus(5.0,1.0,cadrum::DVec3::Z)
            .translate(cadrum::DVec3::Z*6.0);
        let part=(&shaft-&cutter).build().expect("round annular groove fixture");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (count,grooves)=recognize_round_recesses(&payload).unwrap();
        assert_eq!(count,part.iter_face().count());
        assert_eq!(grooves.len(),1,"{grooves:?}");
        let g=&grooves[0];
        assert_eq!(g.side,RoundRecessSide::External);
        assert!((g.width-2.0).abs()<1.0e-6);
        assert!((g.root_radius-4.0).abs()<1.0e-6);
        assert!((g.flank_radius-5.0).abs()<1.0e-6);
        assert!((g.minor_radius-1.0).abs()<1.0e-6);
        assert!((g.center[2]-6.0).abs()<1.0e-6);
    }

    #[test]
    fn native_internal_round_recess_measures_bore_enlargement() {
        let blank=cadrum::Solid::cylinder(8.0,cadrum::DVec3::Z*12.0);
        let bore=cadrum::Solid::cylinder(5.0,cadrum::DVec3::Z*14.0)
            .translate(cadrum::DVec3::Z*(-1.0));
        let tube=(&blank-&bore).build().expect("tube fixture");
        let cutter=cadrum::Solid::torus(5.0,1.0,cadrum::DVec3::Z)
            .translate(cadrum::DVec3::Z*6.0);
        let part=(&tube-&cutter).build().expect("internal annular recess fixture");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        let (count,grooves)=recognize_round_recesses(&payload).unwrap();
        assert_eq!(count,part.iter_face().count());
        assert_eq!(grooves.len(),1,"{grooves:?}");
        let g=&grooves[0];
        assert_eq!(g.side,RoundRecessSide::Internal);
        assert!((g.root_radius-6.0).abs()<1.0e-6);
        assert!((g.flank_radius-5.0).abs()<1.0e-6);
        assert!((g.depth()-1.0).abs()<1.0e-6);
        assert!((g.width-2.0).abs()<1.0e-6);
    }

    #[test]
    fn convex_torus_bead_is_not_a_recess() {
        let shaft=cadrum::Solid::cylinder(5.0,cadrum::DVec3::Z*12.0);
        let bead=cadrum::Solid::torus(5.0,1.0,cadrum::DVec3::Z)
            .translate(cadrum::DVec3::Z*6.0);
        let part=(&shaft+&bead).build().expect("convex annular bead fixture");
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&part],&mut payload).unwrap();
        assert!(recognize_round_recesses(&payload).unwrap().1.is_empty());
    }

    #[test]
    fn full_torus_is_not_a_round_recess() {
        let torus=cadrum::Solid::torus(5.0,1.0,cadrum::DVec3::Z);
        let mut payload=Vec::new();
        cadrum::Solid::write_brep([&torus],&mut payload).unwrap();
        assert!(recognize_round_recesses(&payload).unwrap().1.is_empty());
    }

    #[test]
    fn round_recess_decoder_rejects_inconsistent_dimensions_and_identity() {
        let good=[3.0,1.0,5.0,1.0,5.0,4.0,2.0,0.0,0.0,1.0,0.0,0.0,6.0,1.0e-7,1.0];
        assert_eq!(decode_round_recesses(&good).unwrap().1[0].side,RoundRecessSide::External);
        let mut inner=good;inner[5]=6.0;inner[14]=2.0;
        assert_eq!(decode_round_recesses(&inner).unwrap().1[0].side,RoundRecessSide::Internal);
        let mut wrong_side=inner;wrong_side[14]=1.0;
        assert!(decode_round_recesses(&wrong_side).is_err());
        let mut unknown=good;unknown[14]=3.0;
        assert!(decode_round_recesses(&unknown).is_err());
        let mut bad=good;bad[5]=3.0;
        assert!(decode_round_recesses(&bad).is_err());
        let mut bad=good;bad[6]=3.0;
        assert!(decode_round_recesses(&bad).is_err());
        let mut bad=good;bad[1]=3.0;
        assert!(decode_round_recesses(&bad).is_err());
        let mut duplicate=good.to_vec();duplicate.extend_from_slice(&good[1..]);
        assert!(decode_round_recesses(&duplicate).is_err());
    }

    #[test]
    fn native_cylinder_box_has_no_cylindrical_segments() {
        let solid = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0));
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&solid], &mut payload).unwrap();
        assert!(recognize_cylindrical_segments(&payload).unwrap().1.is_empty());
    }

    #[test]
    fn native_dihedral_box_edges_are_convex() {
        let solid = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0));
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&solid], &mut payload).unwrap();
        let kinds = classify_solid_edges(&payload).unwrap();
        assert_eq!(kinds.len(), 12);
        assert!(kinds.iter().all(|&kind| kind == 1), "box edge classifications: {kinds:?}");
    }

    #[test]
    fn native_dihedral_blind_pocket_has_concave_edges() {
        let block = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(20.0));
        // A rectangular blind pocket has concave wall/floor edges.
        let cutter = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(8.0))
            .translate(cadrum::DVec3::new(6.0, 6.0, 15.0));
        let pocket = (&block - &cutter).build().expect("blind pocket fixture");
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&pocket], &mut payload).unwrap();
        let kinds = classify_solid_edges(&payload).unwrap();
        assert!(kinds.contains(&1), "outer convex edges: {kinds:?}");
        assert!(kinds.contains(&2), "inner concave edges: {kinds:?}");
    }

    #[test]
    fn runs_exact_occt_hlr_on_a_native_box_brep() {
        let solid = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(10.0),
        );
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&solid], &mut payload).unwrap();
        let curves = project(
            &payload,
            &[],
            [1.0, 1.0, 1.0],
            [0.0, 0.0, 1.0],
            0.02,
            0.08,
        ).unwrap();
        assert!(curves.source_edge_count > 0);
        assert!(curves.source_face_count > 0);
        assert!(!curves.curves.is_empty(), "native OCCT HLR must return projected curves");
        assert!(curves.curves.iter().all(|curve| curve.points.len() >= 2));
        assert!(curves.curves.iter().any(|curve| matches!(
            curve.class,
            CurveClass::VisibleSharp | CurveClass::VisibleOutline
        )));
        assert!(curves.curves.iter().any(|curve| curve.class == CurveClass::HiddenSharp),
            "HCompound extraction should retain hidden sharp edges");
    }

    #[test]
    fn extracts_exact_visible_outline_from_spherical_face() {
        let sphere = cadrum::Solid::sphere(10.0);
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&sphere], &mut payload).unwrap();
        let projection = project(
            &payload,
            &[],
            [0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0],
            0.01,
            0.05,
        ).unwrap();
        assert!(projection.curves.iter().any(|curve| {
            curve.class == CurveClass::VisibleOutline && curve.source_kind == SourceKind::Face
        }), "OutLineVCompound must expose the exact spherical silhouette with its Face origin");
    }

    #[test]
    fn native_hlr_handles_curved_analytic_surfaces() {
        let fixtures = [
            cadrum::Solid::cylinder(5.0, cadrum::DVec3::new(0.0, 0.0, 20.0)),
            cadrum::Solid::sphere(8.0),
            cadrum::Solid::torus(12.0, 3.0, cadrum::DVec3::Z),
        ];
        for (index, solid) in fixtures.iter().enumerate() {
            let mut payload = Vec::new();
            cadrum::Solid::write_brep([solid], &mut payload).unwrap();
            let projection = project(
                &payload,
                &[],
                [1.0, 1.0, 1.0],
                [0.0, 0.0, 1.0],
                0.01,
                0.05,
            ).unwrap_or_else(|error| panic!("analytic fixture {index} HLR failed: {error}"));
            assert!(projection.source_face_count > 0);
            assert!(!projection.curves.is_empty(), "analytic fixture {index} returned no HLR curves");
            assert!(projection.curves.iter().all(|curve| curve.points.len() >= 2));
        }
    }

    #[test]
    fn native_hlr_projects_open_shell_payloads_without_promoting_them_to_solids() {
        let source_solid = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(10.0),
        );
        let shell = cadrum::Shell::sew(source_solid.iter_face().take(5), 1.0e-7).unwrap();
        let mut shell_payload = Vec::new();
        cadrum::Shell::write_brep([&shell], &mut shell_payload).unwrap();
        let projection = project(
            &[],
            &shell_payload,
            [1.0, 1.0, 1.0],
            [0.0, 0.0, 1.0],
            0.01,
            0.05,
        ).expect("native HLR should support an exact open/closed shell payload");
        assert_eq!(projection.source_edge_count, 12);
        assert_eq!(projection.source_face_count, 5);
        assert!(!projection.curves.is_empty());
    }

    #[test]
    fn regression_holed_block_preserves_inner_brep_edges() {
        let block = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(20.0),
        );
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 24.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, -2.0));
        let holed = (&block - &cutter).build().expect("through-hole boolean should produce one B-Rep solid");
        assert!(holed.is_valid(), "holed regression fixture must remain valid B-Rep");
        let projection = project_solids(&[holed]);
        assert!(projection.source_edge_count >= 12);
        assert!(projection.source_face_count >= 7);
        assert!(projection.curves.iter().any(|curve| curve.class == CurveClass::VisibleOutline));
        assert!(projection.curves.iter().all(|curve| curve.points.iter().all(|p| p[0].is_finite() && p[1].is_finite())));
    }

    #[test]
    fn regression_fillet_cube_exposes_g1_smooth_edges() {
        let cube = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(10.0),
        );
        let rounded = cube.fillet_edges(1.0, cube.iter_edge())
            .expect("all-edge cube fillet should succeed");
        assert!(rounded.is_valid(), "filleted regression fixture must remain valid B-Rep");
        let projection = project_solids(&[rounded]);
        assert!(
            projection.curves.iter().any(|curve| matches!(
                curve.class,
                CurveClass::VisibleSmooth | CurveClass::HiddenSmooth
            )),
            "Rg1LineVCompound / Rg1LineHCompound must expose tangent fillet boundaries"
        );
    }

    #[test]
    fn regression_periodic_bspline_pipe_projects_without_mesh_fallback() {
        let radius = 3.0;
        let height = 8.0;
        let angular_samples = 24usize;
        let pipe = cadrum::Solid::bspline(5, angular_samples, false, true, |i, j| {
            let angle = std::f64::consts::TAU * j as f64 / angular_samples as f64;
            let z = height * i as f64 / 4.0;
            cadrum::DVec3::new(radius * angle.cos(), radius * angle.sin(), z)
        }).expect("periodic B-spline pipe fixture should build");
        assert!(pipe.is_valid(), "B-spline regression fixture must be a valid B-Rep solid");
        let projection = project_solids(&[pipe]);
        assert!(projection.source_face_count > 0);
        assert!(!projection.curves.is_empty(), "native HLR must project the NURBS B-Rep directly");
        assert!(projection.curves.iter().all(|curve| curve.points.len() >= 2));
    }

    #[test]
    fn regression_repeated_part_assembly_keeps_each_occurrence_topology() {
        let solids: Vec<_> = (0..24)
            .map(|index| {
                cadrum::Solid::cube(
                    cadrum::DVec3::ZERO,
                    cadrum::DVec3::splat(5.0),
                ).translate(cadrum::DVec3::new(
                    (index % 6) as f64 * 8.0,
                    (index / 6) as f64 * 8.0,
                    0.0,
                ))
            })
            .collect();
        let projection = project_solids(&solids);
        assert_eq!(projection.source_edge_count, 24 * 12);
        assert_eq!(projection.source_face_count, 24 * 6);
        assert!(!projection.curves.is_empty());
        assert!(projection.curves.iter().all(|curve| curve.points.len() >= 2));
    }

    #[test]
    fn rejects_invalid_camera_and_tolerances_before_ffi() {
        assert!(project(&[1], &[], [0.0; 3], [0.0; 3], 0.01, 0.1).is_err());
        assert!(project(&[1], &[], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.0, 0.1).is_err());
        assert!(project(&[], &[], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.01, 0.1).is_err());
    }
}
