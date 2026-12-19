#[cxx::bridge(namespace = "drafton_topology")]
mod ffi {
    unsafe extern "C++" {
        include!("topology.h");
        fn extract_single_solid_topology(payload: &[u8]) -> Result<Vec<f64>>;
        fn classify_solid_edges(payload: &[u8]) -> Result<Vec<u8>>;
        fn classify_shell_edges(payload: &[u8]) -> Result<Vec<u8>>;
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

#[cfg(test)]
mod tests {
    use super::*;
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
}
