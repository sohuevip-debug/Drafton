#[cxx::bridge(namespace = "drafton_topology")]
mod ffi {
    /// STEP/XDE import result. Solids are BinTools BREP blobs concatenated in
    /// `brep_bytes` and sliced by `solid_offset` / `solid_length`; occurrences
    /// carry a row-major 3x4 transform (12 values each).
    #[derive(Clone)]
    struct StepXdeAssembly {
        definition_names: Vec<String>,
        definition_solid_start: Vec<u32>,
        definition_solid_count: Vec<u32>,
        brep_bytes: Vec<u8>,
        solid_offset: Vec<u64>,
        solid_length: Vec<u64>,
        occurrence_names: Vec<String>,
        occurrence_parent: Vec<u32>,
        occurrence_definition: Vec<u32>,
        occurrence_is_assembly: Vec<u8>,
        occurrence_transform: Vec<f64>,
    }

    unsafe extern "C++" {
        include!("topology.h");
        fn extract_single_solid_topology(payload: &[u8]) -> Result<Vec<f64>>;
        fn classify_solid_edges(payload: &[u8]) -> Result<Vec<u8>>;
        fn classify_shell_edges(payload: &[u8]) -> Result<Vec<u8>>;
        fn extract_gaag_graph(payload: &[u8]) -> Result<Vec<f64>>;
        fn extract_process_graph(payload: &[u8]) -> Result<Vec<f64>>;
        fn read_step_xde(path: &str) -> Result<StepXdeAssembly>;
    }
}

pub use ffi::StepXdeAssembly;

/// Read a STEP file through OCCT XDE without per-face color queries.
pub fn read_step_xde(path: &str) -> Result<StepXdeAssembly, String> {
    ffi::read_step_xde(path).map_err(|e| e.to_string())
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

/// Upstream gAAG feature input for one solid (protocol version 1).
///
/// Layout: `[1, face_count, directed_edge_count]`, then `face_count` rows of
/// 10 face attributes + 175 UV-grid values (`[7][u][v]`), then
/// `directed_edge_count` rows of `src, dst, 12 edge attributes`.
pub fn extract_gaag_graph(payload: &[u8]) -> Result<Vec<f64>, String> {
    ffi::extract_gaag_graph(payload).map_err(|e| e.to_string())
}

/// Manufacturing-process GNN graph for one solid (protocol version 1).
///
/// Mirrors the upstream synthetic-generator attributes (`Face_Attr.py` /
/// `Edge_Attr.py`): layout `[1, face_count, edge_count]`, `face_count` rows of
/// 10 face attributes, then `edge_count` rows of `src, dst, 16 edge attributes`.
pub fn extract_process_graph(payload: &[u8]) -> Result<Vec<f64>, String> {
    ffi::extract_process_graph(payload).map_err(|e| e.to_string())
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

    #[test]
    fn gaag_graph_matches_upstream_contract_for_scaled_cube() {
        let solid = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0));
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([&solid], &mut payload).unwrap();
        let data = extract_gaag_graph(&payload).unwrap();
        assert_eq!(data[0], 1.0);
        let face_count = data[1] as usize;
        let edge_count = data[2] as usize;
        assert_eq!(face_count, 6);
        assert_eq!(edge_count, 24);
        assert_eq!(data.len(), 3 + face_count * 185 + edge_count * 14);
        for face in 0..face_count {
            let row = &data[3 + face * 185..3 + (face + 1) * 185];
            assert_eq!(row[0], 1.0, "cube face must be planar");
            assert!((row[5] - 4.0).abs() < 1e-9, "unit-box cube face area {}", row[5]);
            assert_eq!(row[6], 0.0);
            let centroid = &row[7..10];
            let extent = centroid.iter().fold(0.0_f64, |acc, v| acc.max(v.abs()));
            assert!((extent - 1.0).abs() < 1e-9, "scaled face centroid {centroid:?}");
            let grid = &row[10..185];
            assert_eq!(grid.len(), 175);
            assert!(grid.iter().all(|v| v.is_finite()));
            let inside = (0..25).filter(|cell| grid[6 * 25 + cell] == 1.0).count();
            assert_eq!(inside, 9, "5x5 UV grid keeps the 3x3 interior samples inside the face");
        }
        let edge_base = 3 + face_count * 185;
        let mut pairs = std::collections::HashSet::new();
        for edge in 0..edge_count {
            let row = &data[edge_base + edge * 14..edge_base + (edge + 1) * 14];
            let (src, dst) = (row[0] as usize, row[1] as usize);
            assert!(src < face_count && dst < face_count && src != dst);
            assert!(pairs.insert((src, dst)), "directed face pairs must be unique");
            let attributes = &row[2..14];
            assert_eq!(attributes[0], 0.0, "concave");
            assert_eq!(attributes[1], 1.0, "convex");
            assert_eq!(attributes[2], 0.0, "smooth");
            assert!((attributes[3] - 2.0).abs() < 1e-9, "scaled edge length {}", attributes[3]);
            assert_eq!(attributes[9], 1.0, "straight");
        }
    }
}
