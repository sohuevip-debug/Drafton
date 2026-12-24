use std::path::PathBuf;

#[test]
#[ignore = "requires the original Inventor RVM packages; set DRAFTON_INVENTOR_RVM"]
fn real_inventor_parts_land_on_their_source_world_bounds() {
    fn find(dir: &std::path::Path, name: &str) -> Option<PathBuf> {
        for entry in std::fs::read_dir(dir).ok()?.flatten() {
            let kind = entry.file_type().ok()?;
            if kind.is_file() && entry.file_name() == name {
                return Some(entry.path());
            }
            if kind.is_dir() {
                if let Some(path) = find(&entry.path(), name) {
                    return Some(path);
                }
            }
        }
        None
    }
    let root = PathBuf::from(std::env::var_os("DRAFTON_INVENTOR_RVM").expect("Inventor sample directory"));
    for (assembly, part, bounds) in [
        ("collision.iam", "collision_cylinder_19_4.ipt",
         [[818.636, -672.531, -274.266], [838.036, -622.531, -254.866]]),
        ("出口皮带运输机.iam", "140托辊110-1-A.ipt",
         [[879.496, -1780.222, -2708.326], [994.488, -174.222, -2593.334]]),
    ] {
        let input = find(&root, assembly).expect(assembly);
        let document = cad_ir::adapters::inventor::read_file_document(&input).unwrap();
        let scene = cad_ir_consumer::consume(&document).unwrap();
        if assembly == "出口皮带运输机.iam" {
            let mut rendered = std::collections::HashSet::new();
            let by_id: std::collections::HashMap<_, _> =
                document.occurrences.iter().map(|o| (o.id, o)).collect();
            for model in &scene.models {
                if !model.visible || model.suppressed || model.mesh.indices.is_empty() { continue; }
                let cad_ir_consumer::ConsumedModelRef::Occurrence { occurrence_id, .. } = &model.identity else { continue; };
                let mut next = Some(*occurrence_id);
                while let Some(o) = next.and_then(|id| by_id.get(&id)) {
                    if !rendered.insert(o.id) { break; }
                    next = o.parent;
                }
            }
            let parts: Vec<_> = document.occurrences.iter().filter(|o| {
                o.source_id.as_ref().is_some_and(|id| id.namespace == "inventor.iam")
                    && o.name.as_deref().is_some_and(|n| n.to_ascii_lowercase().ends_with(".ipt"))
            }).collect();
            let missing: Vec<_> = parts.iter().filter(|o| !rendered.contains(&o.id))
                .map(|o| (o.name.as_deref(), o.source_id.as_ref().map(|s| &s.value))).collect();
            assert_eq!(parts.len(), 422, "native IPT instance count; missing meshes: {missing:?}");
            assert!(missing.is_empty(), "missing meshes: {missing:?}; diagnostics: {:#?}", scene.diagnostics);
        }
        if assembly == "collision.iam" {
            for (id, xyz) in [
                (1, [938.400, -599.031, -205.947]),
                (2, [1126.084, -673.031, -145.947]),
                (8, [986.084, -673.031, -145.977]),
                (9, [776.084, -673.031, -144.847]),
                (10, [916.084, -673.031, -145.917]),
                (11, [846.084, -673.031, -145.647]),
                (12, [1056.084, -673.031, -146.097]),
            ] {
                let prefix = format!("occurrence:{id}");
                let occ = document.occurrences.iter().find(|o| o.source_id.as_ref().is_some_and(|s| {
                    s.namespace == "inventor.iam" && s.value.split(":rx:").next() == Some(prefix.as_str())
                })).unwrap_or_else(|| panic!("missing collision occurrence {id}"));
                let matrix = document.occurrence_world_transform_in_document_units(occ.id).unwrap();
                let translation = matrix.transform_point([0.0; 3]).unwrap();
                assert!(translation.iter().zip(xyz).all(|(actual, expected)| (actual - expected).abs() < 0.001),
                    "occurrence {id}: {translation:?} != {xyz:?}");
            }
            for (file, count) in [
                ("collision3_base.ipt", 1),
                ("collision3_item.ipt", 6),
            ] {
                let instances: std::collections::HashSet<_> = scene.models.iter()
                    .filter(|m| m.visible && !m.suppressed && !m.mesh.indices.is_empty())
                    .filter(|m| m.hierarchy.iter().any(|name| name == file))
                    .filter_map(|m| m.source_id.as_ref().map(|id| id.value.as_str()))
                    .collect();
                assert_eq!(instances.len(), count, "{file}: {:#?}", scene.diagnostics);
            }
            let visible_count = scene.models.iter().filter(|m| m.visible && !m.suppressed
                && !m.mesh.indices.is_empty()).count();
            let big_box_count = scene.models.iter().filter(|m| m.visible && !m.suppressed
                && m.hierarchy.iter().any(|name| name == "collision_big_box.ipt")).count();
            assert_eq!(visible_count, 15, "{:#?}", scene.diagnostics);
            assert_eq!(big_box_count, 1);
            assert_eq!(visible_count - big_box_count, 14);
        }
        let model = scene.models.iter().find(|m| m.hierarchy.iter().any(|name| name == part))
            .unwrap_or_else(|| panic!("{assembly}: no viewport mesh for {part}"));
        assert!(!model.mesh.indices.is_empty());
        let actual = model.bounds.map(|p| p.to_array());
        assert!(actual.iter().flatten().zip(bounds.iter().flatten()).all(|(a,b)| (a-b).abs() < 1.0),
            "{assembly}/{part}: world bounds {actual:?} != {bounds:?}");
    }
}

fn model_bounds(case: &str) -> Vec<[[f64; 3]; 2]> {
    let input = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../cad-IR/tests/fixtures/inventor/cad-convert/asm")
        .join(format!("{case}.iam"));
    let document = cad_ir::adapters::inventor::read_file_document(&input)
        .unwrap_or_else(|error| panic!("{}: {error}", input.display()));
    let scene = cad_ir_consumer::consume(&document).expect("Inventor IR must reach the viewport");
    let mut actual = Vec::new();
    for model in scene
        .models
        .iter()
        .filter(|model| model.visible && !model.suppressed)
    {
        assert!(
            !model.mesh.indices.is_empty(),
            "{case}: missing triangle geometry"
        );
        actual.push(model.bounds.map(|point| point.to_array()));
    }
    assert!(!actual.is_empty(), "{case}: {:?}", scene.diagnostics);
    actual.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]));
    actual
}

#[test]
fn relocated_inventor_assemblies_render_at_their_world_bounds() {
    for (case, expected) in [
        ("moved", vec![[[10., 20., 30.], [30., 30., 35.]]]),
        (
            "turned",
            vec![[[5.20574, 20., 30.], [27.55166, 38.36435, 35.]]],
        ),
        (
            "pattern-rect",
            vec![
                [[0., 0., 0.], [20., 10., 5.]],
                [[30., 0., 0.], [50., 10., 5.]],
                [[60., 0., 0.], [80., 10., 5.]],
            ],
        ),
    ] {
        let actual = model_bounds(case);
        assert_eq!(actual.len(), expected.len(), "{case}: {actual:?}");
        for (actual, expected) in actual.iter().zip(&expected) {
            assert!(
                actual
                    .iter()
                    .flatten()
                    .zip(expected.iter().flatten())
                    .all(|(a, b)| (a - b).abs() < 0.02),
                "{case}: {actual:?} vs {expected:?}"
            );
        }
    }
    assert_eq!(model_bounds("flexible-moved").len(), 2);
}
