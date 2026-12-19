//! Temporary probe: reproduce the GUI kernel-neutral recovery gate.
//!   cargo run --release --manifest-path cad-ir-consumer/Cargo.toml --example probe_recovery -- <file>

use std::path::Path;
use cad_ir::GeometryData;
use cad_ir_consumer::kernel_neutral_brep;

fn main() {
    let arg = std::env::args().nth(1).expect("usage: probe_recovery <file>");
    let doc = match cad_ir::formats::import_document(Path::new(&arg)) {
        Ok(d) => d,
        Err(e) => { println!("import failed: {e}"); return; }
    };
    for (gid, geometry) in &doc.geometries {
        let brep = match &geometry.data {
            GeometryData::BRep(b) => b,
            GeometryData::Hybrid { brep, .. } => brep,
            _ => continue,
        };
        let frames = match cad_ir::topology::BRepParameterFrames::from_document(&doc, *gid) {
            Ok(f) => f,
            Err(e) => { println!("geom {:?}: frames error: {}", gid, e); continue; }
        };
        match kernel_neutral_brep::recover_brep_with_frames(
            brep, &frames, kernel_neutral_brep::RecoveryOptions::default()) {
            Ok(r) => println!("geom {:?}: RECOVERED solids={} shells={} faces={} diag={:?}",
                gid, r.solids.len(), r.shells.len(), r.face_ids.len(), r.diagnostics.len()),
            Err(e) => println!("geom {:?}: REJECTED: {}", gid, e),
        }
    }
}
