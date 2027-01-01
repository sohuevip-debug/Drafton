//! Local CAD import helper for AiPV. Uses the same reader and consumer as Drafton.
use std::{error::Error, fs::File, io::BufWriter, path::Path};

use cad_ir::formats::{self, SUPPORTED_FORMATS};
use serde_json::{json, Value};

type Result<T> = std::result::Result<T, Box<dyn Error + Send + Sync>>;

fn main() {
    if let Err(error) = run() {
        eprintln!("{error}");
        std::process::exit(1);
    }
}

fn run() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let (destination, payload) = match args.as_slice() {
        [command, output] if command == "formats" => {
            let families: Vec<_> = SUPPORTED_FORMATS.iter().map(|family| {
                json!({"label":family.display_name(), "extensions":family.extensions()})
            }).collect();
            (Path::new(output), json!({"version":1, "families":families}))
        }
        [command, input, output] if command == "import" => {
            (Path::new(output), import(Path::new(input))?)
        }
        _ => return Err("usage: aipv-cad-import formats OUTPUT | import MODEL OUTPUT".into()),
    };
    let file = File::options().write(true).create_new(true).open(destination)?;
    let mut output = BufWriter::new(file);
    serde_json::to_writer(&mut output, &payload)?;
    std::io::Write::flush(&mut output)?;
    Ok(())
}

fn import(path: &Path) -> Result<Value> {
    let document = formats::import_document(path)?;
    let scene = cad_ir_consumer::consume(&document)
        .map_err(|errors| format!("CAD-IR 校验失败：{errors:?}"))?;

    let mut parts = Vec::new();
    let mut diagnostics = scene.diagnostics;
    for model in scene.models {
        if !model.visible || model.suppressed || model.mesh.indices.is_empty() {
            continue;
        }
        let mesh = model.mesh;
        if mesh.indices.len() % 3 != 0
            || mesh.indices.iter().any(|&index| index >= mesh.vertices.len() || u32::try_from(index).is_err())
            || mesh.vertices.iter().any(|vertex| !vertex.is_finite())
        {
            diagnostics.push(format!("模型“{}”的网格无效，已跳过。", model.name));
            continue;
        }
        let positions: Vec<_> = mesh.vertices.iter().map(|point| [point.x, point.y, point.z]).collect();
        let triangles: Vec<_> = mesh.indices.chunks_exact(3)
            .map(|triangle| [triangle[0] as u32, triangle[1] as u32, triangle[2] as u32])
            .collect();
        parts.push(json!({
            "name": model.name,
            "hierarchy": model.hierarchy,
            "positions": positions,
            "triangles": triangles,
        }));
    }
    if parts.is_empty() {
        return Err(format!("没有可供 AiPV 显示的可见三角网格。{}", diagnostics.join("\n")).into());
    }
    Ok(json!({
        "version": 1,
        "format": format!("{:?}", scene.source_format),
        "units": format!("{:?}", scene.viewport_units),
        "parts": parts,
        "diagnostics": diagnostics,
    }))
}
