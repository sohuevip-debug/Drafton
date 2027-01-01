//! Local CAD import helper for AiPV. Uses the same reader and consumer as Drafton.
use std::{error::Error, fs::{self, File}, io::BufWriter, path::{Path, PathBuf}, process::Command};

use cad_ir::formats::{self, FormatFamily};
use serde_json::{json, Value};

const PROTOCOL_VERSION: u32 = 2;
const IMPORT_FAMILIES: [FormatFamily; 4] = [
    FormatFamily::Inventor,
    FormatFamily::SolidWorks,
    FormatFamily::Vue,
    FormatFamily::Navisworks,
];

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
            let families: Vec<_> = IMPORT_FAMILIES.into_iter().map(|family| {
                let mut extensions = family.extensions().to_vec();
                if family == FormatFamily::Navisworks {
                    extensions.push("nwf");
                }
                json!({"label":family.display_name(), "extensions":extensions})
            }).collect();
            (Path::new(output), json!({"version":PROTOCOL_VERSION, "families":families}))
        }
        [command, input, output] if command == "import" => {
            (Path::new(output), import(Path::new(input), Path::new(output))?)
        }
        _ => return Err("usage: aipv-cad-import formats OUTPUT | import MODEL OUTPUT".into()),
    };
    let file = File::options().write(true).create_new(true).open(destination)?;
    let mut output = BufWriter::new(file);
    serde_json::to_writer(&mut output, &payload)?;
    std::io::Write::flush(&mut output)?;
    Ok(())
}

fn import(path: &Path, output: &Path) -> Result<Value> {
    let is_nwf = path.extension().and_then(|ext| ext.to_str())
        .is_some_and(|ext| ext.eq_ignore_ascii_case("nwf"));
    let (document, conversion_log) = if is_nwf {
        let conversion = NwfConversion::create(path, output)?;
        let document = formats::import_as_format(&conversion.0.join("model.nwd"), cad_ir::SourceFormat::Nwd)?;
        (document, conversion.log_tail())
    } else {
        let format = formats::detect_format(path)
            .filter(|&format| FormatFamily::from_source_format(format)
                .is_some_and(|family| IMPORT_FAMILIES.contains(&family)))
            .ok_or("AiPV 当前仅导入 Inventor、SolidWorks、VUE 和 Navisworks 文件。")?;
        (formats::import_as_format(path, format)?, None)
    };
    let scene = cad_ir_consumer::consume(&document)
        .map_err(|errors| format!("CAD-IR 校验失败：{errors:?}"))?;

    let mut parts = Vec::new();
    let mut diagnostics = scene.diagnostics;
    if is_nwf {
        diagnostics.insert(0, "NWF 的外部引用由 Navisworks 批处理工具解析，再由 CAD-IR 读取生成的临时 NWD。".into());
        if let Some(log) = conversion_log {
            diagnostics.insert(1, format!("Navisworks 转换日志末尾：\n{log}"));
        }
    }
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
        "version": PROTOCOL_VERSION,
        "format": if is_nwf { "NWF".to_owned() } else { format!("{:?}", scene.source_format) },
        "units": format!("{:?}", scene.viewport_units),
        "parts": parts,
        "diagnostics": diagnostics,
    }))
}

struct NwfConversion(PathBuf);

impl NwfConversion {
    fn create(source: &Path, output: &Path) -> Result<Self> {
        let tool = navisworks_batch()?;
        let source = std::path::absolute(source)?;
        if !source.is_file() {
            return Err(format!("NWF 文件不存在：{}", source.display()).into());
        }
        let source_text = source.to_str().ok_or("Navisworks 需要可写入 UTF-8 文件列表的 NWF 路径。")?;
        if source_text.contains(['\r', '\n']) {
            return Err("NWF 路径不能包含换行符。".into());
        }

        // The caller gives each import its own result folder. Never target the source folder.
        let directory = std::path::absolute(output)?.with_extension("nwf-work");
        fs::create_dir(&directory)?;
        let scratch = Self(directory);
        let list = scratch.0.join("inputs.txt");
        let model = scratch.0.join("model.nwd");
        let log = scratch.0.join("navisworks.log");
        fs::write(&list, format!("{source_text}\r\n"))?;
        let mut command = Command::new(tool);
        command.arg("/i").arg(&list).arg("/of").arg(&model).arg("/log").arg(&log);
        if let Some(source_directory) = source.parent() {
            command.current_dir(source_directory);
        }
        let result = command.output()?;
        let model_exists = fs::metadata(&model).is_ok_and(|info| info.is_file() && info.len() > 0);
        if !result.status.success() || !model_exists {
            let detail = scratch.log_tail().unwrap_or_else(|| String::from_utf8_lossy(&result.stderr).into_owned());
            return Err(format!("Navisworks 未生成可读的 NWD（{}）。请检查 NWF 引用路径。\n{detail}", result.status).into());
        }
        Ok(scratch)
    }

    fn log_tail(&self) -> Option<String> {
        let bytes = fs::read(self.0.join("navisworks.log")).ok()?;
        let text = String::from_utf8_lossy(&bytes);
        let lines: Vec<_> = text.lines().filter(|line| !line.trim().is_empty()).rev().take(12).collect();
        (!lines.is_empty()).then(|| lines.into_iter().rev().collect::<Vec<_>>().join("\n"))
    }
}

impl Drop for NwfConversion {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn navisworks_batch() -> Result<PathBuf> {
    if let Some(configured) = std::env::var_os("AIPV_NAVISWORKS_BATCH_EXE") {
        let path = std::path::absolute(configured)?;
        if path.is_file() {
            return Ok(path);
        }
        return Err(format!("找不到已配置的 Navisworks 批处理程序：{}", path.display()).into());
    }

    let mut installed = Vec::new();
    for variable in ["ProgramW6432", "ProgramFiles"] {
        let Some(root) = std::env::var_os(variable) else { continue; };
        let Ok(dirs) = fs::read_dir(PathBuf::from(root).join("Autodesk")) else { continue; };
        for entry in dirs.flatten() {
            let name = entry.file_name();
            let name = name.to_string_lossy();
            let product_year = name.strip_prefix("Navisworks Manage ")
                .or_else(|| name.strip_prefix("Navisworks Simulate "));
            if let Some(year) = product_year.and_then(|year| year.parse::<u32>().ok()) {
                let path = entry.path().join("FileToolsTaskRunner.exe");
                if path.is_file() {
                    installed.push((year, path));
                }
            }
        }
    }
    installed.into_iter().max().map(|(_, path)| path).ok_or_else(|| {
        "读取 NWF 需要本机 Navisworks Manage 或 Simulate 的 FileToolsTaskRunner.exe。可通过 AIPV_NAVISWORKS_BATCH_EXE 指定程序。".into()
    })
}
