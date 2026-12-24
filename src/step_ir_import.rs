//! STEP/XDE -> CAD-IR assembly adapter.
//!
//! Geometry is stored once per XDE definition in definition-local coordinates;
//! occurrence placement and hierarchy are represented separately in the IR.
//! Recognition therefore never has to infer a component from a run-wide OCCT
//! Face ID. Unsupported B-Rep carriers are reported per definition, not guessed.
use std::{collections::HashMap, path::Path, sync::Mutex, time::Instant};

use cad_ir::{
    Document, Geometry, GeometryData, GeometryId, SourceDocument, SourceFormat, TriangleMesh, MeshQuality,
    Transform, UnitSystem,
    products::{ComponentOccurrence, OccurrenceId, ProductDefinition,
        ProductDefinitionId, ProductDefinitionKind},
};
use cadrum::Solid;

fn tessellated_mesh(solid: &Solid) -> Result<TriangleMesh, String> {
    // The previous 0.0005 mm absolute edge chord was unnecessarily tight
    // for the initial viewport mesh and dominated STEP open time on large files.
    // Keep exact B-Rep untouched; use a display-only tessellation tolerance.
    let mesh = Solid::mesh(std::iter::once(solid), cadrum::Tessellation {
        deflection_linear: 0.20,
        deflection_angular: 0.5,
        relative_linear: true,
    }).map_err(|error| format!("OCCT STEP tessellation failed: {error:?}"))?;
    let indices = mesh.indices.iter().map(|index| u32::try_from(*index)
        .map_err(|_| "STEP mesh index exceeds CAD-IR u32 range".to_string()))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(TriangleMesh {
        positions: mesh.vertices.iter().map(|point| point.to_array()).collect(),
        normals: mesh.normals.iter().map(|normal| normal.to_array()).collect(),
        indices,
        source_face_ids: mesh.face_ids.clone(),
        triangle_materials: vec![None; mesh.face_ids.len()],
        edges: Vec::new(),
        quality: MeshQuality::UNKNOWN,
        lods: Vec::new(),
    })
}

/// Decode ISO 10303-21 string escapes that exporters leave inside product
/// names: `\X2\....\X0\` (UTF-16BE), `\X4\....\X0\` (UTF-32BE), `\X\HH` and
/// `\S\c`. OCCT normally decodes them, but some STEP writers and older
/// translators keep the raw escape sequence; decoding here guarantees that
/// Chinese part names such as `弧屏740` reach the model tree.
fn decode_step_escapes(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(pos) = rest.find('\\') {
        out.push_str(&rest[..pos]);
        let tail = &rest[pos..];
        if let Some(after) = tail.strip_prefix("\\X2\\") {
            if let Some(end) = after.find("\\X0\\") {
                let hex = &after[..end];
                if hex.len() % 4 == 0 {
                    let units: Option<Vec<u16>> = hex.as_bytes().chunks_exact(4)
                        .map(|chunk| std::str::from_utf8(chunk).ok().and_then(|s| u16::from_str_radix(s, 16).ok()))
                        .collect();
                    if let Some(units) = units.filter(|units| !units.is_empty()) {
                        out.push_str(&String::from_utf16_lossy(&units));
                        rest = &after[end + 4..];
                        continue;
                    }
                }
            }
        }
        if let Some(after) = tail.strip_prefix("\\X4\\") {
            if let Some(end) = after.find("\\X0\\") {
                let hex = &after[..end];
                if hex.len() % 8 == 0 {
                    let chars: Option<String> = hex.as_bytes().chunks_exact(8)
                        .map(|chunk| {
                            std::str::from_utf8(chunk).ok()
                                .and_then(|s| u32::from_str_radix(s, 16).ok())
                                .and_then(char::from_u32)
                        })
                        .collect();
                    if let Some(chars) = chars.filter(|chars| !chars.is_empty()) {
                        out.push_str(&chars);
                        rest = &after[end + 4..];
                        continue;
                    }
                }
            }
        }
        if let Some(after) = tail.strip_prefix("\\X\\") {
            if after.len() >= 2 {
                if let Ok(byte) = u8::from_str_radix(&after[..2], 16) {
                    out.push(byte as char);
                    rest = &after[2..];
                    continue;
                }
            }
        }
        if let Some(after) = tail.strip_prefix("\\S\\") {
            if let Some(ch) = after.chars().next() {
                out.push(char::from_u32(ch as u32 + 128).unwrap_or(ch));
                rest = &after[ch.len_utf8()..];
                continue;
            }
        }
        if let Some(after) = tail.strip_prefix("\\\\") {
            out.push('\\');
            rest = after;
            continue;
        }
        out.push('\\');
        rest = &tail[1..];
    }
    out.push_str(rest);
    out
}

/// Names that only describe a container/entity type rather than a real part.
fn is_generic_part_name(name: &str) -> bool {
    let lower = name.trim().to_ascii_lowercase();
    matches!(
        lower.as_str(),
        "" | "compound" | "solid" | "shell" | "face" | "part" | "body" | "shape"
            | "assembly" | "unnamed" | "default" | "result" | "model" | "geometry"
            | "实体" | "组合体" | "装配体"
    ) || lower.starts_with("open cascade step translator")
        || lower.starts_with("open cascade")
}

/// Human-readable hierarchy node name; generic XDE names become Chinese labels.
fn friendly_node_name(raw: &str, is_assembly: bool) -> String {
    let decoded = decode_step_escapes(raw).trim().to_string();
    if decoded.is_empty() || is_generic_part_name(&decoded) {
        if is_assembly { "装配体".into() } else { "实体组".into() }
    } else {
        decoded
    }
}

/// Bounding-box size hint (`长×宽×高 mm`, largest first) used to tell unnamed
/// solids apart when the STEP file carries no product names.
fn solid_size_hint(solid: &Solid) -> String {
    let [lo, hi] = solid.bounding_box();
    let mut dims = [(hi.x - lo.x).abs(), (hi.y - lo.y).abs(), (hi.z - lo.z).abs()];
    dims.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    format!("{:.0}×{:.0}×{:.0}", dims[0], dims[1], dims[2])
}

/// Display name for one solid geometry: keep real (decoded) part names and
/// append the solid ordinal when a definition holds several solids; replace
/// generic names such as `COMPOUND / Solid 147` with a Chinese name plus the
/// solid's bounding size.
fn friendly_geometry_name(raw: &str, solid_index: usize, solid_count: usize, size_hint: &str) -> String {
    let decoded = decode_step_escapes(raw).trim().to_string();
    if decoded.is_empty() || is_generic_part_name(&decoded) {
        if solid_count > 1 {
            format!("实体 {:03}（{} mm）", solid_index + 1, size_hint)
        } else {
            format!("零件（{} mm）", size_hint)
        }
    } else if solid_count > 1 {
        format!("{decoded} · 实体 {}（{} mm）", solid_index + 1, size_hint)
    } else {
        decoded
    }
}

pub fn import_step(path: &Path) -> Result<Document, String> {
    import_step_with_progress(path, |_, _, _| {})
}

/// One XDE part definition in definition-local coordinates.
struct XdeDefinition {
    id: usize,
    name: String,
    solids: Vec<Solid>,
}

/// One XDE occurrence (part instance or assembly node).
struct XdeNode {
    name: String,
    parent: Option<usize>,
    is_assembly: bool,
    definition_id: Option<usize>,
    transform: cadrum::DMat4,
}

struct XdeAssembly {
    definitions: Vec<XdeDefinition>,
    nodes: Vec<XdeNode>,
}

/// On-disk cache for the expensive OCCT XDE parse + B-Rep transfer. OCCT takes
/// ~21 s (read 3.5 s + transfer 15.5 s + BinTools collection 0.6 s) on a 71 MB
/// / 666k-entity STEP assembly; reopening the same unchanged file can reuse the
/// definition/occurrence tree and BREP blobs directly.
const XDE_CACHE_MAGIC: &[u8; 8] = b"DXDE0001";
const XDE_CACHE_VERSION: u64 = 1;
const XDE_CACHE_MAX_BYTES: u64 = 400 * 1024 * 1024;

struct XdeCacheEntry {
    file: std::path::PathBuf,
    identity: String,
    size: u64,
    mtime_ns: u64,
}

fn xde_cache_entry(path: &Path) -> Option<XdeCacheEntry> {
    let metadata = std::fs::metadata(path).ok()?;
    if !metadata.is_file() { return None; }
    let mtime_ns = metadata.modified().ok()?
        .duration_since(std::time::UNIX_EPOCH).ok()?.as_nanos() as u64;
    let canonical = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let identity = canonical.to_string_lossy().into_owned();
    let size = metadata.len();
    let mut hash = 0xcbf29ce484222325u64;
    for byte in identity.as_bytes().iter()
        .chain(&size.to_le_bytes())
        .chain(&mtime_ns.to_le_bytes())
        .chain(&XDE_CACHE_VERSION.to_le_bytes())
    {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x100000001b3);
    }
    let base = std::env::var_os("LOCALAPPDATA").map(std::path::PathBuf::from)
        .unwrap_or_else(std::env::temp_dir)
        .join("Drafton").join("step-xde-cache");
    Some(XdeCacheEntry { file: base.join(format!("{hash:016x}.bin")), identity, size, mtime_ns })
}

struct XdeCacheWriter { bytes: Vec<u8> }
impl XdeCacheWriter {
    fn u32(&mut self, value: u32) { self.bytes.extend_from_slice(&value.to_le_bytes()); }
    fn u64(&mut self, value: u64) { self.bytes.extend_from_slice(&value.to_le_bytes()); }
    fn f64(&mut self, value: f64) { self.bytes.extend_from_slice(&value.to_le_bytes()); }
    fn str(&mut self, value: &str) {
        self.u32(value.len() as u32);
        self.bytes.extend_from_slice(value.as_bytes());
    }
    fn u32s(&mut self, values: &[u32]) {
        self.u32(values.len() as u32);
        for value in values { self.u32(*value); }
    }
    fn u64s(&mut self, values: &[u64]) {
        self.u32(values.len() as u32);
        for value in values { self.u64(*value); }
    }
    fn f64s(&mut self, values: &[f64]) {
        self.u32(values.len() as u32);
        for value in values { self.f64(*value); }
    }
}

struct XdeCacheReader<'a> { bytes: &'a [u8], index: usize }
impl<'a> XdeCacheReader<'a> {
    fn take(&mut self, length: usize) -> Option<&'a [u8]> {
        let end = self.index.checked_add(length)?;
        let slice = self.bytes.get(self.index..end)?;
        self.index = end;
        Some(slice)
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    fn f64(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    fn count(&mut self, item_bytes: usize) -> Option<usize> {
        let count = self.u32()? as usize;
        if count.checked_mul(item_bytes)? > self.bytes.len() - self.index { return None; }
        Some(count)
    }
    fn str(&mut self) -> Option<String> {
        let length = self.u32()? as usize;
        String::from_utf8(self.take(length)?.to_vec()).ok()
    }
    fn u32s(&mut self) -> Option<Vec<u32>> {
        let count = self.count(4)?;
        (0..count).map(|_| self.u32()).collect()
    }
    fn u64s(&mut self) -> Option<Vec<u64>> {
        let count = self.count(8)?;
        (0..count).map(|_| self.u64()).collect()
    }
    fn f64s(&mut self) -> Option<Vec<f64>> {
        let count = self.count(8)?;
        (0..count).map(|_| self.f64()).collect()
    }
    fn strs(&mut self) -> Option<Vec<String>> {
        let count = self.count(4)?;
        (0..count).map(|_| self.str()).collect()
    }
}

fn encode_xde_cache(entry: &XdeCacheEntry, raw: &occt_topology::StepXdeAssembly) -> Vec<u8> {
    let mut writer = XdeCacheWriter { bytes: Vec::with_capacity(raw.brep_bytes.len() + 4096) };
    writer.bytes.extend_from_slice(XDE_CACHE_MAGIC);
    writer.u64(XDE_CACHE_VERSION);
    writer.str(&entry.identity);
    writer.u64(entry.size);
    writer.u64(entry.mtime_ns);
    writer.str(""); // reserved for future identity extension
    writer.u32(raw.definition_names.len() as u32);
    for name in &raw.definition_names { writer.str(name); }
    writer.u32s(&raw.definition_solid_start);
    writer.u32s(&raw.definition_solid_count);
    writer.u64(raw.brep_bytes.len() as u64);
    writer.bytes.extend_from_slice(&raw.brep_bytes);
    writer.u64s(&raw.solid_offset);
    writer.u64s(&raw.solid_length);
    writer.u32(raw.occurrence_names.len() as u32);
    for name in &raw.occurrence_names { writer.str(name); }
    writer.u32s(&raw.occurrence_parent);
    writer.u32s(&raw.occurrence_definition);
    writer.u32(raw.occurrence_is_assembly.len() as u32);
    writer.bytes.extend_from_slice(&raw.occurrence_is_assembly);
    writer.f64s(&raw.occurrence_transform);
    writer.bytes
}

fn decode_xde_cache(bytes: &[u8], entry: &XdeCacheEntry) -> Option<occt_topology::StepXdeAssembly> {
    let mut reader = XdeCacheReader { bytes, index: 0 };
    if reader.take(XDE_CACHE_MAGIC.len())? != XDE_CACHE_MAGIC.as_slice() { return None; }
    if reader.u64()? != XDE_CACHE_VERSION { return None; }
    if reader.str()? != entry.identity { return None; }
    if reader.u64()? != entry.size || reader.u64()? != entry.mtime_ns { return None; }
    reader.str()?;
    let definition_count = reader.count(4)?;
    let definition_names = (0..definition_count).map(|_| reader.str()).collect::<Option<Vec<_>>>()?;
    let definition_solid_start = reader.u32s()?;
    let definition_solid_count = reader.u32s()?;
    let brep_length = usize::try_from(reader.u64()?).ok()?;
    let brep_bytes = reader.take(brep_length)?.to_vec();
    let solid_offset = reader.u64s()?;
    let solid_length = reader.u64s()?;
    let occurrence_count = reader.count(4)?;
    let occurrence_names = (0..occurrence_count).map(|_| reader.str()).collect::<Option<Vec<_>>>()?;
    let occurrence_parent = reader.u32s()?;
    let occurrence_definition = reader.u32s()?;
    let assembly_length = reader.u32()? as usize;
    let occurrence_is_assembly = reader.take(assembly_length)?.to_vec();
    let occurrence_transform = reader.f64s()?;
    if reader.index != bytes.len() { return None; }
    if definition_solid_start.len() != definition_count
        || definition_solid_count.len() != definition_count
        || solid_offset.len() != solid_length.len()
        || occurrence_parent.len() != occurrence_count
        || occurrence_definition.len() != occurrence_count
        || occurrence_is_assembly.len() != occurrence_count
        || occurrence_transform.len() != occurrence_count.checked_mul(12)?
        || solid_offset.iter().zip(&solid_length).any(|(offset, length)|
            offset.checked_add(*length).is_none_or(|end| end > brep_length as u64))
    {
        return None;
    }
    Some(occt_topology::StepXdeAssembly {
        definition_names,
        definition_solid_start,
        definition_solid_count,
        brep_bytes,
        solid_offset,
        solid_length,
        occurrence_names,
        occurrence_parent,
        occurrence_definition,
        occurrence_is_assembly,
        occurrence_transform,
    })
}

fn store_xde_cache(entry: &XdeCacheEntry, raw: &occt_topology::StepXdeAssembly) {
    let Some(parent) = entry.file.parent() else { return; };
    if std::fs::create_dir_all(parent).is_err() { return; }
    let encoded = encode_xde_cache(entry, raw);
    let temporary = entry.file.with_extension(format!("tmp{}", std::process::id()));
    if std::fs::write(&temporary, &encoded).is_err() {
        let _ = std::fs::remove_file(&temporary);
        return;
    }
    if std::fs::rename(&temporary, &entry.file).is_err() {
        let _ = std::fs::remove_file(&temporary);
        return;
    }
    let Ok(entries) = std::fs::read_dir(parent) else { return; };
    let mut cached: Vec<(std::time::SystemTime, u64, std::path::PathBuf)> = entries
        .filter_map(|item| item.ok())
        .filter(|item| item.path().extension().is_some_and(|extension| extension == "bin"))
        .filter_map(|item| {
            let metadata = item.metadata().ok()?;
            Some((metadata.modified().ok()?, metadata.len(), item.path()))
        })
        .collect();
    let mut total: u64 = cached.iter().map(|(_, length, _)| *length).sum();
    if total <= XDE_CACHE_MAX_BYTES { return; }
    cached.sort_by_key(|(modified, _, _)| *modified);
    for (_, length, path) in cached {
        if total <= XDE_CACHE_MAX_BYTES { break; }
        if path == entry.file { continue; }
        if std::fs::remove_file(&path).is_ok() { total = total.saturating_sub(length); }
    }
}

/// Read the XDE definition/occurrence tree through `occt-topology` instead of
/// `cadrum::Solid::read_step_assembly_instances`. The cadrum reader queries
/// `XCAFDoc_ColorTool` for every face of every definition and occurrence; on a
/// 78 MB / 1726-solid assembly those queries return no colors yet dominate the
/// import (~60-100 s). Drafton derives display colors from the IR, so the
/// color queries are skipped entirely; solids arrive as BinTools BREP blobs and
/// are rebuilt as `Solid`s here.
fn read_xde_assembly(path: &Path) -> Result<XdeAssembly, String> {
    let path_text = path.to_str().ok_or("STEP 文件路径不是有效 UTF-8")?;
    let cache_entry = xde_cache_entry(path);
    let cached = cache_entry.as_ref().and_then(|entry| {
        std::fs::read(&entry.file).ok().and_then(|bytes| decode_xde_cache(&bytes, entry))
    });
    let raw = match cached {
        Some(raw) => raw,
        None => {
            let raw = occt_topology::read_step_xde(path_text)
                .map_err(|error| format!("STEP/XDE Definition-Occurrence 解析失败：{error}"))?;
            if let Some(entry) = cache_entry.as_ref() { store_xde_cache(entry, &raw); }
            raw
        }
    };
    let definition_count = raw.definition_names.len();
    if raw.definition_solid_start.len() != definition_count
        || raw.definition_solid_count.len() != definition_count
    {
        return Err("STEP/XDE 定义元数据长度不一致".into());
    }
    let solid_count = raw.solid_offset.len();
    if raw.solid_length.len() != solid_count {
        return Err("STEP/XDE 实体元数据长度不一致".into());
    }
    let mut solids = Vec::with_capacity(solid_count);
    for index in 0..solid_count {
        let start = raw.solid_offset[index] as usize;
        let length = raw.solid_length[index] as usize;
        let end = start.checked_add(length)
            .filter(|end| *end <= raw.brep_bytes.len())
            .ok_or_else(|| format!("STEP/XDE 实体 {index} 的 BREP 数据越界"))?;
        let mut cursor = &raw.brep_bytes[start..end];
        let mut parsed = Solid::read_brep(&mut cursor)
            .map_err(|error| format!("STEP/XDE 实体 {index} 的 BREP 解析失败：{error:?}"))?;
        if parsed.len() != 1 {
            return Err(format!(
                "STEP/XDE 实体 {index} 的 BREP 包含 {} 个实体，期望 1 个",
                parsed.len()
            ));
        }
        solids.push(parsed.remove(0));
    }
    let mut definitions = Vec::with_capacity(definition_count);
    let mut remaining = solids.into_iter();
    let mut consumed = 0usize;
    for index in 0..definition_count {
        let start = raw.definition_solid_start[index] as usize;
        let count = raw.definition_solid_count[index] as usize;
        let end = start.checked_add(count).ok_or("STEP/XDE 定义实体范围溢出")?;
        if start != consumed || end > solid_count {
            return Err(format!("STEP/XDE 定义 {index} 的实体范围无效"));
        }
        let definition_solids: Vec<Solid> = remaining.by_ref().take(count).collect();
        consumed = end;
        definitions.push(XdeDefinition {
            id: index,
            name: raw.definition_names[index].clone(),
            solids: definition_solids,
        });
    }
    if consumed != solid_count {
        return Err("STEP/XDE 定义范围未覆盖全部实体".into());
    }
    let occurrence_count = raw.occurrence_names.len();
    if raw.occurrence_parent.len() != occurrence_count
        || raw.occurrence_definition.len() != occurrence_count
        || raw.occurrence_is_assembly.len() != occurrence_count
        || raw.occurrence_transform.len() != occurrence_count * 12
    {
        return Err("STEP/XDE 实例元数据长度不一致".into());
    }
    let mut nodes = Vec::with_capacity(occurrence_count);
    for index in 0..occurrence_count {
        let matrix = &raw.occurrence_transform[index * 12..index * 12 + 12];
        let transform = cadrum::DMat4::from_cols_array(&[
            matrix[0], matrix[4], matrix[8], 0.0,
            matrix[1], matrix[5], matrix[9], 0.0,
            matrix[2], matrix[6], matrix[10], 0.0,
            matrix[3], matrix[7], matrix[11], 1.0,
        ]);
        let parent = raw.occurrence_parent[index];
        let definition = raw.occurrence_definition[index];
        nodes.push(XdeNode {
            name: raw.occurrence_names[index].clone(),
            parent: (parent != u32::MAX).then_some(parent as usize),
            is_assembly: raw.occurrence_is_assembly[index] != 0,
            definition_id: (definition != u32::MAX).then_some(definition as usize),
            transform,
        });
    }
    Ok(XdeAssembly { definitions, nodes })
}

/// STEP -> CAD-IR import with phase progress reporting. `progress(phase, done, total)`
/// is called from the importing thread; `total == 0` marks an indeterminate phase.
pub fn import_step_with_progress<F: FnMut(&str, usize, usize)>(
    path: &Path,
    mut progress: F,
) -> Result<Document, String> {
    let import_started = Instant::now();
    let xde_started = Instant::now();
    progress("解析 STEP/XDE", 0, 0);
    let mut xde = read_xde_assembly(path)?;
    let xde_elapsed = xde_started.elapsed();
    if xde.nodes.is_empty() {
        return Err("STEP/XDE 没有装配节点。".into());
    }

    let file_name = path.file_name().and_then(|name| name.to_str())
        .unwrap_or("STEP 文档").to_string();
    let mut document = Document::new(SourceDocument {
        format: SourceFormat::Unknown,
        file_name: file_name.clone(),
        source_path: Some(path.to_string_lossy().into_owned()),
        source_version: Some("STEP/XDE".into()),
    });
    document.units = UnitSystem::Millimeter;

    let mut definition_ids = HashMap::<usize, ProductDefinitionId>::new();
    let mut next_definition_id = 1_u64;
    let mut next_geometry_id = 1_u64;
    let mut snapshot_elapsed = std::time::Duration::ZERO;
    let mut mesh_elapsed = std::time::Duration::ZERO;
    let mut snapshot_count = 0usize;
    let mut mesh_count = 0usize;
    let mut mesh_triangles = 0usize;

    // Preserve the independent occurrence placements before converting them
    // to parent-local IR matrices. The original STEP engine uses these world
    // placements to distinguish otherwise identical part definitions.
    let mut definition_placements=HashMap::<usize,Vec<cadrum::DMat4>>::new();
    for node in &xde.nodes {
        if let Some(id)=node.definition_id {
            definition_placements.entry(id).or_default().push(node.transform);
        }
    }

    // Create every part definition up front (in file order) so the geometry
    // workers can fill their geometry lists in parallel order without
    // reordering the document.
    let mut products: Vec<ProductDefinition> = Vec::with_capacity(xde.definitions.len());
    let mut job_meta: Vec<(usize, usize, usize)> = Vec::new();
    let mut job_solids: Vec<Solid> = Vec::new();
    for (definition_index, definition) in xde.definitions.iter_mut().enumerate() {
        let definition_id = ProductDefinitionId(next_definition_id);
        next_definition_id = next_definition_id.checked_add(1)
            .ok_or("product-definition ID space exhausted")?;
        definition_ids.insert(definition.id, definition_id);

        let mut product = ProductDefinition::new(definition_id, ProductDefinitionKind::Part);
        let decoded_definition_name = decode_step_escapes(&definition.name).trim().to_string();
        product.name = Some(if decoded_definition_name.is_empty() || is_generic_part_name(&decoded_definition_name) {
            format!("{} 零件", file_name)
        } else {
            decoded_definition_name
        });
        product.source_id = Some(cad_ir::SourceId {
            namespace: "step.xde.definition".into(),
            value: definition.id.to_string(),
        });
        products.push(product);

        let solid_count = definition.solids.len();
        for (solid_index, solid) in std::mem::take(&mut definition.solids).into_iter().enumerate() {
            job_meta.push((definition_index, solid_index, solid_count));
            job_solids.push(solid);
        }
    }

    struct SolidOutcome {
        size_hint: String,
        snapshot: Result<crate::step_snapshot::Snapshot, String>,
        mesh: Result<cad_ir::TriangleMesh, String>,
        /// Exact native OCCT shape serialized from the same in-memory XDE solid
        /// that produced the snapshot and the display mesh. Attached to the
        /// cad-IR geometry so the consumer can restore exact B-Rep without
        /// re-reading the STEP file or relaxing canonical topology checks.
        brep_bin: Result<Vec<u8>, String>,
        snapshot_elapsed: std::time::Duration,
        mesh_elapsed: std::time::Duration,
    }

    fn process_solid(solid: &Solid) -> SolidOutcome {
        let size_hint = solid_size_hint(solid);
        let snapshot_started = Instant::now();
        let snapshot = crate::step_snapshot::extract(solid);
        let snapshot_elapsed = snapshot_started.elapsed();
        let mesh_started = Instant::now();
        let mesh = tessellated_mesh(solid);
        let mesh_elapsed = mesh_started.elapsed();
        let mut brep_bytes = Vec::new();
        let brep_bin = Solid::write_brep(std::iter::once(solid), &mut brep_bytes)
            .map(|_| brep_bytes)
            .map_err(|error| format!("OCCT BREP serialization failed: {error:?}"));
        SolidOutcome { size_hint, snapshot, mesh, brep_bin, snapshot_elapsed, mesh_elapsed }
    }

    let total_jobs = job_meta.len();
    let worker_count = if total_jobs <= 1 {
        1
    } else {
        std::thread::available_parallelism()
            .map(|value| value.get())
            .unwrap_or(1)
            .clamp(1, 8)
            .min(total_jobs)
    };
    let parallel_started = Instant::now();
    let mut applied_jobs = 0usize;
    {
        let definitions = &xde.definitions;
        let definition_placements = &definition_placements;
        let mut apply_outcome = |job_index: usize, outcome: SolidOutcome| -> Result<(), String> {
            let (definition_index, solid_index, solid_count) = job_meta[job_index];
            let definition = &definitions[definition_index];
            let definition_id = *definition_ids.get(&definition.id)
                .ok_or_else(|| format!("XDE definition {} has no product definition", definition.id))?;
            snapshot_elapsed += outcome.snapshot_elapsed;
            match outcome.snapshot {
                Ok(snapshot) => {
                    snapshot_count += 1;
                    let geometry_name = friendly_geometry_name(&definition.name, solid_index, solid_count, &outcome.size_hint);
                    let identity_reference = crate::step_upstream::definition_reference(
                        &snapshot, definition.id, solid_index, solid_count,
                        definition_placements.get(&definition.id).map(Vec::as_slice).unwrap_or_default(),
                    );
                    // Keep the exact CAD-IR topology and a display mesh together.
                    // Triangle face IDs are mapped through the verified native-face
                    // bijection from this same local Definition solid.
                    mesh_elapsed += outcome.mesh_elapsed;
                    mesh_count += 1;
                    let data = match outcome.mesh {
                        Ok(mesh) => {
                            mesh_triangles += mesh.indices.len() / 3;
                            let reverse_faces: HashMap<u64, cad_ir::topology::TopologyId> =
                                snapshot.faces.iter().map(|(source, native)| (*native, *source)).collect();
                            let triangle_face_map = mesh.source_face_ids.iter()
                                .map(|native| reverse_faces.get(native).copied()).collect();
                            let vertex_count = mesh.positions.len();
                            GeometryData::Hybrid {
                                mesh,
                                brep: snapshot.brep,
                                triangle_face_map,
                                vertex_topology_map: vec![None; vertex_count],
                                edge_topology_map: Vec::new(),
                            }
                        }
                        Err(mesh_error) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_mesh_unavailable".into(),
                                message: format!("Definition {} / solid {}: B-Rep retained but display tessellation failed: {}", definition.id, solid_index + 1, mesh_error),
                                source_id: None,
                            });
                            GeometryData::BRep(snapshot.brep)
                        }
                    };
                    let geometry_id = GeometryId(next_geometry_id);
                    next_geometry_id = next_geometry_id.checked_add(1)
                        .ok_or("geometry ID space exhausted")?;
                    document.geometries.insert(geometry_id, Geometry {
                        source_id: Some(cad_ir::SourceId {
                            namespace: "step.xde.geometry".into(),
                            value: format!("{}:{solid_index}", definition.id),
                        }),
                        material: None,
                        name: Some(geometry_name),
                        data,
                        properties: Vec::new(),
                    });
                    let frame_attributes=snapshot.frames.to_attributes(geometry_id,document.source.format.clone());
                    if !frame_attributes.attributes.is_empty(){document.native_attributes.push(frame_attributes);}
                    match outcome.brep_bin {
                        Ok(bytes) if !bytes.is_empty() => {
                            use cad_ir::attributes::{AttributeExactness, AttributeOwner, NativeAttribute, NativeAttributeSet, NativeValue};
                            document.native_attributes.push(NativeAttributeSet {
                                owner: AttributeOwner::Geometry(geometry_id),
                                format: document.source.format.clone(),
                                namespace: "occt.brep".into(),
                                object_type: Some("TopoDS_Compound".into()),
                                attributes: vec![NativeAttribute {
                                    name: "brep_bin".into(),
                                    value: NativeValue::Bytes(bytes),
                                    source: None,
                                    exactness: AttributeExactness::SourceExact,
                                }],
                            });
                        }
                        Ok(_) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.brep_payload_empty".into(),
                                message: format!("Definition {} / solid {}: native BREP serialization produced an empty payload", definition.id, solid_index + 1),
                                source_id: None,
                            });
                        }
                        Err(error) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.brep_payload_unavailable".into(),
                                message: format!("Definition {} / solid {}: {error}", definition.id, solid_index + 1),
                                source_id: None,
                            });
                        }
                    }
                    crate::step_upstream::store_reference(&mut document,geometry_id,identity_reference);
                    products[definition_index].geometries.push(geometry_id);
                }
                Err(error) => {
                    // Keep the component visible even when the current exact
                    // topology bridge cannot yet express a NURBS/degenerate case.
                    // Mesh fallback is display-only and is never sent to B-Rep
                    // feature recognition.
                    let geometry_name = friendly_geometry_name(&definition.name, solid_index, solid_count, &outcome.size_hint);
                    mesh_elapsed += outcome.mesh_elapsed;
                    mesh_count += 1;
                    match outcome.mesh {
                        Ok(mesh) => {
                            mesh_triangles += mesh.indices.len() / 3;
                            let geometry_id = GeometryId(next_geometry_id);
                            next_geometry_id = next_geometry_id.checked_add(1)
                                .ok_or("geometry ID space exhausted")?;
                            document.geometries.insert(geometry_id, Geometry {
                                source_id: Some(cad_ir::SourceId {
                                    namespace: "step.xde.display-mesh".into(),
                                    value: format!("{}:{solid_index}", definition.id),
                                }),
                                material: None,
                                name: Some(format!("{geometry_name}（仅显示网格，保留精确壳）")),
                                data: GeometryData::TriangleMesh(mesh),
                                properties: Vec::new(),
                            });
                            // A legal open shell must retain its exact native OCCT
                            // geometry even when the canonical B-Rep snapshot rejects
                            // it. Attach the same in-memory XDE shape as a payload;
                            // the consumer restores it without relaxing validation.
                            if let Ok(bytes) = outcome.brep_bin.as_ref() {
                                if !bytes.is_empty() {
                                    use cad_ir::attributes::{AttributeExactness, AttributeOwner, NativeAttribute, NativeAttributeSet, NativeValue};
                                    document.native_attributes.push(NativeAttributeSet {
                                        owner: AttributeOwner::Geometry(geometry_id),
                                        format: document.source.format.clone(),
                                        namespace: "occt.brep".into(),
                                        object_type: Some("TopoDS_Compound".into()),
                                        attributes: vec![NativeAttribute {
                                            name: "brep_bin".into(),
                                            value: NativeValue::Bytes(bytes.clone()),
                                            source: None,
                                            exactness: AttributeExactness::SourceExact,
                                        }],
                                    });
                                }
                            }
                            crate::step_upstream::store_reference(&mut document, geometry_id, serde_json::json!({
                                "xde_definition_id": definition.id,
                                "xde_solid_index": solid_index,
                                "xde_solid_count": solid_count,
                                "recovery": "open_shell_display_mesh",
                            }));
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_brep_unavailable".into(),
                                message: format!(
                                    "Definition {} ('{}'), solid {}: native B-Rep extraction failed; retained display mesh only: {}",
                                    definition.id, definition.name, solid_index + 1, error
                                ),
                                source_id: Some(cad_ir::SourceId {
                                    namespace: "step.xde.geometry".into(),
                                    value: format!("{}:{solid_index}", definition.id),
                                }),
                            });
                            products[definition_index].geometries.push(geometry_id);
                        }
                        Err(mesh_error) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_geometry_unavailable".into(),
                                message: format!(
                                    "Definition {} ('{}'), solid {}: B-Rep bridge failed ({}) and display meshing failed ({})",
                                    definition.id, definition.name, solid_index + 1, error, mesh_error
                                ),
                                source_id: None,
                            });
                        }
                    }
                }
            }
            applied_jobs += 1;
            progress("转换 B-Rep 与网格", applied_jobs, total_jobs);
            Ok(())
        };

        if total_jobs <= 1 {
            for (job_index, solid) in job_solids.iter().enumerate() {
                let outcome = process_solid(solid);
                apply_outcome(job_index, outcome)?;
            }
        } else {
            // Schedule the largest solids first: a single 2k-face solid takes
            // several seconds, so leaving it at the tail of the queue after all
            // small parts have finished dominated the parallel wall time.
            let mut schedule: Vec<(usize, usize)> = job_solids.iter().enumerate()
                .map(|(index, solid)| (solid.iter_face().count(), index))
                .collect();
            schedule.sort_by(|a, b| b.0.cmp(&a.0));
            let queue_order: Vec<usize> = schedule.into_iter().map(|(_, index)| index).collect();
            let slots: Mutex<Vec<Option<Solid>>> = Mutex::new(job_solids.into_iter().map(Some).collect());
            let queue: Mutex<std::collections::VecDeque<usize>> = Mutex::new(queue_order.into_iter().collect());
            let (result_tx, result_rx) = std::sync::mpsc::channel::<(usize, SolidOutcome)>();
            std::thread::scope(|scope| {
                for _ in 0..worker_count {
                    let tx = result_tx.clone();
                    let slots = &slots;
                    let queue = &queue;
                    scope.spawn(move || loop {
                        let Some(job_index) = queue.lock().unwrap().pop_front() else { break };
                        let Some(solid) = slots.lock().unwrap()[job_index].take() else { continue };
                        let outcome = process_solid(&solid);
                        if tx.send((job_index, outcome)).is_err() { break; }
                    });
                }
                drop(result_tx);
                let mut ready: std::collections::BTreeMap<usize, SolidOutcome> = std::collections::BTreeMap::new();
                let mut next_job = 0usize;
                while let Ok((job_index, outcome)) = result_rx.recv() {
                    ready.insert(job_index, outcome);
                    while let Some(outcome) = ready.remove(&next_job) {
                        if let Err(error) = apply_outcome(next_job, outcome) {
                            // Drain the remaining results so workers are not blocked on send.
                            while result_rx.recv().is_ok() {}
                            return Err(error);
                        }
                        next_job += 1;
                    }
                }
                if next_job != total_jobs {
                    return Err(format!(
                        "STEP 并行转换提前结束：已处理 {next_job}/{total_jobs} 个实体（工作线程异常退出）"
                    ));
                }
                Ok(())
            })?;
        }
    }

    let parallel_wall = parallel_started.elapsed();
    document.product_definitions = products;

    // Each XDE assembly node becomes one CAD-IR occurrence. Part occurrences
    // reference the shared product definition; assembly nodes get their own
    // structural definition. XDE matrices are world transforms, so convert
    // them to parent-relative transforms before storing them in the IR.
    let mut occurrence_ids = Vec::with_capacity(xde.nodes.len());
    let mut world_transforms: Vec<cadrum::DMat4> = Vec::with_capacity(xde.nodes.len());
    let mut occurrence_definition_ids = Vec::with_capacity(xde.nodes.len());

    for (index, node) in xde.nodes.iter().enumerate() {
        let definition_id = if let Some(source_definition_id) = node.definition_id {
            *definition_ids.get(&source_definition_id)
                .ok_or_else(|| format!("XDE node {index} references missing definition {source_definition_id}"))?
        } else {
            let id = ProductDefinitionId(next_definition_id);
            next_definition_id = next_definition_id.checked_add(1)
                .ok_or("product-definition ID space exhausted")?;
            let kind = if node.is_assembly { ProductDefinitionKind::Assembly } else { ProductDefinitionKind::Object };
            let mut product = ProductDefinition::new(id, kind);
            product.name = Some(friendly_node_name(&node.name, node.is_assembly));
            product.source_id = Some(cad_ir::SourceId {
                namespace: "step.xde.structural-definition".into(),
                value: index.to_string(),
            });
            document.product_definitions.push(product);
            id
        };

        let occurrence_id = OccurrenceId(index as u64 + 1);
        let world = node.transform;
        if !world.is_finite() {
            return Err(format!("XDE occurrence {index} has a non-finite transform"));
        }
        let relative = if let Some(parent) = node.parent {
            let parent_world = *world_transforms.get(parent)
                .ok_or_else(|| format!("XDE occurrence {index} has invalid parent {parent}"))?;
            parent_world.inverse() * world
        } else {
            world
        };
        if !relative.is_finite() {
            return Err(format!("XDE occurrence {index} has an invalid parent-relative transform"));
        }

        let mut occurrence = ComponentOccurrence::new(occurrence_id, definition_id);
        occurrence.parent = node.parent.map(|parent| OccurrenceId(parent as u64 + 1));
        occurrence.transform = Transform::from_column_major(relative.to_cols_array());
        occurrence.name = Some(friendly_node_name(&node.name, node.is_assembly));
        occurrence.source_id = Some(cad_ir::SourceId {
            namespace: "step.xde.occurrence".into(),
            value: index.to_string(),
        });
        document.occurrences.push(occurrence);
        occurrence_ids.push(occurrence_id);
        world_transforms.push(world);
        occurrence_definition_ids.push(definition_id);
    }

    for (occurrence_id, definition_id) in occurrence_ids.into_iter().zip(occurrence_definition_ids) {
        let definition = document.product_definitions.iter_mut()
            .find(|definition| definition.id == definition_id)
            .ok_or_else(|| format!("missing product definition {:?}", definition_id))?;
        definition.occurrences.push(occurrence_id);
    }

    // The single format-neutral Consumer performs the authoritative full
    // Document validation immediately after this adapter returns. Validating
    // here as well repeated the entire topology walk for every imported STEP.
    document.diagnostics.push(cad_ir::Diagnostic {
        severity: cad_ir::DiagnosticSeverity::Info,
        code: "step.import.performance".into(),
        message: format!(
            "STEP import timing: XDE={:.3}s; B-Rep+tessellation={:.3}s wall / {} threads (cpu: snapshots {} / {:.3}s, tessellations {} / {:.3}s); triangles={}; total={:.3}s",
            xde_elapsed.as_secs_f64(), parallel_wall.as_secs_f64(), worker_count,
            snapshot_count, snapshot_elapsed.as_secs_f64(),
            mesh_count, mesh_elapsed.as_secs_f64(), mesh_triangles,
            import_started.elapsed().as_secs_f64()
        ),
        source_id: None,
    });
    Ok(document)
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn definition_display_mesh_preserves_triangle_face_identity() {
        let solid = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let mesh = tessellated_mesh(&solid).expect("cube should tessellate");
        assert!(!mesh.positions.is_empty());
        assert_eq!(mesh.positions.len(), mesh.normals.len());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert_eq!(mesh.source_face_ids.len(), mesh.indices.len() / 3);
        assert_eq!(mesh.triangle_materials.len(), mesh.indices.len() / 3);
        assert!(mesh.indices.iter().all(|index| (*index as usize) < mesh.positions.len()));
    }

    #[test]
    fn xde_cache_roundtrip_and_rejects_stale_entries() {
        let raw = occt_topology::StepXdeAssembly {
            definition_names: vec!["法兰盘".into(), "轴".into()],
            definition_solid_start: vec![0, 1],
            definition_solid_count: vec![1, 1],
            brep_bytes: vec![1, 2, 3, 4, 5, 6, 7, 8],
            solid_offset: vec![0, 4],
            solid_length: vec![4, 4],
            occurrence_names: vec!["Assembly".into(), "法兰盘".into(), "轴".into()],
            occurrence_parent: vec![u32::MAX, 0, 0],
            occurrence_definition: vec![u32::MAX, 0, 1],
            occurrence_is_assembly: vec![1, 0, 0],
            occurrence_transform: (0..36).map(|value| value as f64 * 0.5).collect(),
        };
        let entry = XdeCacheEntry {
            file: std::env::temp_dir().join("drafton-xde-cache-test.bin"),
            identity: "C:/models/test.step".into(),
            size: 1234,
            mtime_ns: 5678,
        };
        let encoded = encode_xde_cache(&entry, &raw);
        let decoded = decode_xde_cache(&encoded, &entry).expect("valid cache entry");
        assert_eq!(decoded.definition_names, raw.definition_names);
        assert_eq!(decoded.brep_bytes, raw.brep_bytes);
        assert_eq!(decoded.solid_offset, raw.solid_offset);
        assert_eq!(decoded.occurrence_transform, raw.occurrence_transform);
        let stale = XdeCacheEntry { file: entry.file.clone(), identity: entry.identity.clone(), size: 1234, mtime_ns: 9999 };
        assert!(decode_xde_cache(&encoded, &stale).is_none());
        let truncated = &encoded[..encoded.len() - 1];
        assert!(decode_xde_cache(truncated, &entry).is_none());
    }

    #[test]
    fn step_unicode_names_decode_and_generic_names_are_localised() {
        assert_eq!(decode_step_escapes("135-4-HP740 \\X2\\5F275C4F\\X0\\740"), "135-4-HP740 弧屏740");
        assert_eq!(decode_step_escapes("\\X2\\80CC677F\\X0\\"), "背板");
        assert_eq!(decode_step_escapes("\\X2\\53CC\\X0\\D\\X2\\80F66761901A957F\\X0\\"), "双D胶条通长");
        assert_eq!(decode_step_escapes("A\\\\B"), "A\\B");
        assert_eq!(decode_step_escapes("\\X\\E9"), "é");
        assert_eq!(decode_step_escapes("plain"), "plain");
        assert!(is_generic_part_name("COMPOUND"));
        assert!(is_generic_part_name("Open CASCADE STEP translator 8.0 1.1"));
        assert!(!is_generic_part_name("法兰盘"));
        assert_eq!(friendly_node_name("COMPOUND", false), "实体组");
        assert_eq!(friendly_geometry_name("COMPOUND", 146, 181, "120×80×20"), "实体 147（120×80×20 mm）");
        assert_eq!(friendly_geometry_name("135-4-HP740 \\X2\\5F275C4F\\X0\\740", 0, 1, "10×8×5"), "135-4-HP740 弧屏740");
        assert_eq!(friendly_geometry_name("法兰盘", 1, 3, "60×40×12"), "法兰盘 · 实体 2（60×40×12 mm）");
    }
}
