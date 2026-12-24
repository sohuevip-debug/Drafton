//! Drafton drawing engine: deterministic post-processing and boundary reconstruction
//! for mapped HLR output. Haecceity is preferred; OCCT remains a comparison/fallback backend.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::machining::legacy_quiddity::{
    BRepProjectedCurve, ProjectionCurveClass, ProjectionCurveId, ProjectionSource, ProjectionView,
};
use cad_ir::topology::TopologyId;
use quiddity::kernel::hlr::Exact;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum DrawingLineClass {
    VisibleOutline,
    VisibleSharp,
    VisibleSmooth,
    VisibleOther,
    HiddenOutline,
    HiddenSharp,
    HiddenSmooth,
    HiddenOther,
}

impl DrawingLineClass {
    pub const fn is_hidden(self) -> bool {
        matches!(
            self,
            Self::HiddenOutline | Self::HiddenSharp | Self::HiddenSmooth | Self::HiddenOther
        )
    }
}

#[derive(Clone, Debug)]
pub struct DrawingCurve {
    pub source: ProjectionSource,
    pub source_topology_ids: Vec<TopologyId>,
    pub source_entities: Vec<ProjectionSource>,
    pub view: ProjectionView,
    pub line_class: DrawingLineClass,
    pub points: Vec<[f64; 2]>,
    /// Original Haecceity interval, kept independent of drawing endpoint cleanup.
    pub exact: Option<Exact>,
    pub source_segments: Vec<ProjectionCurveId>,
    pub original_segment_count: usize,
}

#[derive(Clone, Debug, Default)]
pub struct DrawingDiagnostics {
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub input_curves: usize,
    pub output_curves: usize,
    pub removed_duplicates: usize,
    pub removed_degenerate: usize,
    pub snapped_endpoints: usize,
    pub closed_loops: usize,
    pub open_chains: usize,
    pub branched_nodes: usize,
    pub messages: Vec<String>,
}

#[derive(Clone, Debug, Default)]
pub struct DrawingView {
    pub view: Option<ProjectionView>,
    pub curves: Vec<DrawingCurve>,
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub closed_loops: Vec<Vec<usize>>,
    pub diagnostics: DrawingDiagnostics,
}

#[allow(dead_code)] // Legacy pixel-based SVG API retained for reference regression.
#[derive(Clone, Debug, Default)]
pub struct DrawingSheet {
    pub views: Vec<DrawingView>,
}

#[allow(dead_code)]
impl DrawingSheet {
    /// Export a third-angle orthographic sheet with one shared drawing scale.
    /// Front/Top share their X origin and scale; Front/Right share their Z
    /// origin and scale. Isometric occupies the upper-right cell.
    pub fn to_svg(&self, width: u32, height: u32) -> Result<String, String> {
        if width < 400 || height < 300 {
            return Err("SVG 图纸尺寸至少为 400 × 300。".into());
        }
        if self.views.len() != 4 {
            return Err("工程图必须且只能包含主视、俯视、右视和等轴测四个视图。".into());
        }

        // A fixed layout prevents caller iteration order from changing the
        // engineering projection arrangement: Top / Isometric above
        // Front / Right (third-angle projection).
        let layout = [
            (ProjectionView::Top, 0usize, 0usize),
            (ProjectionView::Isometric, 1, 0),
            (ProjectionView::Front, 0, 1),
            (ProjectionView::Right, 1, 1),
        ];
        let mut ordered = Vec::with_capacity(4);
        for (kind, col, row) in layout {
            let mut matches = self.views.iter().filter(|view| view.view == Some(kind));
            let view = matches.next().ok_or_else(|| {
                format!("工程图缺少 {}。", kind.label())
            })?;
            if matches.next().is_some() {
                return Err(format!("工程图包含重复的 {}。", kind.label()));
            }
            ordered.push((kind, col, row, view));
        }

        // The shared Haecceity cameras already give consistently oriented drawing axes.
        let map_point = |_kind: ProjectionView, point: [f64; 2]| point;

        let mut bounds = Vec::with_capacity(4);
        let mut max_span_x: f64 = 0.0;
        let mut max_span_y: f64 = 0.0;
        for (kind, _, _, view) in &ordered {
            let mut min = [f64::INFINITY; 2];
            let mut max = [f64::NEG_INFINITY; 2];
            for curve in &view.curves {
                for point in &curve.points {
                    if !point[0].is_finite() || !point[1].is_finite() {
                        return Err(format!("{} 包含 NaN/Inf 投影坐标，拒绝导出。", kind.label()));
                    }
                    let point = map_point(*kind, *point);
                    min[0] = min[0].min(point[0]);
                    min[1] = min[1].min(point[1]);
                    max[0] = max[0].max(point[0]);
                    max[1] = max[1].max(point[1]);
                }
            }
            if min[0].is_finite() && min[1].is_finite() && max[0].is_finite() && max[1].is_finite() {
                max_span_x = max_span_x.max((max[0] - min[0]).max(1.0e-9));
                max_span_y = max_span_y.max((max[1] - min[1]).max(1.0e-9));
                bounds.push(Some((min, max)));
            } else {
                bounds.push(None);
            }
        }
        if bounds.iter().all(Option::is_none) {
            return Err("四个工程视图均没有可导出的投影曲线。".into());
        }

        let cell_w = width as f64 / 2.0;
        let cell_h = height as f64 / 2.0;
        let margin = 28.0;
        let scale = ((cell_w - margin * 2.0) / max_span_x)
            .min((cell_h - margin * 2.0) / max_span_y);
        if !scale.is_finite() || scale <= 0.0 {
            return Err("工程视图范围超出 SVG 图纸可用区域。".into());
        }

        let mut svg = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}"><rect width="100%" height="100%" fill="white"/>"#
        );
        for (index, (kind, col, row, view)) in ordered.iter().enumerate() {
            let ox = *col as f64 * cell_w;
            let oy = *row as f64 * cell_h;
            svg.push_str(&format!(
                r##"<g transform="translate({ox:.3} {oy:.3})"><rect x="0.5" y="0.5" width="{:.3}" height="{:.3}" fill="none" stroke="#b8b8b8" stroke-width="0.7"/>"##,
                cell_w - 1.0, cell_h - 1.0
            ));
            svg.push_str(&format!(
                r##"<text x="12" y="20" font-family="sans-serif" font-size="12" fill="#333">{}</text>"##,
                kind.label()
            ));

            if let Some((min, max)) = bounds[index] {
                let draw_w = (max[0] - min[0]).max(1.0e-9) * scale;
                let draw_h = (max[1] - min[1]).max(1.0e-9) * scale;
                let tx = (cell_w - draw_w) * 0.5 - min[0] * scale;
                let ty = (cell_h - draw_h) * 0.5 + max[1] * scale;
                svg.push_str(&format!(
                    r#"<g transform="translate({tx:.6} {ty:.6}) scale({scale:.8} {:.8})">"#,
                    -scale
                ));
                for curve in &view.curves {
                    if curve.points.len() < 2 { continue; }
                    let (stroke, dash, stroke_width) = match curve.line_class {
                        DrawingLineClass::VisibleOutline => ("#111111", "", 0.30),
                        DrawingLineClass::VisibleSharp => ("#222222", "", 0.24),
                        DrawingLineClass::VisibleSmooth => ("#444444", "", 0.20),
                        DrawingLineClass::VisibleOther => ("#222222", "", 0.18),
                        DrawingLineClass::HiddenOutline
                        | DrawingLineClass::HiddenSharp
                        | DrawingLineClass::HiddenSmooth
                        | DrawingLineClass::HiddenOther => ("#777777", " stroke-dasharray=\"1.8 1.2\"", 0.18),
                    };
                    let mut path = String::new();
                    for (point_index, point) in curve.points.iter().enumerate() {
                        let point = map_point(*kind, *point);
                        if point_index == 0 {
                            path.push_str(&format!("M {:.6} {:.6}", point[0], point[1]));
                        } else {
                            path.push_str(&format!(" L {:.6} {:.6}", point[0], point[1]));
                        }
                    }
                    let source_ids = curve.source_topology_ids.iter()
                        .map(|id| id.0.to_string()).collect::<Vec<_>>().join(" ");
                    let source_kinds = curve.source_entities.iter()
                        .map(|source| match source {
                            ProjectionSource::Edge(_) => "edge",
                            ProjectionSource::Face(_) => "face",
                        })
                        .collect::<Vec<_>>().join(",");
                    svg.push_str(&format!(
                        r#"<path d="{path}" data-source-topology-ids="{source_ids}" data-source-kinds="{source_kinds}" fill="none" stroke="{stroke}" stroke-width="{stroke_width}"{dash}/>"#
                    ));
                }
                svg.push_str("</g>");
            } else {
                svg.push_str(r##"<text x="12" y="42" font-family="sans-serif" font-size="10" fill="#888">无可绘制曲线</text>"##);
            }
            svg.push_str("</g>");
        }
        svg.push_str("</svg>");
        Ok(svg)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DrawingTolerance {
    /// Linear tolerance in millimetres. This is a drawing/topology joining
    /// tolerance, not a licence to alter the source B-Rep.
    pub endpoint_mm: f64,
    /// Segments shorter than this are discarded as projection noise.
    pub minimum_segment_mm: f64,
    /// Quantisation tolerance used only for deterministic duplicate detection.
    pub duplicate_mm: f64,
}

impl Default for DrawingTolerance {
    fn default() -> Self {
        Self {
            endpoint_mm: 1.0e-3,
            minimum_segment_mm: 1.0e-5,
            duplicate_mm: 1.0e-5,
        }
    }
}

impl DrawingTolerance {
    pub fn validate(self) -> Result<Self, String> {
        for (name, value) in [
            ("endpoint_mm", self.endpoint_mm),
            ("minimum_segment_mm", self.minimum_segment_mm),
            ("duplicate_mm", self.duplicate_mm),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(format!("绘图容差 {name} 必须是有限正数。"));
            }
        }
        if self.minimum_segment_mm > self.endpoint_mm {
            return Err("最短线段阈值不能大于端点合并容差。".into());
        }
        Ok(self)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct PointKey(i64, i64);

fn point_key(point: [f64; 2], tolerance: f64) -> Result<PointKey, String> {
    if !point[0].is_finite() || !point[1].is_finite() {
        return Err("投影曲线包含非有限坐标。".into());
    }
    let x = (point[0] / tolerance).round();
    let y = (point[1] / tolerance).round();
    if x < i64::MIN as f64 || x > i64::MAX as f64
        || y < i64::MIN as f64 || y > i64::MAX as f64
    {
        return Err("投影坐标超出绘图量化索引范围。".into());
    }
    Ok(PointKey(x as i64, y as i64))
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn canonical_polyline_key(points: &[[f64; 2]], tolerance: f64) -> Result<Vec<PointKey>, String> {
    let forward = points.iter().map(|p| point_key(*p, tolerance)).collect::<Result<Vec<_>, _>>()?;
    let reverse = forward.iter().rev().copied().collect::<Vec<_>>();
    Ok(if reverse < forward { reverse } else { forward })
}

fn classify(curve: &BRepProjectedCurve) -> DrawingLineClass {
    if !curve.visible {
        return match curve.class {
            ProjectionCurveClass::Smooth => DrawingLineClass::HiddenSmooth,
            ProjectionCurveClass::Outline => DrawingLineClass::HiddenOutline,
            ProjectionCurveClass::Sharp => DrawingLineClass::HiddenSharp,
            ProjectionCurveClass::Other => DrawingLineClass::HiddenOther,
        };
    }
    match curve.class {
        crate::machining::legacy_quiddity::ProjectionCurveClass::Smooth => DrawingLineClass::VisibleSmooth,
        crate::machining::legacy_quiddity::ProjectionCurveClass::Outline => DrawingLineClass::VisibleOutline,
        crate::machining::legacy_quiddity::ProjectionCurveClass::Sharp => DrawingLineClass::VisibleSharp,
        crate::machining::legacy_quiddity::ProjectionCurveClass::Other => DrawingLineClass::VisibleOther,
    }
}

fn source_ids(source: ProjectionSource) -> Vec<TopologyId> {
    match source {
        ProjectionSource::Edge(id) | ProjectionSource::Face(id) => vec![id],
    }
}

/// Publish original Haecceity visibility intervals without applying OCCT cleanup.
/// Coincident curves may refer to distinct faces/edges or visibility intervals.
/// Preserve all original samples, exact curves, classes and typed segment IDs.
/// Original HLR contract: an exact interval runs from the first sampled
/// projected point to the last. Validate the correspondence without fitting,
/// reversing, snapping, or replacing either representation.
pub(crate) fn validate_native_exact(exact:&Exact,points:&[[f64;2]])->Result<(),String>{
    if points.len()<2{return Err("Haecceity exact interval lacks sampled endpoints".into());}
    let (first,last)=exact.range();
    if !first.is_finite()||!last.is_finite(){return Err("Haecceity exact interval parameters are nonfinite".into());}
    let ends=[exact.at(first),exact.at(last)];
    let samples=[points[0],points[points.len()-1]];
    if ends.iter().chain(samples.iter()).flatten().any(|v|!v.is_finite()){
        return Err("Haecceity exact interval endpoints are nonfinite".into());
    }
    for (end,sample) in ends.iter().zip(samples){
        let scale=end.iter().chain(sample.iter()).fold(1.0_f64,|a,b|a.max(b.abs()));
        // Haecceity pins a sampled stretch's ends to the edge's vertices, which a
        // STEP file may leave a few 1e-4 mm off the curve (its own chord tolerance
        // is 2e-4 mm), while the exact interval ends at the curve parameter of
        // those vertices. Accept that documented sampling offset; a reversed,
        // shifted or foreign interval still fails by orders of magnitude.
        let tol=1e-3_f64.max(scale*1e-12);
        if (end[0]-sample[0]).hypot(end[1]-sample[1])>tol{
            return Err("Haecceity exact interval disagrees with original sampled endpoints".into());
        }
    }
    Ok(())
}

pub fn preserve_native_curves(
    curves: &[BRepProjectedCurve],
    view: ProjectionView,
) -> Result<(Vec<DrawingCurve>, DrawingDiagnostics), String> {
    let mut seen = BTreeSet::new();
    let mut output = Vec::with_capacity(curves.len());
    for curve in curves {
        if curve.id.view != view || curve.id.source != curve.source
            || curve.id.segment_index != curve.segment_index
            || !seen.insert(curve.id) {
            return Err(format!("Invalid or duplicate Haecceity projection ID: {:?}", curve.id));
        }
        if curve.points.len() < 2 || curve.points.iter().flatten().any(|v| !v.is_finite()) {
            return Err(format!("Invalid Haecceity projection points: {:?}", curve.id));
        }
        if let Some(exact)=&curve.exact{validate_native_exact(exact,&curve.points).map_err(|e|format!("{e}: {:?}",curve.id))?;}
        output.push(DrawingCurve {
            source: curve.source,
            source_topology_ids: source_ids(curve.source),
            source_entities: vec![curve.source],
            view,
            line_class: classify(curve),
            points: curve.points.clone(),
            exact: curve.exact.clone(),
            source_segments: vec![curve.id],
            original_segment_count: 1,
        });
    }
    let diagnostics = DrawingDiagnostics {
        input_curves: curves.len(),
        output_curves: output.len(),
        ..Default::default()
    };
    Ok((output, diagnostics))
}

/// Native solid dihedrals and conservative shell G1 classification, in HLR edge order.
pub fn classify_occt_adjacencies(
    solids: &[cadrum::Solid],
    shells: &[cadrum::Shell],
    ids: &HashMap<TopologyId, u64>,
) -> Result<BTreeMap<TopologyId, crate::topology::EdgeAdjacencyKind>, String> {
    use crate::topology::EdgeAdjacencyKind as Kind;
    let mut reverse = HashMap::new();
    for (&id, &native) in ids {
        if reverse.insert(native, id).is_some() { return Err("Ambiguous OCCT edge identity".into()); }
    }
    let mut result = BTreeMap::new();
    // Serialize each solid separately, preventing compound traversal ambiguities.
    for solid in solids {
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([solid], &mut payload)
            .map_err(|e| format!("OCCT solid serialization failed: {e:?}"))?;
        let kinds = occt_topology::classify_solid_edges(&payload)?;
        let edges = solid.iter_edge().collect::<Vec<_>>();
        if kinds.len() != edges.len() { return Err("OCCT edge traversal count mismatch".into()); }
        for (edge, kind) in edges.into_iter().zip(kinds) {
            let id = *reverse.get(&edge.id()).ok_or("Unmapped OCCT Edge")?;
            let kind = match kind { 1 => Kind::Convex, 2 => Kind::Concave, 3 => Kind::Smooth, _ => Kind::Unknown };
            if result.insert(id, kind).is_some() { return Err("Repeated CAD-IR edge identity".into()); }
        }
    }
    for shell in shells {
        let mut payload = Vec::new();
        cadrum::Shell::write_brep([shell], &mut payload)
            .map_err(|e| format!("OCCT shell serialization failed: {e:?}"))?;
        let kinds = occt_topology::classify_shell_edges(&payload)?;
        let mut seen = std::collections::HashSet::new();
        let mut edges = Vec::new();
        for face in shell.iter_face() {
            for edge in face.iter_edge() {
                if seen.insert(edge.id()) { edges.push(edge.id()); }
            }
        }
        if kinds.len() != edges.len() { return Err("OCCT shell edge traversal count mismatch".into()); }
        for (native_id, kind) in edges.into_iter().zip(kinds) {
            let id = *reverse.get(&native_id).ok_or("Unmapped OCCT shell Edge")?;
            let kind = if kind == 3 { Kind::Smooth } else { Kind::Unknown };
            if result.insert(id, kind).is_some() { return Err("Repeated CAD-IR edge identity".into()); }
        }
    }
    Ok(result)
}

/// Run native OCCT HLR on the exact solids retained by the CAD-IR consumer.
/// Cadrum and this adapter deliberately reproduce the same per-solid
/// TopExp::MapShapes / TopExp_Explorer traversal after B-Rep serialization.
/// Counts are checked before positional source-index resolution; missing or
/// ambiguous CAD-IR -> OCCT TShape mappings fail closed rather than guessing.
pub fn project_occt_views_with_source(
    solids: &[cadrum::Solid],
    shells: &[cadrum::Shell],
    occt_edge_ids: &HashMap<TopologyId, u64>,
    occt_face_ids: &HashMap<TopologyId, u64>,
    unit_scale_to_mm: f64,
    views: &[ProjectionView],
) -> Result<Vec<(ProjectionView, Vec<BRepProjectedCurve>)>, String> {
    use std::collections::{HashMap as Map, HashSet};

    if solids.is_empty() && shells.is_empty() {
        return Err("CAD-IR geometry has no restored OCCT solids or shells; native HLR cannot run.".into());
    }
    if !unit_scale_to_mm.is_finite() || unit_scale_to_mm <= 0.0 {
        return Err("Native OCCT HLR requires a known positive CAD-IR unit scale.".into());
    }

    fn reverse_identity_map(
        map: &HashMap<TopologyId, u64>,
        kind: &str,
    ) -> Result<Map<u64, TopologyId>, String> {
        let mut reverse = Map::with_capacity(map.len());
        for (&topology_id, &tshape_id) in map {
            if let Some(previous) = reverse.insert(tshape_id, topology_id) {
                return Err(format!(
                    "Ambiguous CAD-IR {kind} identity: OCCT TShape {tshape_id} maps to both {} and {}.",
                    previous.0, topology_id.0
                ));
            }
        }
        Ok(reverse)
    }

    let edge_reverse = reverse_identity_map(occt_edge_ids, "Edge")?;
    let face_reverse = reverse_identity_map(occt_face_ids, "Face")?;

    // These traversal orders intentionally mirror Cadrum's OCCT bridge:
    // Each solid is traversed independently, matching Cadrum's solid_edges
    // IndexedMap and solid_faces TopExp_Explorer implementations exactly.
    let mut edge_sources = Vec::<TopologyId>::new();
    let mut face_sources = Vec::<TopologyId>::new();
    for solid in solids {
        for edge in solid.iter_edge() {
            let tshape_id = edge.id();
            let source = edge_reverse.get(&tshape_id).copied().ok_or_else(|| {
                format!("OCCT Edge TShape {tshape_id} has no unambiguous CAD-IR TopologyId mapping.")
            })?;
            edge_sources.push(source);
        }
        for face in solid.iter_face() {
            let tshape_id = face.id();
            let source = face_reverse.get(&tshape_id).copied().ok_or_else(|| {
                format!("OCCT Face TShape {tshape_id} has no unambiguous CAD-IR TopologyId mapping.")
            })?;
            face_sources.push(source);
        }
    }
    // Shell has no Solid::iter_edge(); reproduce Cadrum's TopExp::MapShapes
    // order by visiting faces in TopExp_Explorer order and taking each face's
    // IndexedMap edges once. Repeated TShapes with different Locations remain
    // fail-closed through the source-count check below.
    for shell in shells {
        let mut seen_shell_edges = HashSet::<u64>::new();
        for face in shell.iter_face() {
            for edge in face.iter_edge() {
                let tshape_id = edge.id();
                if !seen_shell_edges.insert(tshape_id) { continue; }
                let source = edge_reverse.get(&tshape_id).copied().ok_or_else(|| {
                    format!("OCCT shell Edge TShape {tshape_id} has no unambiguous CAD-IR TopologyId mapping.")
                })?;
                edge_sources.push(source);
            }
        }
        for face in shell.iter_face() {
            let tshape_id = face.id();
            let source = face_reverse.get(&tshape_id).copied().ok_or_else(|| {
                format!("OCCT shell Face TShape {tshape_id} has no unambiguous CAD-IR TopologyId mapping.")
            })?;
            face_sources.push(source);
        }
    }
    if face_sources.is_empty() {
        return Err("Native OCCT HLR requires mapped source Faces.".into());
    }

    let mut solids_payload = Vec::new();
    if !solids.is_empty() {
        cadrum::Solid::write_brep(solids.iter(), &mut solids_payload)
            .map_err(|error| format!("Could not serialize exact OCCT solid B-Rep for HLR: {error:?}"))?;
    }
    let mut shells_payload = Vec::new();
    if !shells.is_empty() {
        cadrum::Shell::write_brep(shells.iter(), &mut shells_payload)
            .map_err(|error| format!("Could not serialize exact OCCT shell B-Rep for HLR: {error:?}"))?;
    }

    let mut output = Vec::with_capacity(views.len());
    for &view in views {
        let (direction, up) = view.camera();
        let native = occt_hlr::project(
            &solids_payload,
            &shells_payload,
            direction,
            up,
            0.02 / unit_scale_to_mm,
            0.08,
        ).map_err(|error| format!("{} native OCCT HLR failed: {error}", view.label()))?;
        if native.source_edge_count != edge_sources.len()
            || native.source_face_count != face_sources.len()
        {
            return Err(format!(
                "{} OCCT source traversal mismatch: native has {} Edges / {} Faces, CAD-IR identity map has {} Edges / {} Faces; refusing positional ID mapping.",
                view.label(), native.source_edge_count, native.source_face_count,
                edge_sources.len(), face_sources.len(),
            ));
        }
        let mut segment_counts = BTreeMap::<ProjectionSource, usize>::new();
        let mut curves = Vec::with_capacity(native.curves.len());
        for curve in native.curves {
            let source = match curve.source_kind {
                occt_hlr::SourceKind::Edge => ProjectionSource::Edge(*edge_sources.get(curve.source_index)
                    .ok_or_else(|| format!("OCCT HLR returned out-of-range Edge source index {}.", curve.source_index))?),
                occt_hlr::SourceKind::Face => ProjectionSource::Face(*face_sources.get(curve.source_index)
                    .ok_or_else(|| format!("OCCT HLR returned out-of-range Face source index {}.", curve.source_index))?),
            };
            let (visible, class) = match curve.class {
                occt_hlr::CurveClass::VisibleSharp => (true, ProjectionCurveClass::Sharp),
                occt_hlr::CurveClass::HiddenSharp => (false, ProjectionCurveClass::Sharp),
                occt_hlr::CurveClass::VisibleSmooth
                | occt_hlr::CurveClass::VisibleSewn => (true, ProjectionCurveClass::Smooth),
                occt_hlr::CurveClass::HiddenSmooth
                | occt_hlr::CurveClass::HiddenSewn => (false, ProjectionCurveClass::Smooth),
                occt_hlr::CurveClass::VisibleOutline => (true, ProjectionCurveClass::Outline),
                occt_hlr::CurveClass::HiddenOutline => (false, ProjectionCurveClass::Outline),
            };
            let segment_index = segment_counts.entry(source).or_default();
            curves.push(BRepProjectedCurve {
                exact: None,
                id: ProjectionCurveId { view, source, segment_index: *segment_index },
                source,
                segment_index: *segment_index,
                visible,
                class,
                points: curve.points.into_iter()
                    .map(|point| [point[0] * unit_scale_to_mm, point[1] * unit_scale_to_mm])
                    .collect(),
            });
            *segment_index += 1;
        }
        output.push((view, curves));
    }
    Ok(output)
}

/// Remove zero-length fragments and duplicate projected polylines while preserving
/// visibility class and source topology. Reversed duplicates are treated as equal.
pub fn clean_curves(
    input: Vec<BRepProjectedCurve>,
    view: ProjectionView,
    tolerance: DrawingTolerance,
) -> Result<(Vec<DrawingCurve>, DrawingDiagnostics), String> {
    let tolerance = tolerance.validate()?;
    let mut diagnostics = DrawingDiagnostics {
        input_curves: input.len(),
        ..Default::default()
    };
    let mut seen = BTreeMap::<(DrawingLineClass, Vec<PointKey>), Vec<usize>>::new();
    let mut output: Vec<DrawingCurve> = Vec::with_capacity(input.len());

    for curve in input {
        if curve.points.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
            return Err(format!("投影源 {:?} 包含 NaN/Inf 坐标。", curve.source));
        }
        // Classify before consuming the point vector; moving curve.points first
        // would leave curve partially moved and make source classification invalid.
        let class = classify(&curve);
        let mut points = Vec::with_capacity(curve.points.len());
        for point in &curve.points {
            if points.last().is_none_or(|last| distance(*last, *point) >= tolerance.minimum_segment_mm) {
                points.push(*point);
            }
        }
        if points.len() < 2 || points.windows(2).all(|pair| distance(pair[0], pair[1]) < tolerance.minimum_segment_mm) {
            diagnostics.removed_degenerate += 1;
            continue;
        }
        let key = canonical_polyline_key(&points, tolerance.duplicate_mm)?;
        // Equal sampled polylines do not prove that analytic intervals are equal.
        // Keep different (or unavailable) exact representations separate.
        if let Some(existing_index) = seen.get(&(class, key.clone())).and_then(|indices|
            indices.iter().copied().find(|&index| output[index].exact == curve.exact)) {
            diagnostics.removed_duplicates += 1;
            let existing: &mut DrawingCurve = &mut output[existing_index];
            existing.original_segment_count += 1;
            existing.source_segments.push(curve.id);
            if !existing.source_entities.contains(&curve.source) {
                existing.source_entities.push(curve.source);
            }
            for id in source_ids(curve.source) {
                if !existing.source_topology_ids.contains(&id) {
                    existing.source_topology_ids.push(id);
                }
            }
            continue;
        }
        let index = output.len();
        seen.entry((class, key)).or_default().push(index);
        output.push(DrawingCurve {
            source: curve.source,
            source_topology_ids: source_ids(curve.source),
            source_entities: vec![curve.source],
            view,
            line_class: class,
            points,
            exact: curve.exact,
            source_segments: vec![curve.id],
            original_segment_count: 1,
        });
    }

    // Cluster endpoints in a spatial hash. Neighbour-cell probing is essential:
    // two points within tolerance can lie on opposite sides of a quantisation cell.
    // A cluster is accepted only while every member remains within tolerance of
    // its current centroid, preventing transitive chaining from closing gaps.
    let mut endpoint_clusters = Vec::<([f64; 2], Vec<(usize, bool, [f64; 2])>)>::new();
    let mut endpoint_grid = HashMap::<(bool, PointKey), Vec<usize>>::new();
    for (index, curve) in output.iter().enumerate() {
        for (is_start, point) in [
            (true, curve.points.first().copied()),
            (false, curve.points.last().copied()),
        ] {
            let Some(point) = point else { continue };
            let key = point_key(point, tolerance.endpoint_mm)?;
            // Hidden and visible geometry must never move one another's
            // endpoints: hidden fragments can be occluded and are not valid
            // evidence for closing a visible contour.
            let hidden_group = curve.line_class.is_hidden();
            let mut candidates = BTreeSet::new();
            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    let neighbour = PointKey(key.0.saturating_add(dx), key.1.saturating_add(dy));
                    if let Some(indices) = endpoint_grid.get(&(hidden_group, neighbour)) {
                        candidates.extend(indices.iter().copied());
                    }
                }
            }
            let mut best: Option<(usize, f64, [f64; 2])> = None;
            for cluster_index in candidates {
                let (center, members) = &endpoint_clusters[cluster_index];
                let count = (members.len() + 1) as f64;
                let target = [
                    (members.iter().map(|(_, _, p)| p[0]).sum::<f64>() + point[0]) / count,
                    (members.iter().map(|(_, _, p)| p[1]).sum::<f64>() + point[1]) / count,
                ];
                let within_tolerance = members.iter()
                    .all(|(_, _, member)| distance(*member, target) <= tolerance.endpoint_mm)
                    && distance(point, target) <= tolerance.endpoint_mm;
                if !within_tolerance { continue; }
                let score = distance(*center, point);
                if best.as_ref().is_none_or(|(_, best_score, _)| score < *best_score) {
                    best = Some((cluster_index, score, target));
                }
            }
            let cluster_index = if let Some((cluster_index, _, target)) = best {
                let cluster = &mut endpoint_clusters[cluster_index];
                cluster.0 = target;
                cluster.1.push((index, is_start, point));
                cluster_index
            } else {
                let cluster_index = endpoint_clusters.len();
                endpoint_clusters.push((point, vec![(index, is_start, point)]));
                cluster_index
            };
            endpoint_grid.entry((hidden_group, key)).or_default().push(cluster_index);
        }
    }
    for (target, members) in endpoint_clusters {
        if members.len() < 2 { continue; }
        for (index, is_start, old) in members {
            if distance(old, target) <= f64::EPSILON { continue; }
            if output[index].exact.is_some() { continue; }
            let points = &mut output[index].points;
            if is_start { points[0] = target; } else {
                let last = points.len() - 1;
                points[last] = target;
            }
            diagnostics.snapped_endpoints += 1;
        }
    }

    diagnostics.output_curves = output.len();
    Ok((output, diagnostics))
}

/// EdgeWalker-style boundary reconstruction. Only degree-2 connected components
/// are accepted as unambiguous closed loops. Open, branched and non-manifold
/// components are counted and left untouched for diagnostics.
pub fn find_closed_loops(
    curves: &[DrawingCurve],
    endpoint_tolerance_mm: f64,
) -> Result<(Vec<Vec<usize>>, usize, usize), String> {
    let raw_endpoints=curves.iter().map(|curve|{
        if curve.line_class.is_hidden(){return None;}
        Some((*curve.points.first()?,*curve.points.last()?))
    }).collect::<Vec<_>>();
    walk_endpoint_loops(&raw_endpoints,endpoint_tolerance_mm)
}

/// Shared EdgeWalker for drawing curves and original section contour fragments.
/// No topology identifiers are invented for unlabelled section contours.
fn walk_endpoint_loops(
    raw_endpoints:&[Option<([f64;2],[f64;2])>],
    endpoint_tolerance_mm:f64,
)->Result<(Vec<Vec<usize>>,usize,usize),String>{
    if !endpoint_tolerance_mm.is_finite() || endpoint_tolerance_mm <= 0.0 {
        return Err("EdgeWalker 端点容差必须是有限正数。".into());
    }
    let mut adjacency = HashMap::<PointKey, Vec<usize>>::new();
    let mut endpoints = vec![None; raw_endpoints.len()];
    for (index, endpoint) in raw_endpoints.iter().enumerate() {
        let Some((first,last))=*endpoint else{continue;};
        let a = point_key(first, endpoint_tolerance_mm)?;
        let b = point_key(last, endpoint_tolerance_mm)?;
        endpoints[index] = Some((a, b));
        adjacency.entry(a).or_default().push(index);
        adjacency.entry(b).or_default().push(index);
    }

    let branched_nodes = adjacency.values().filter(|edges| edges.len() > 2).count();
    let mut visited = BTreeSet::<usize>::new();
    let mut loops = Vec::new();
    let mut open_chains = 0usize;

    for seed in 0..endpoints.len() {
        if endpoints[seed].is_none() || visited.contains(&seed) { continue; }
        let mut component = Vec::new();
        let mut stack = vec![seed];
        let mut component_nodes = BTreeSet::new();
        while let Some(edge) = stack.pop() {
            if !visited.insert(edge) { continue; }
            component.push(edge);
            let Some((a, b)) = endpoints[edge] else { continue };
            for node in [a, b] {
                component_nodes.insert(node);
                if let Some(neighbours) = adjacency.get(&node) {
                    for neighbour in neighbours {
                        if !visited.contains(neighbour) { stack.push(*neighbour); }
                    }
                }
            }
        }
        let has_branch = component_nodes.iter().any(|node| adjacency.get(node).is_some_and(|edges| edges.len() > 2));
        let all_degree_two = component_nodes.iter().all(|node| adjacency.get(node).is_some_and(|edges| edges.len() == 2));
        let single_closed_edge = component.len() == 1
            && endpoints[component[0]].is_some_and(|(a, b)| a == b);
        let connected = component.len() >= 2 || single_closed_edge;
        if has_branch {
            continue;
        }
        if !connected || !all_degree_two {
            open_chains += 1;
            continue;
        }
        // Confirm a single cycle, not two disjoint cycles joined by duplicate
        // endpoint keys or malformed incidence.
        let mut ordered = Vec::with_capacity(component.len());
        let mut current_edge = component[0];
        let start_node = endpoints[current_edge].expect("component edge has endpoints").0;
        let mut current_node = start_node;
        loop {
            ordered.push(current_edge);
            let Some((a, b)) = endpoints[current_edge] else { break };
            current_node = if a == current_node { b } else if b == current_node { a } else { break };
            if current_node == start_node { break; }
            let Some(next) = adjacency.get(&current_node).and_then(|edges| edges.iter().copied().find(|edge| *edge != current_edge && !ordered.contains(edge))) else {
                break;
            };
            current_edge = next;
        }
        if current_node == start_node && ordered.len() == component.len() {
            loops.push(ordered);
        } else {
            open_chains += 1;
        }
    }
    Ok((loops, open_chains, branched_nodes))
}

/// Original section contours projected by Haecceity's own camera.
/// Only certified complete closed loops may be used for even-odd hatching.
#[derive(Clone, Debug)]
pub(crate) struct SectionContours {
    pub(crate) paths: Vec<Vec<[f64;2]>>,
    pub(crate) closed_loops: Vec<Vec<[f64;2]>>,
    pub(crate) hatch_refusal: Option<String>,
}

pub(crate) fn prepare_section_contours(
    paths:Vec<Vec<[f64;2]>>, tolerance:f64,
)->Result<SectionContours,String>{
    if paths.is_empty() || paths.iter().any(|path| path.len()<2 || path.iter().flatten().any(|v|!v.is_finite())){
        return Err("Haecceity 剖切轮廓为空或包含无效点".into());
    }
    let endpoints=paths.iter().map(|p|Some((p[0],p[p.len()-1]))).collect::<Vec<_>>();
    let (groups,open,branches)=walk_endpoint_loops(&endpoints,tolerance)?;
    if open>0||branches>0||groups.iter().map(Vec::len).sum::<usize>()!=paths.len(){
        return Ok(SectionContours{paths,closed_loops:Vec::new(),hatch_refusal:Some(format!("轮廓闭环核验失败：开放链 {open}，分叉节点 {branches}"))});
    }
    let joined=(||->Result<Vec<Vec<[f64;2]>>,String>{
        let mut loops=Vec::new();
        for group in groups{
            let mut chain=paths[group[0]].clone();
            for &index in &group[1..]{
                let next=&paths[index];
                let last=*chain.last().ok_or("剖切轮廓为空")?;
                let forward=distance(last,next[0])<=tolerance;
                let reverse=distance(last,next[next.len()-1])<=tolerance;
                match (forward,reverse){
                    (true,false)=>chain.extend(next.iter().copied()),
                    (false,true)=>chain.extend(next.iter().rev().copied()),
                    _=>return Err("剖切轮廓连接不唯一或端点间隙超差".into()),
                }
            }
            if chain.len()<3 || distance(chain[0],*chain.last().ok_or("剖切轮廓为空")?)>tolerance{
                return Err("剖切轮廓未闭合，拒绝填充".into());
            }
            loops.push(chain);
        }
        Ok(loops)
    })();
    match joined{
        Ok(closed_loops)=>Ok(SectionContours{paths,closed_loops,hatch_refusal:None}),
        Err(error)=>Ok(SectionContours{paths,closed_loops:Vec::new(),hatch_refusal:Some(error)}),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve(points: &[[f64; 2]]) -> DrawingCurve {
        DrawingCurve {
            source: ProjectionSource::Edge(TopologyId(1)),
            source_topology_ids: vec![TopologyId(1)],
            source_entities: vec![ProjectionSource::Edge(TopologyId(1))],
            view: ProjectionView::Front,
            line_class: DrawingLineClass::VisibleOutline,
            points: points.to_vec(),
            exact: None,
            source_segments: Vec::new(),
            original_segment_count: 1,
        }
    }

    #[test]
    fn haecceity_publication_preserves_short_coincident_and_hidden_intervals() {
        let make = |source, segment_index, visible, points: Vec<[f64; 2]>| BRepProjectedCurve {
            id: ProjectionCurveId { view: ProjectionView::Front, source, segment_index },
            source, segment_index, visible, class: ProjectionCurveClass::Sharp,
            exact: Some(Exact::Line(points[0], points[1])), points,
        };
        let edge = ProjectionSource::Edge(TopologyId(42));
        let face = ProjectionSource::Face(TopologyId(42));
        let points = vec![[0.0, 0.0], [0.0000001, 0.0]];
        let raw = vec![
            make(edge, 0, true, points.clone()),
            make(face, 0, true, points.clone()),
            make(edge, 1, false, points),
        ];
        let (out, diag) = preserve_native_curves(&raw, ProjectionView::Front).unwrap();
        assert_eq!(out.len(), raw.len());
        assert_eq!(diag.removed_duplicates + diag.removed_degenerate + diag.snapped_endpoints, 0);
        for (input, mapped) in raw.iter().zip(&out) {
            assert_eq!(mapped.points, input.points);
            assert_eq!(mapped.source_entities, vec![input.source]);
            assert_eq!(mapped.source_segments, vec![input.id]);
            assert_eq!(mapped.line_class.is_hidden(), !input.visible);
            let exact = mapped.exact.as_ref().unwrap();
            assert_eq!(exact.at(0.0), input.points[0]);
            assert_eq!(exact.at(1.0), input.points[1]);
        }
        assert!(preserve_native_curves(&[raw[0].clone(), raw[0].clone()], ProjectionView::Front).is_err());
        assert!(preserve_native_curves(&raw, ProjectionView::Top).is_err());
    }

    #[test]
    fn exact_native_interval_must_keep_its_original_endpoint_order(){
        let exact=Exact::Line([1.,2.],[3.,4.]);
        assert!(validate_native_exact(&exact,&[[1.,2.],[2.,3.],[3.,4.]]).is_ok());
        // Haecceity pins sampled ends to the edge's vertices, which a STEP file
        // may leave a few 1e-4 mm off the curve; that offset is accepted.
        assert!(validate_native_exact(&exact,&[[1.,2.],[2.,3.],[3.0002,4.]]).is_ok());
        assert!(validate_native_exact(&exact,&[[3.,4.],[1.,2.]]).is_err());
        assert!(validate_native_exact(&exact,&[[1.,2.],[3.01,4.]]).is_err());
    }

    #[test]
    fn native_publication_preserves_all_classes_and_exact_geometry() {
        let classes = [
            (ProjectionCurveClass::Sharp, DrawingLineClass::VisibleSharp, DrawingLineClass::HiddenSharp),
            (ProjectionCurveClass::Smooth, DrawingLineClass::VisibleSmooth, DrawingLineClass::HiddenSmooth),
            (ProjectionCurveClass::Outline, DrawingLineClass::VisibleOutline, DrawingLineClass::HiddenOutline),
            (ProjectionCurveClass::Other, DrawingLineClass::VisibleOther, DrawingLineClass::HiddenOther),
        ];
        for (class, visible_class, hidden_class) in classes {
            for (visible, expected) in [(true, visible_class), (false, hidden_class)] {
                for source in [ProjectionSource::Edge(TopologyId(7)), ProjectionSource::Face(TopologyId(7))] {
                    let raw = BRepProjectedCurve {
                        id: ProjectionCurveId { view: ProjectionView::Front, source, segment_index: 0 },
                        source, segment_index: 0, visible, class,
                        points: vec![[0., 0.], [2., 0.]],
                        exact: Some(Exact::Line([0., 0.], [2., 0.])),
                    };
                    let (published, diagnostics) = preserve_native_curves(
                        std::slice::from_ref(&raw), ProjectionView::Front).unwrap();
                    assert_eq!(diagnostics.output_curves, 1);
                    assert_eq!(published[0].line_class, expected);
                    assert_eq!(published[0].source_entities, vec![source]);
                    assert_eq!(published[0].source_topology_ids, vec![TopologyId(7)]);
                    assert_eq!(published[0].source_segments, vec![raw.id]);
                    assert_eq!(published[0].exact, raw.exact);
                    assert_eq!(published[0].points, raw.points);
                }
            }
        }
    }

    #[test]
    fn native_occt_hlr_maps_projected_curves_back_to_cad_ir_topology_ids() {
        let solids = vec![
            cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(10.0)),
            cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(5.0))
                .translate(cadrum::DVec3::new(20.0, 0.0, 0.0)),
        ];
        let mut edge_ids = HashMap::new();
        let mut face_ids = HashMap::new();
        let mut next_edge_id = 1u64;
        let mut next_face_id = 101u64;
        for solid in &solids {
            for edge in solid.iter_edge() {
                edge_ids.insert(TopologyId(next_edge_id), edge.id());
                next_edge_id += 1;
            }
            for face in solid.iter_face() {
                face_ids.insert(TopologyId(next_face_id), face.id());
                next_face_id += 1;
            }
        }
        let projected = project_occt_views_with_source(
            &solids, &[], &edge_ids, &face_ids, 1.0, &ProjectionView::ALL,
        ).expect("native OCCT HLR should preserve source identity across multiple solids");
        assert_eq!(projected.len(), 4);
        for (view, curves) in projected {
            assert!(!curves.is_empty(), "{} must contain projected curves", view.label());
            for curve in curves {
                match curve.source {
                    ProjectionSource::Edge(id) => assert!(edge_ids.contains_key(&id)),
                    ProjectionSource::Face(id) => assert!(face_ids.contains_key(&id)),
                }
            }
        }
    }

    #[test]
    fn native_hlr_holed_part_keeps_topology_ids_and_closed_top_view_loops() {
        let block = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(20.0),
        );
        let cutter = cadrum::Solid::cylinder(3.0, cadrum::DVec3::Z * 24.0)
            .translate(cadrum::DVec3::new(10.0, 10.0, -2.0));
        let holed = (&block - &cutter).build().expect("through-hole B-Rep fixture");
        let mut edge_ids = HashMap::new();
        let mut face_ids = HashMap::new();
        for (index, edge) in holed.iter_edge().enumerate() {
            edge_ids.insert(TopologyId(index as u64 + 1), edge.id());
        }
        for (index, face) in holed.iter_face().enumerate() {
            face_ids.insert(TopologyId(index as u64 + 1001), face.id());
        }

        let projected = project_occt_views_with_source(
            &[holed],
            &[],
            &edge_ids,
            &face_ids,
            1.0,
            &ProjectionView::ALL,
        ).expect("native HLR must map the holed part back to CAD-IR TopologyIds");
        let (_, top_curves) = projected.iter()
            .find(|(view, _)| *view == ProjectionView::Top)
            .expect("top view must be generated");
        assert!(!top_curves.is_empty());
        assert!(top_curves.iter().all(|curve| match curve.source {
            ProjectionSource::Edge(id) => edge_ids.contains_key(&id),
            ProjectionSource::Face(id) => face_ids.contains_key(&id),
        }));

        let (cleaned, diagnostics) = clean_curves(
            top_curves.clone(),
            ProjectionView::Top,
            DrawingTolerance::default(),
        ).unwrap();
        let (loops, _open_chains, branched_nodes) =
            find_closed_loops(&cleaned, DrawingTolerance::default().endpoint_mm).unwrap();
        assert!(!loops.is_empty(), "the holed top view must retain closed outer/inner contours");
        assert_eq!(branched_nodes, 0, "hole contours must not be joined through false branches");
        assert!(diagnostics.output_curves > 0);
        assert!(cleaned.iter().any(|curve| !curve.source_topology_ids.is_empty()));
    }

    #[test]
    fn hidden_line_endpoints_do_not_shift_visible_contours() {
        let visible = curve(&[[0.0, 0.0], [1.0, 0.0]]);
        let mut hidden = curve(&[[0.0008, 0.0], [1.0, 1.0]]);
        hidden.line_class = DrawingLineClass::HiddenSharp;
        let (cleaned, _) = clean_curves(
            vec![
                BRepProjectedCurve {
                    exact: None,
                    id: ProjectionCurveId { view: ProjectionView::Front, source: visible.source, segment_index: 0 },
                    source: visible.source,
                    segment_index: 0,
                    visible: true,
                    class: ProjectionCurveClass::Sharp,
                    points: visible.points,
                },
                BRepProjectedCurve {
                    exact: None,
                    id: ProjectionCurveId { view: ProjectionView::Front, source: hidden.source, segment_index: 0 },
                    source: hidden.source,
                    segment_index: 0,
                    visible: false,
                    class: ProjectionCurveClass::Sharp,
                    points: hidden.points,
                },
            ],
            ProjectionView::Front,
            DrawingTolerance::default(),
        ).unwrap();
        let visible_curve = cleaned.iter().find(|curve| !curve.line_class.is_hidden()).unwrap();
        assert_eq!(visible_curve.points[0], [0.0, 0.0]);
    }

    #[test]
    fn native_occt_hlr_maps_open_shell_curves_back_to_cad_ir_topology_ids() {
        let source_solid = cadrum::Solid::cube(
            cadrum::DVec3::ZERO,
            cadrum::DVec3::splat(10.0),
        );
        let shell = cadrum::Shell::sew(source_solid.iter_face().take(5), 1.0e-7).unwrap();
        let mut edge_ids = HashMap::new();
        let mut face_ids = HashMap::new();
        let mut seen_edges = std::collections::HashSet::new();
        let mut next_edge_id = 1u64;
        let mut next_face_id = 101u64;
        for face in shell.iter_face() {
            for edge in face.iter_edge() {
                if seen_edges.insert(edge.id()) {
                    edge_ids.insert(TopologyId(next_edge_id), edge.id());
                    next_edge_id += 1;
                }
            }
            face_ids.insert(TopologyId(next_face_id), face.id());
            next_face_id += 1;
        }
        let projected = project_occt_views_with_source(
            &[],
            &[shell],
            &edge_ids,
            &face_ids,
            1.0,
            &ProjectionView::ALL,
        ).expect("native OCCT HLR should support shell-only CAD-IR B-Rep");
        assert_eq!(projected.len(), 4);
        for (view, curves) in projected {
            assert!(!curves.is_empty(), "{} shell view must contain projected curves", view.label());
            for curve in curves {
                match curve.source {
                    ProjectionSource::Edge(id) => assert!(edge_ids.contains_key(&id)),
                    ProjectionSource::Face(id) => assert!(face_ids.contains_key(&id)),
                }
            }
        }
    }

    #[test]
    fn hidden_hlr_classes_keep_sharp_smooth_and_outline_identity() {
        let cases = [
            (ProjectionCurveClass::Sharp, DrawingLineClass::HiddenSharp),
            (ProjectionCurveClass::Smooth, DrawingLineClass::HiddenSmooth),
            (ProjectionCurveClass::Outline, DrawingLineClass::HiddenOutline),
            (ProjectionCurveClass::Other, DrawingLineClass::HiddenOther),
        ];
        for (index, (source_class, expected_class)) in cases.into_iter().enumerate() {
            let source = ProjectionSource::Edge(TopologyId(index as u64 + 1));
            let input = BRepProjectedCurve {
                exact: None,
                id: ProjectionCurveId {
                    view: ProjectionView::Front,
                    source,
                    segment_index: 0,
                },
                source,
                segment_index: 0,
                visible: false,
                class: source_class,
                points: vec![[index as f64 * 2.0, 0.0], [index as f64 * 2.0 + 1.0, 0.0]],
            };
            let (cleaned, _) = clean_curves(
                vec![input],
                ProjectionView::Front,
                DrawingTolerance::default(),
            ).unwrap();
            assert_eq!(cleaned[0].line_class, expected_class);
            assert!(cleaned[0].line_class.is_hidden());
        }
    }

    #[test]
    fn edge_walker_finds_closed_square_and_keeps_open_chain_separate() {
        let curves = vec![
            curve(&[[0.0, 0.0], [1.0, 0.0]]),
            curve(&[[1.0, 0.0], [1.0, 1.0]]),
            curve(&[[1.0, 1.0], [0.0, 1.0]]),
            curve(&[[0.0, 1.0], [0.0, 0.0]]),
            curve(&[[2.0, 0.0], [3.0, 0.0]]),
        ];
        let (loops, open, branches) = find_closed_loops(&curves, 1.0e-6).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].len(), 4);
        assert_eq!(open, 1);
        assert_eq!(branches, 0);
    }

    #[test]
    fn edge_walker_refuses_branched_component() {
        let curves = vec![
            curve(&[[0.0, 0.0], [1.0, 0.0]]),
            curve(&[[1.0, 0.0], [0.0, 1.0]]),
            curve(&[[1.0, 0.0], [1.0, 1.0]]),
        ];
        let (loops, _open, branches) = find_closed_loops(&curves, 1.0e-6).unwrap();
        assert!(loops.is_empty());
        assert_eq!(branches, 1);
    }

    #[test]
    fn hidden_edges_do_not_create_visible_boundary_loops() {
        let mut curves = vec![
            curve(&[[0.0, 0.0], [1.0, 0.0]]),
            curve(&[[1.0, 0.0], [1.0, 1.0]]),
            curve(&[[1.0, 1.0], [0.0, 1.0]]),
            curve(&[[0.0, 1.0], [0.0, 0.0]]),
        ];
        for item in &mut curves { item.line_class = DrawingLineClass::HiddenSharp; }
        let (loops, _open, _branches) = find_closed_loops(&curves, 1.0e-6).unwrap();
        assert!(loops.is_empty());
    }

    #[test]
    fn svg_export_contains_all_viewports_and_hidden_line_style() {
        let mut visible = curve(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]);
        visible.view = ProjectionView::Front;
        let mut hidden = curve(&[[0.0, 10.0], [10.0, 10.0]]);
        hidden.view = ProjectionView::Front;
        hidden.line_class = DrawingLineClass::HiddenSharp;
        let sheet = DrawingSheet {
            views: vec![
                DrawingView { view: Some(ProjectionView::Front), curves: vec![visible, hidden], ..Default::default() },
                DrawingView { view: Some(ProjectionView::Top), ..Default::default() },
                DrawingView { view: Some(ProjectionView::Right), ..Default::default() },
                DrawingView { view: Some(ProjectionView::Isometric), ..Default::default() },
            ],
        };
        let svg = sheet.to_svg(1200, 800).unwrap();
        assert!(svg.contains("主视图"));
        assert!(svg.contains("俯视图"));
        assert!(svg.contains("右视图"));
        assert!(svg.contains("等轴测"));
        assert!(svg.contains("stroke-dasharray"));
        assert!(svg.contains("data-source-topology-ids=\"1\""));
        assert!(svg.contains("data-source-kinds=\"edge\""));
    }

    #[test]
    fn svg_export_rejects_incomplete_or_duplicate_view_sets() {
        let incomplete = DrawingSheet {
            views: vec![DrawingView { view: Some(ProjectionView::Front), ..Default::default() }],
        };
        assert!(incomplete.to_svg(1200, 800).is_err());
        let duplicate = DrawingSheet {
            views: vec![
                DrawingView { view: Some(ProjectionView::Front), ..Default::default() },
                DrawingView { view: Some(ProjectionView::Front), ..Default::default() },
                DrawingView { view: Some(ProjectionView::Right), ..Default::default() },
                DrawingView { view: Some(ProjectionView::Isometric), ..Default::default() },
            ],
        };
        assert!(duplicate.to_svg(1200, 800).is_err());
    }

    #[test]
    fn svg_export_uses_standard_layout_shared_scale_and_aligned_orthographic_axes() {
        let mut front = curve(&[[-10.0, 0.0], [10.0, 20.0]]);
        front.view = ProjectionView::Front;
        let mut top = curve(&[[-10.0, -5.0], [10.0, 5.0]]);
        top.view = ProjectionView::Top;
        let mut right = curve(&[[-5.0, 0.0], [5.0, 20.0]]);
        right.view = ProjectionView::Right;
        let mut iso = curve(&[[-15.0, -10.0], [15.0, 10.0]]);
        iso.view = ProjectionView::Isometric;

        // Deliberately scramble input order: sheet layout must be deterministic.
        let sheet = DrawingSheet {
            views: vec![
                DrawingView { view: Some(ProjectionView::Right), curves: vec![right], ..Default::default() },
                DrawingView { view: Some(ProjectionView::Front), curves: vec![front], ..Default::default() },
                DrawingView { view: Some(ProjectionView::Isometric), curves: vec![iso], ..Default::default() },
                DrawingView { view: Some(ProjectionView::Top), curves: vec![top], ..Default::default() },
            ],
        };
        let svg = sheet.to_svg(1200, 800).unwrap();

        let transform_after = |label: &str| -> (f64, f64, f64) {
            let label_marker = format!(">{label}</text>");
            let label_at = svg.find(&label_marker).unwrap();
            // The curve transform is local to the enclosing view cell.
            let prefix = r#"<g transform="translate("#;
            let (_, cell) = svg[..label_at].rsplit_once(prefix).unwrap();
            let mut offsets = cell.split_once(')').unwrap().0.split_whitespace();
            let ox = offsets.next().unwrap().parse::<f64>().unwrap();
            let oy = offsets.next().unwrap().parse::<f64>().unwrap();
            let remainder = &svg[label_at + label_marker.len()..];
            let transform_at = remainder.find(prefix).unwrap();
            let transform = &remainder[transform_at..];
            let translate_start = transform.find("translate(").unwrap() + "translate(".len();
            let translate_end = transform[translate_start..].find(')').unwrap() + translate_start;
            let mut xy = transform[translate_start..translate_end].split_whitespace();
            let x = xy.next().unwrap().parse::<f64>().unwrap();
            let y = xy.next().unwrap().parse::<f64>().unwrap();
            let scale_start = transform.find("scale(").unwrap() + "scale(".len();
            let scale_end = transform[scale_start..].find(')').unwrap() + scale_start;
            let mut scales = transform[scale_start..scale_end].split_whitespace();
            let scale = scales.next().unwrap().parse::<f64>().unwrap();
            let inverse_scale = scales.next().unwrap().parse::<f64>().unwrap();
            assert!((scale + inverse_scale).abs() < 1.0e-9);
            (ox + x, oy + y, scale)
        };

        let (top_x, top_y, top_scale) = transform_after("俯视图");
        let (front_x, front_y, front_scale) = transform_after("主视图");
        let (_right_x, right_y, right_scale) = transform_after("右视图");
        let (_iso_x, iso_y, iso_scale) = transform_after("等轴测");

        assert_eq!(top_x, front_x, "Top and Front must share the X-axis origin");
        assert_eq!(front_y, right_y, "Front and Right must share the Z-axis origin");
        assert_eq!(top_scale, front_scale);
        assert_eq!(front_scale, right_scale);
        assert_eq!(right_scale, iso_scale, "all four views must use one drawing scale");
        assert!(top_y < front_y, "Top must be above Front");
        assert!(iso_y < right_y, "Isometric must occupy the upper row");
        let top_label = svg.find(">俯视图</text>").unwrap();
        let iso_label = svg.find(">等轴测</text>").unwrap();
        let front_label = svg.find(">主视图</text>").unwrap();
        let right_label = svg.find(">右视图</text>").unwrap();
        assert!(top_label < iso_label && iso_label < front_label && front_label < right_label);
        assert!(svg.contains(r#"<g transform="translate(600.000 0.000)">"#));
        assert!(svg.contains(r#"<g transform="translate(0.000 400.000)">"#));
    }

    #[test]
    fn exact_intervals_survive_cleanup_without_merging_distinct_geometry(){
        let make=|id:u64,exact:Exact|{
            let source=ProjectionSource::Edge(TopologyId(id));
            BRepProjectedCurve{ id:ProjectionCurveId{view:ProjectionView::Front,source,segment_index:0},
                source,segment_index:0,visible:true,class:ProjectionCurveClass::Sharp,
                points:vec![[0.,0.],[1.,0.]],exact:Some(exact)}
        };
        let first=Exact::Line([0.,0.],[1.,0.]);
        let second=Exact::Line([0.,0.],[1.,0.0001]);
        let (curves,diagnostics)=clean_curves(vec![make(1,first.clone()),make(2,first.clone()),make(3,second.clone())],
            ProjectionView::Front,DrawingTolerance::default()).unwrap();
        assert_eq!(curves.len(),2);
        assert_eq!(diagnostics.removed_duplicates,1);
        assert_eq!(curves[0].exact.as_ref(),Some(&first));
        assert_eq!(curves[1].exact.as_ref(),Some(&second));
        assert_eq!(curves[0].source_segments.len(),2);
        assert_eq!(curves[0].points,vec![[0.,0.],[1.,0.]]);
    }

    #[test]
    fn invalid_tolerance_is_rejected() {
        let tolerance = DrawingTolerance { endpoint_mm: 0.0, ..Default::default() };
        assert!(tolerance.validate().is_err());
    }
    #[test]
    fn section_hatch_only_accepts_all_closed_original_fragments(){
        let outer=vec![vec![[0.,0.],[5.,0.]],vec![[5.,5.],[5.,0.]],vec![[5.,5.],[0.,5.]],vec![[0.,5.],[0.,0.]]];
        let mut paths=outer.clone();
        paths.push(vec![[1.,1.],[1.,2.],[2.,2.],[2.,1.],[1.,1.]]);
        let cut=prepare_section_contours(paths,1e-5).unwrap();
        assert_eq!(cut.closed_loops.len(),2);
        assert!(cut.hatch_refusal.is_none());
        let mut open=outer;
        open.pop();
        let cut=prepare_section_contours(open,1e-5).unwrap();
        assert!(cut.hatch_refusal.is_some());
        assert!(cut.closed_loops.is_empty());
        assert_eq!(cut.paths.len(),3);
    }

}
