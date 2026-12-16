//! Kernel-neutral CAD-IR B-Rep to OCCT topology recovery.
//!
//! This module is format-agnostic. It deliberately rejects topology that cannot
//! be represented faithfully by the current public cadrum constructors; callers
//! retain the original IR and diagnostics instead of receiving fabricated solids.

use std::collections::{HashMap, HashSet};

use cadrum::{DVec3, Edge, Face, Shell, Solid, Surface, SurfaceKind};
use cad_ir::topology::{
    BRepTopology, CurveGeometry, Orientation, SurfaceGeometry, TopologyId, WireRole,
};

#[derive(Default)]
pub struct RecoveredBrep {
    /// Closed, validated OCCT solids in definition-local coordinates.
    pub solids: Vec<Solid>,
    /// Open sheet shells retained as exact OCCT topology.
    pub shells: Vec<Shell>,
    pub diagnostics: Vec<String>,
    pub source_faces: usize,
    pub recovered_faces: usize,
    /// Source CAD-IR topology IDs mapped to stable-in-session OCCT TShape IDs.
    /// Entries are emitted only when sewing preserved an unambiguous TShape.
    pub face_ids: HashMap<TopologyId, u64>,
    pub edge_ids: HashMap<TopologyId, u64>,
    pub vertex_ids: HashMap<TopologyId, u64>,
}

#[derive(Clone, Copy, Debug)]
pub struct RecoveryOptions {
    /// Explicit sewing tolerance in source document units. None uses the
    /// maximum declared source tolerance, bounded below by OCCT confusion.
    pub sewing_tolerance: Option<f64>,
}

impl Default for RecoveryOptions {
    fn default() -> Self { Self { sewing_tolerance: None } }
}

/// Recover the representable subset of a kernel-neutral B-Rep.
///
/// The source topology is validated before any OCCT object is constructed.
/// Unsupported curve/surface families, seam branches, multiple-shell solids,
/// and incomplete incidence are reported per face/body. They are never
/// replaced by tessellated or guessed geometry.
pub fn recover_brep(
    brep: &BRepTopology,
    options: RecoveryOptions,
) -> Result<RecoveredBrep, String> {
    if let Err(errors) = brep.validate() {
        return Err(format!("CAD-IR topology validation failed: {errors:?}"));
    }
    let tolerance = choose_tolerance(brep, options)?;
    let mut result = RecoveredBrep {
        source_faces: brep.faces.len(),
        ..RecoveredBrep::default()
    };

    let vertex_points: HashMap<TopologyId, DVec3> = brep.vertices.iter()
        .map(|vertex| (vertex.id, DVec3::from_array(vertex.point.0)))
        .collect();
    let mut edges = HashMap::<TopologyId, Edge>::new();
    for edge in &brep.edges {
        match build_edge(edge, &vertex_points, tolerance)
            .and_then(|value| {
                validate_edge_vertex_incidence(edge, &value, &vertex_points, tolerance)?;
                Ok(value)
            })
        {
            Ok(value) => { edges.insert(edge.id, value); }
            Err(reason) => result.diagnostics.push(format!(
                "Edge {} not recoverable: {reason}", edge.id.0
            )),
        }
    }

    let mut faces = HashMap::<TopologyId, Face>::new();
    for face in &brep.faces {
        match build_face(brep, face.id, &edges, &vertex_points) {
            Ok(value) => {
                if !matches!(&face.surface, SurfaceGeometry::BSpline(_)) {
                    result.diagnostics.push(format!(
                        "Face {}: analytic surface reference frame is not fully represented in CAD-IR; OCCT p-curves were regenerated from the exact 3D edges and support surface.",
                        face.id.0
                    ));
                }
                faces.insert(face.id, value);
            }
            Err(reason) => result.diagnostics.push(format!(
                "Face {} not recoverable: {reason}", face.id.0
            )),
        }
    }
    result.recovered_faces = faces.len();

    let mut owned_shells = HashSet::<TopologyId>::new();

    // Explicit BRepSolid records take precedence over region/body convenience
    // groupings. The current cadrum public API constructs one closed shell per
    // Solid; multi-shell void solids are rejected rather than misrepresented.
    for solid in &brep.solids {
        let shell_ids = &solid.shells;
        if shell_ids.len() != 1 {
            result.diagnostics.push(format!(
                "Solid {} has {} shells; current cadrum public constructors cannot preserve a multi-shell solid with voids.",
                solid.id.0, shell_ids.len()
            ));
            continue;
        }
        let shell_id = shell_ids[0];
        owned_shells.insert(shell_id);
        let Some(shell) = brep.shells.iter().find(|item| item.id == shell_id) else {
            result.diagnostics.push(format!("Solid {} references missing shell {}.", solid.id.0, shell_id.0));
            continue;
        };
        match build_solid_from_shell(shell_id, brep, &faces, tolerance) {
            Ok(value) => {
                if value.is_valid() {
                    record_solid_topology_map(
                        &value, shell, brep, &faces, &edges, &vertex_points, tolerance, &mut result,
                    );
                    result.solids.push(value);
                } else {
                    result.diagnostics.push(format!("Solid {} failed OCCT BRepCheck validation.", solid.id.0));
                }
            }
            Err(reason) => result.diagnostics.push(format!("Solid {} not recovered: {reason}", solid.id.0)),
        }
    }

    // Regions can describe a single outer shell. A region with void shells
    // requires a multi-shell MakeSolid API and is therefore explicitly deferred.
    for region in &brep.regions {
        if region.void_shells.len() > 0 {
            result.diagnostics.push(format!(
                "Region {} has {} void shell(s); cavity construction is not exposed by the current cadrum API.",
                region.id.0, region.void_shells.len()
            ));
            owned_shells.insert(region.outer_shell);
            owned_shells.extend(region.void_shells.iter().copied());
            continue;
        }
        if owned_shells.contains(&region.outer_shell) { continue; }
        let Some(shell) = brep.shells.iter().find(|item| item.id == region.outer_shell) else {
            result.diagnostics.push(format!("Region {} references missing outer shell {}.", region.id.0, region.outer_shell.0));
            continue;
        };
        owned_shells.insert(shell.id);
        match build_solid_from_shell(shell.id, brep, &faces, tolerance) {
            Ok(value) if value.is_valid() => {
                record_solid_topology_map(
                    &value, shell, brep, &faces, &edges, &vertex_points, tolerance, &mut result,
                );
                result.solids.push(value);
            },
            Ok(_) => result.diagnostics.push(format!("Region {} produced an invalid OCCT solid.", region.id.0)),
            Err(reason) => result.diagnostics.push(format!("Region {} not recovered: {reason}", region.id.0)),
        }
    }

    // Sheet bodies and other explicitly open shells remain shells, not solids.
    for body in &brep.bodies {
        for shell_id in &body.shells {
            if owned_shells.contains(shell_id) { continue; }
            let Some(shell) = brep.shells.iter().find(|item| item.id == *shell_id) else {
                result.diagnostics.push(format!("Body {} references missing shell {}.", body.id.0, shell_id.0));
                continue;
            };
            owned_shells.insert(*shell_id);
            match build_open_shell(&shell.faces, &faces, tolerance) {
                Ok(value) if value.is_valid() => result.shells.push(value),
                Ok(_) => result.diagnostics.push(format!("Sheet shell {} failed OCCT validation.", shell.id.0)),
                Err(reason) => result.diagnostics.push(format!("Sheet shell {} not recovered: {reason}", shell.id.0)),
            }
        }
    }

    for shell in &brep.shells {
        if owned_shells.contains(&shell.id) { continue; }
        result.diagnostics.push(format!(
            "Shell {} is not owned by a Solid, Region, or Body; retained only in CAD-IR.",
            shell.id.0
        ));
    }

    if result.solids.is_empty() && result.shells.is_empty() {
        return Err(format!(
            "No OCCT topology could be recovered ({} source faces, {} recovered faces). {}",
            result.source_faces,
            result.recovered_faces,
            result.diagnostics.join(" | ")
        ));
    }
    Ok(result)
}

fn choose_tolerance(brep: &BRepTopology, options: RecoveryOptions) -> Result<f64, String> {
    let declared = brep.edges.iter().map(|item| item.tolerance)
        .chain(brep.faces.iter().map(|item| item.tolerance))
        .chain(brep.vertices.iter().map(|item| item.tolerance))
        .fold(0.0_f64, f64::max);
    let value = options.sewing_tolerance.unwrap_or_else(|| declared.max(Edge::precision_distance()));
    if !value.is_finite() || value <= 0.0 {
        return Err(format!("invalid sewing tolerance {value}"));
    }
    Ok(value)
}

fn build_edge(
    source: &cad_ir::topology::BRepEdge,
    vertices: &HashMap<TopologyId, DVec3>,
    tolerance: f64,
) -> Result<Edge, String> {
    let range = source.range;
    if !range.is_valid() || range.end <= range.start {
        return Err("invalid or zero-length parameter range".into());
    }
    match &source.curve {
        CurveGeometry::Line { origin, direction } => {
            let o = DVec3::from_array(origin.0);
            let d = DVec3::from_array(direction.0);
            if !o.is_finite() || !d.is_finite() || d.length_squared() <= f64::EPSILON {
                return Err("line origin/direction is invalid".into());
            }
            Edge::line(o + d * range.start, o + d * range.end)
                .map_err(|error| format!("OCCT line constructor: {error:?}"))
        }
        CurveGeometry::BSpline(curve) => {
            let points: Vec<DVec3> = curve.control_points.iter()
                .map(|point| DVec3::from_array(point.0)).collect();
            let multiplicities: Result<Vec<i32>, _> = curve.multiplicities.iter()
                .map(|value| i32::try_from(*value)).collect();
            let multiplicities = multiplicities.map_err(|_| "B-spline knot multiplicity exceeds i32".to_string())?;
            Edge::nurbs(
                &points, &curve.weights, &curve.knots, &multiplicities,
                u32::from(curve.degree), curve.periodic, range.start, range.end,
            ).map_err(|error| format!("OCCT NURBS edge constructor: {error:?}"))
        }
        CurveGeometry::Circle { center, axis, radius } => {
            let center = DVec3::from_array(center.0);
            let axis = unit(DVec3::from_array(axis.0), "circle axis")?;
            if !center.is_finite() || !radius.is_finite() || *radius <= 0.0 {
                return Err("circle center/radius is invalid".into());
            }
            match source.vertices.as_slice() {
                [vertex_id] if source.is_closed
                    && (range.end - range.start - std::f64::consts::TAU).abs() <= 1.0e-6 =>
                {
                    let point = *vertices.get(vertex_id)
                        .ok_or_else(|| format!("missing seam vertex {}", vertex_id.0))?;
                    if ((point - center).length() - *radius).abs() > tolerance {
                        return Err("seam vertex is inconsistent with the circle radius".into());
                    }
                    let mut circle = Edge::circle(*radius, axis)
                        .map_err(|error| format!("OCCT circle constructor: {error:?}"))?
                        .translate(center);
                    let current = circle.start_point() - center;
                    let target = point - center;
                    let angle = axis.dot(current.cross(target)).atan2(current.dot(target));
                    circle = circle.rotate(center, axis, angle);
                    Ok(circle)
                }
                [] if source.is_closed
                    && (range.end - range.start - std::f64::consts::TAU).abs() <= 1.0e-6 =>
                {
                    Edge::circle(*radius, axis)
                        .map(|edge| edge.translate(center))
                        .map_err(|error| format!("OCCT circle constructor: {error:?}"))
                }
                [start_id, end_id] if !source.is_closed => {
                    let start = *vertices.get(start_id)
                        .ok_or_else(|| format!("missing start vertex {}", start_id.0))?;
                    let end = *vertices.get(end_id)
                        .ok_or_else(|| format!("missing end vertex {}", end_id.0))?;
                    let radial = start - center;
                    if (radial.length() - *radius).abs() > tolerance
                        || ((end - center).length() - *radius).abs() > tolerance
                    {
                        return Err("circle endpoint is inconsistent with the declared radius".into());
                    }
                    let radial = radial - axis * radial.dot(axis);
                    let major_axis = unit(radial, "circle start radial")?;
                    let sweep = range.end - range.start;
                    if sweep <= f64::EPSILON || sweep >= std::f64::consts::TAU {
                        return Err("trimmed circular arc sweep must be strictly between zero and one full turn".into());
                    }
                    let rotate_radial = |angle: f64| {
                        major_axis * angle.cos() + axis.cross(major_axis) * angle.sin()
                    };
                    let expected_end = center + rotate_radial(sweep) * *radius;
                    if (expected_end - end).length() > tolerance {
                        return Err("circle parameter range and endpoint vertices disagree".into());
                    }
                    let midpoint = center + rotate_radial(sweep * 0.5) * *radius;
                    let arc = Edge::arc_3pts(start, midpoint, end)
                        .map_err(|error| format!("OCCT circular arc constructor: {error:?}"))?;
                    if (arc.start_point() - start).length() > tolerance
                        || (arc.end_point() - end).length() > tolerance
                    {
                        return Err("OCCT circular arc endpoints disagree with source vertices".into());
                    }
                    Ok(arc)
                }
                _ => Err("circle edge requires a closed one-vertex full circle or a trimmed two-vertex arc".into()),
            }
        },
        CurveGeometry::Ellipse { .. } =>
            Err("ellipse major-axis direction and parameter frame are absent; exact trimmed arc cannot be inferred safely".into()),
        CurveGeometry::Other { type_name } =>
            Err(format!("unsupported source curve family '{type_name}'")),
    }
}

fn validate_edge_vertex_incidence(
    source: &cad_ir::topology::BRepEdge,
    edge: &Edge,
    vertices: &HashMap<TopologyId, DVec3>,
    tolerance: f64,
) -> Result<(), String> {
    let points: Result<Vec<DVec3>, _> = source.vertices.iter()
        .map(|id| vertices.get(id).copied()
            .ok_or_else(|| format!("edge {} references missing vertex {}", source.id.0, id.0)))
        .collect();
    let points = points?;
    match points.as_slice() {
        [] => Ok(()),
        [point] => {
            if (edge.start_point() - *point).length() <= tolerance
                && (edge.end_point() - *point).length() <= tolerance
            {
                Ok(())
            } else {
                Err("closed/degenerate edge endpoints do not coincide with its single source vertex".into())
            }
        }
        [start, end] => {
            if (edge.start_point() - *start).length() <= tolerance
                && (edge.end_point() - *end).length() <= tolerance
            {
                Ok(())
            } else {
                Err("OCCT edge endpoints disagree with the source topological vertices".into())
            }
        }
        _ => Err("edge has more than two endpoint vertices".into()),
    }
}

fn build_face(
    brep: &BRepTopology,
    face_id: TopologyId,
    edges: &HashMap<TopologyId, Edge>,
    vertices: &HashMap<TopologyId, DVec3>,
) -> Result<Face, String> {
    let source = brep.faces.iter().find(|item| item.id == face_id)
        .ok_or_else(|| "face record is missing".to_string())?;
    let boundary = face_boundary_uses(brep, face_id)?;
    if boundary.is_empty() { return Err("face has no explicit recoverable boundary".into()); }

    let mut edge_handles = Vec::<Edge>::with_capacity(boundary.len());
    for (edge_id, orientation) in boundary {
        let edge = edges.get(&edge_id)
            .ok_or_else(|| format!("boundary references unrecoverable edge {}", edge_id.0))?;
        // reversed() is a shallow OCCT orientation view; applying it twice
        // obtains a forward view without deep-copying the underlying TShape.
        edge_handles.push(match orientation {
            Orientation::Forward => edge.reversed().reversed(),
            Orientation::Reversed => edge.reversed(),
            _ => return Err(format!("edge {} has INTERNAL/EXTERNAL coedge orientation", edge_id.0)),
        });
    }

    let mut face = match &source.surface {
        SurfaceGeometry::Plane { origin, normal } => {
            let normal = unit(DVec3::from_array(normal.0), "plane normal")?;
            Face::face(&Surface {
                origin: DVec3::from_array(origin.0),
                axis_z: normal,
                axis_x: perpendicular(normal),
                kind: SurfaceKind::Plane,
            }, edge_handles.iter())
        }
        SurfaceGeometry::Cylinder { origin, axis, radius } => {
            let axis = unit(DVec3::from_array(axis.0), "cylinder axis")?;
            Face::face(&Surface {
                origin: DVec3::from_array(origin.0),
                axis_z: axis,
                axis_x: perpendicular(axis),
                kind: SurfaceKind::Cylinder { radius: *radius },
            }, edge_handles.iter())
        }
        SurfaceGeometry::Sphere { center, radius } => {
            let axis = DVec3::Z;
            Face::face(&Surface {
                origin: DVec3::from_array(center.0),
                axis_z: axis,
                axis_x: DVec3::X,
                kind: SurfaceKind::Sphere { radius: *radius },
            }, edge_handles.iter())
        }
        SurfaceGeometry::Torus { center, axis, major_radius, minor_radius } => {
            let axis = unit(DVec3::from_array(axis.0), "torus axis")?;
            Face::face(&Surface {
                origin: DVec3::from_array(center.0),
                axis_z: axis,
                axis_x: perpendicular(axis),
                kind: SurfaceKind::Torus { major_radius: *major_radius, minor_radius: *minor_radius },
            }, edge_handles.iter())
        }
        SurfaceGeometry::Cone { origin, axis, semi_angle } => {
            let axis = unit(DVec3::from_array(axis.0), "cone axis")?;
            if !semi_angle.is_finite() || semi_angle.abs() <= f64::EPSILON
                || semi_angle.abs() >= std::f64::consts::FRAC_PI_2
            {
                return Err("cone semi-angle is invalid".into());
            }
            // CAD-IR stores the cone axis and semi-angle but not the reference
            // radius. Re-anchor the OCCT cone at a known boundary vertex: this
            // preserves the same infinite conical surface without guessing a
            // radius or assuming the source origin is the apex.
            let source_origin = DVec3::from_array(origin.0);
            let boundary_point = face_boundary_uses(brep, face_id)?.iter()
                .filter_map(|(edge_id, _)| brep.edges.iter().find(|edge| edge.id == *edge_id))
                .flat_map(|edge| edge.vertices.iter())
                .filter_map(|vertex_id| vertices.get(vertex_id).copied())
                .map(|point| {
                    let axial = (point - source_origin).dot(axis);
                    let projected_origin = source_origin + axis * axial;
                    let radius = (point - projected_origin).length();
                    (projected_origin, radius)
                })
                .filter(|(_, radius)| radius > Edge::precision_distance())
                .max_by(|a, b| a.1.total_cmp(&b.1));
            let (reference_origin, reference_radius) = boundary_point
                .ok_or_else(|| "no non-apex boundary vertex is available to establish cone reference radius".to_string())?;
            Face::face(&Surface {
                origin: reference_origin,
                axis_z: axis,
                axis_x: perpendicular(axis),
                kind: SurfaceKind::Cone { radius: reference_radius, semi_angle: *semi_angle },
            }, edge_handles.iter())
        },
        SurfaceGeometry::BSpline(surface) => {
            let rows = surface.control_points.len();
            let cols = surface.control_points.first().map_or(0, Vec::len);
            if rows == 0 || cols == 0 || surface.control_points.iter().any(|row| row.len() != cols) {
                return Err("NURBS surface control net is empty or ragged".into());
            }
            let points: Vec<DVec3> = surface.control_points.iter().flatten()
                .map(|point| DVec3::from_array(point.0)).collect();
            let weights: Vec<f64> = surface.weights.iter().flatten().copied().collect();
            let u_mult: Result<Vec<i32>, _> = surface.u_multiplicities.iter()
                .map(|value| i32::try_from(*value)).collect();
            let v_mult: Result<Vec<i32>, _> = surface.v_multiplicities.iter()
                .map(|value| i32::try_from(*value)).collect();
            let u_mult = u_mult.map_err(|_| "U knot multiplicity exceeds i32".to_string())?;
            let v_mult = v_mult.map_err(|_| "V knot multiplicity exceeds i32".to_string())?;
            Face::nurbs_surface(
                &points, &weights, rows as u32, cols as u32,
                &surface.u_knots, &u_mult, &surface.v_knots, &v_mult,
                u32::from(surface.u_degree), u32::from(surface.v_degree),
                surface.u_periodic, surface.v_periodic, &edge_handles,
            )
        }
        SurfaceGeometry::Other { type_name } =>
            return Err(format!("unsupported source surface family '{type_name}'")),
    }.map_err(|error| format!("OCCT face constructor: {error:?}"))?;

    if source.orientation == Orientation::Reversed { face = face.reversed(); }

    // Compare OCCT's generated face-relative p-curve against the source CAD-IR
    // p-curve at matching parameters. A successful MakeFace alone is not proof
    // that the original trimming boundary was reconstructed faithfully.
    verify_face_pcurves(brep, source, &face, edges)?;
    Ok(face)
}

fn verify_face_pcurves(
    brep: &BRepTopology,
    source_face: &cad_ir::topology::BRepFace,
    occt_face: &Face,
    edges: &HashMap<TopologyId, Edge>,
) -> Result<(), String> {
    let mut edge_ids = HashSet::new();
    for (edge_id, _) in face_boundary_uses(brep, source_face.id)? {
        edge_ids.insert(edge_id);
    }
    let parameterization = source_face.surface.parameterization();
    for edge_id in edge_ids {
        let source_curves: Vec<_> = source_face.edge_curves.iter()
            .filter(|curve| curve.edge == edge_id)
            .collect();
        if source_curves.len() != 1 {
            return Err(format!(
                "edge {} has {} source p-curves on face {}; seam or ambiguous branches are not supported yet",
                edge_id.0, source_curves.len(), source_face.id.0
            ));
        }
        let source_curve = source_curves[0];
        let edge = edges.get(&edge_id)
            .ok_or_else(|| format!("missing OCCT edge {}", edge_id.0))?;
        let generated = occt_face.pcurves_for_edge(edge, 9)
            .map_err(|error| format!("cannot inspect generated p-curve for edge {}: {error:?}", edge_id.0))?;
        if generated.len() != 1 || generated[0].points.len() != 9 {
            return Err(format!(
                "edge {} produced {} OCCT p-curve branch(es); exactly one nine-sample branch was expected",
                edge_id.0, generated.len()
            ));
        }
        let generated = &generated[0];
        // The current CAD-IR analytic surface descriptors do not carry a
        // complete U/V reference frame (for example cylinder X direction).
        // Their p-curves can be regenerated exactly from the 3D edge and
        // support surface, but raw UV coordinates cannot be compared across
        // kernels. Tensor-product NURBS surfaces do carry their full basis,
        // so those p-curves are compared parameter-for-parameter.
        if matches!(&source_face.surface, SurfaceGeometry::BSpline(_)) {
            let parameter_tolerance = 1.0e-8;
            if (generated.first - source_curve.range.start).abs() > parameter_tolerance
                || (generated.last - source_curve.range.end).abs() > parameter_tolerance
            {
                return Err(format!(
                    "edge {} p-curve parameter range differs: source [{}, {}], OCCT [{}, {}]",
                    edge_id.0, source_curve.range.start, source_curve.range.end,
                    generated.first, generated.last
                ));
            }
            for index in 0..9 {
                let fraction = index as f64 / 8.0;
                let parameter = source_curve.range.start
                    + (source_curve.range.end - source_curve.range.start) * fraction;
                let expected = source_curve.curve.point_at_parameter(parameter)
                    .ok_or_else(|| format!("source NURBS p-curve for edge {} cannot be evaluated", edge_id.0))?;
                let actual = generated.points[index];
                let du = periodic_delta(expected.0[0], actual.x, parameterization.u_period);
                let dv = periodic_delta(expected.0[1], actual.y, parameterization.v_period);
                if du.hypot(dv) > 1.0e-6 {
                    return Err(format!(
                        "edge {} NURBS p-curve mismatch at sample {}: source ({}, {}), OCCT ({}, {})",
                        edge_id.0, index, expected.0[0], expected.0[1], actual.x, actual.y
                    ));
                }
            }
        }
    }
    Ok(())
}

fn periodic_delta(a: f64, b: f64, period: Option<f64>) -> f64 {
    let direct = (a - b).abs();
    period.map_or(direct, |value| {
        let wrapped = direct.rem_euclid(value);
        wrapped.min(value - wrapped)
    })
}

fn face_boundary_uses(
    brep: &BRepTopology,
    face_id: TopologyId,
) -> Result<Vec<(TopologyId, Orientation)>, String> {
    let mut result = Vec::new();
    let mut loops: Vec<_> = brep.loops.iter().filter(|item| item.face == face_id).collect();
    if !loops.is_empty() {
        let outer_count = loops.iter().filter(|item| item.role == WireRole::Outer).count();
        if outer_count != 1 || loops.iter().any(|item| item.role == WireRole::Unknown) {
            return Err(format!(
                "face requires exactly one explicitly classified outer loop; found {outer_count} outer loop(s) and {} total loop(s)",
                loops.len()
            ));
        }
        loops.sort_by_key(|item| if item.role == WireRole::Outer { 0 } else { 1 });
        for boundary_loop in loops {
            if !boundary_loop.is_closed {
                return Err(format!("loop {} is open", boundary_loop.id.0));
            }
            for coedge_id in &boundary_loop.coedges {
                let coedge = brep.coedges.iter().find(|item| item.id == *coedge_id)
                    .ok_or_else(|| format!("loop references missing coedge {}", coedge_id.0))?;
                if coedge.pcurve_indices.len() != 1 {
                    return Err(format!(
                        "coedge {} has {} p-curve branches; seam/missing p-curve reconstruction is not yet supported",
                        coedge.id.0, coedge.pcurve_indices.len()
                    ));
                }
                result.push((coedge.edge, coedge.orientation));
            }
        }
        return Ok(result);
    }

    let face = brep.faces.iter().find(|item| item.id == face_id)
        .ok_or_else(|| "face record is missing".to_string())?;
    if face.wire_roles.len() != face.wires.len()
        || face.wire_roles.iter().filter(|role| **role == WireRole::Outer).count() != 1
        || face.wire_roles.iter().any(|role| *role == WireRole::Unknown)
    {
        return Err("face wires require exactly one explicit outer role and no unknown wire roles".into());
    }
    let mut wire_order: Vec<usize> = (0..face.wires.len()).collect();
    wire_order.sort_by_key(|index| if face.wire_roles[*index] == WireRole::Outer { 0 } else { 1 });
    for index in wire_order {
        let wire_id = face.wires[index];
        let wire = brep.wires.iter().find(|item| item.id == wire_id)
            .ok_or_else(|| format!("face references missing wire {}", wire_id.0))?;
        if !wire.is_closed { return Err(format!("wire {} is open", wire.id.0)); }
        if !wire.edge_uses.is_empty() {
            result.extend(wire.edge_uses.iter().map(|use_| (use_.edge, use_.orientation)));
        } else {
            return Err(format!("wire {} has no oriented edge uses", wire.id.0));
        }
    }
    Ok(result)
}

fn build_solid_from_shell(
    shell_id: TopologyId,
    brep: &BRepTopology,
    faces: &HashMap<TopologyId, Face>,
    tolerance: f64,
) -> Result<Solid, String> {
    let shell = brep.shells.iter().find(|item| item.id == shell_id)
        .ok_or_else(|| format!("shell {} is missing", shell_id.0))?;
    if !shell.is_closed { return Err("source shell is declared open".into()); }
    let report = brep.shell_closure_report(shell.id)
        .ok_or_else(|| "cannot calculate source shell closure".to_string())?;
    if !report.closed_by_uses {
        return Err(format!(
            "source shell is not closed by edge uses (open={}, non-manifold={})",
            report.open_edges.len(), report.non_manifold_edges.len()
        ));
    }
    if brep.shell_orientation_report(shell.id)
        .is_some_and(|orientation| !orientation.conflicting_edges.is_empty())
    {
        return Err("source shell has conflicting edge traversal orientations".into());
    }
    let face_refs: Result<Vec<&Face>, _> = shell.faces.iter()
        .map(|id| faces.get(id).ok_or_else(|| format!("face {} was not recovered", id.0)))
        .collect();
    Solid::sew(face_refs?, tolerance)
        .map_err(|error| format!("OCCT sewing/solid construction: {error:?}"))
}

fn record_solid_topology_map(
    solid: &Solid,
    shell: &cad_ir::topology::BRepShell,
    brep: &BRepTopology,
    source_faces: &HashMap<TopologyId, Face>,
    source_edges: &HashMap<TopologyId, Edge>,
    source_vertices: &HashMap<TopologyId, DVec3>,
    tolerance: f64,
    result: &mut RecoveredBrep,
) {
    let output_faces: HashSet<u64> = solid.iter_face().map(|face| face.id()).collect();
    let output_edges: HashSet<u64> = solid.iter_edge().map(|edge| edge.id()).collect();
    let output_vertices: Vec<_> = solid.iter_vertex()
        .map(|vertex| (vertex.id(), vertex.point()))
        .collect();

    for source_id in &shell.faces {
        if let Some(face) = source_faces.get(source_id) {
            let occt_id = face.id();
            if output_faces.contains(&occt_id) {
                result.face_ids.insert(*source_id, occt_id);
            }
        }
    }
    for source_edge in &brep.edges {
        if let Some(edge) = source_edges.get(&source_edge.id) {
            let occt_id = edge.id();
            if output_edges.contains(&occt_id) {
                result.edge_ids.insert(source_edge.id, occt_id);
            }
        }
    }

    // Vertex TShape IDs are mapped by unique point coincidence only. If two
    // source or OCCT vertices occupy the same point (common at seams), the
    // mapping is intentionally omitted rather than guessed.
    let shell_edge_ids: HashSet<TopologyId> = brep.shell_edge_incidence(shell.id)
        .unwrap_or_default()
        .into_iter()
        .map(|incidence| incidence.edge)
        .collect();
    let shell_vertex_ids: HashSet<TopologyId> = brep.edges.iter()
        .filter(|edge| shell_edge_ids.contains(&edge.id))
        .flat_map(|edge| edge.vertices.iter().copied())
        .collect();
    for source_vertex_id in shell_vertex_ids {
        let Some(point) = source_vertices.get(&source_vertex_id) else { continue; };
        let source_matches = brep.edges.iter()
            .filter(|edge| shell_edge_ids.contains(&edge.id))
            .flat_map(|edge| edge.vertices.iter())
            .filter(|id| source_vertices.get(*id)
                .is_some_and(|other| (*other - *point).length() <= tolerance))
            .count();
        let output_matches: Vec<_> = output_vertices.iter()
            .filter(|(_, other)| (*other - *point).length() <= tolerance)
            .collect();
        if source_matches == 1 && output_matches.len() == 1 {
            result.vertex_ids.insert(source_vertex_id, output_matches[0].0);
        }
    }
}

fn build_open_shell(
    shell_faces: &[TopologyId],
    faces: &HashMap<TopologyId, Face>,
    tolerance: f64,
) -> Result<Shell, String> {
    let face_refs: Result<Vec<&Face>, _> = shell_faces.iter()
        .map(|id| faces.get(id).ok_or_else(|| format!("face {} was not recovered", id.0)))
        .collect();
    Shell::sew(face_refs?, tolerance)
        .map_err(|error| format!("OCCT shell sewing: {error:?}"))
}

fn unit(vector: DVec3, label: &str) -> Result<DVec3, String> {
    if !vector.is_finite() || vector.length_squared() <= f64::EPSILON {
        return Err(format!("{label} is zero or non-finite"));
    }
    Ok(vector.normalize())
}

fn perpendicular(axis: DVec3) -> DVec3 {
    let reference = if axis.x.abs() < 0.8 { DVec3::X } else { DVec3::Y };
    axis.cross(reference).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perpendicular_is_orthogonal_and_unit_length() {
        for axis in [DVec3::X, DVec3::Y, DVec3::Z, DVec3::new(1.0, 2.0, 3.0).normalize()] {
            let value = perpendicular(axis);
            assert!((axis.dot(value)).abs() < 1.0e-12);
            assert!((value.length() - 1.0).abs() < 1.0e-12);
        }
    }

    #[test]
    fn rejects_invalid_sewing_tolerance() {
        let empty = BRepTopology {
            vertices: vec![], edges: vec![], wires: vec![], loops: vec![], coedges: vec![],
            faces: vec![], shells: vec![], solids: vec![], regions: vec![], bodies: vec![],
            compounds: vec![],
        };
        assert!(recover_brep(&empty, RecoveryOptions { sewing_tolerance: Some(f64::NAN) }).is_err());
    }
}
