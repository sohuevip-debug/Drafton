# Recognition engine

Drafton retains Quiddity 0.7.3 and its Haecceity kernel as the recognition engine.
CAD-IR is the source B-Rep and topology ID namespace; cadrum/OCCT continue to
provide exact recovery, rendering, picking and a temporary HLR comparison backend. The source
incidence graph is retained for validation and identity mapping, not machining
feature inference.

GUI, STEP and headless evaluation call the same upstream adapter. OCCT recovery
and adjacency classification are no longer mandatory to invoke Haecceity.
Unmapped or invalid source geometry is reported as an explicit failure; recognition
does not fall back to mesh or handwritten recognizers. Only accepted Quiddity
features and explicitly published membership relations are mapped to the UI.
Surface/curve carriers and dihedral classes come from Haecceity; explicit source
structure is displayed separately. Unsupported types are not inferred.

The batch inventory schema is now drafton.quiddity-inventory.v1; historic native
inventory scoring scripts need to be updated for the upstream families. Native
OCCT identity/dihedral checks are still available as independent audit diagnostics,
not as prerequisites to recognition.

Known adapter limits remain: cone reference radius, periodic NURBS, source UV
frames and some trim conversions. Do not count a conversion failure as a zero
feature success. Windows Release build and real model regressions are required
before merging this change.

## HLR backend migration

Haecceity is the primary B-Rep HLR backend for all four existing drawing cameras.
The adapter retains native exact projected intervals when the upstream kernel
provides them and maps Part-local Face/Edge origins to CAD-IR TopologyIds.
Silhouettes and section outlines may be sampled only, as documented upstream.
The existing drawing cleanup/render/export path still uses sampled points.
OCCT HLR is a named fallback, never credited as a Haecceity success.

The exact source extraction and native adjacency audit bridge moved to
`occt-topology`; the old native cylindrical, bore-wall, frustum and recess
recognizers have been removed from `occt-hlr`. Its HLR-only bridge remains
for independent comparison.

`drafton --audit-hlr manifest.json output.json` runs both backends on the same
verified B-Rep and four cameras, records exact-interval coverage, curve classes,
source/visibility differences, 2D bounds, sampled lengths, elapsed time and a
Haecceity midpoint section. The section API is exposed to the audit path,
not yet a drawing-menu command. A comparison being available does not imply
accuracy. No automatic retirement of OCCT HLR is permitted until the Windows
Release tests and real-model visual/identity/section comparisons pass.

### Source-exact parameter metadata

Recognition and HLR now share the geometry-local CAD-IR `BRepParameterFrames`.
Source-certified analytic x/z axes and conical reference radius are passed to
Haecceity instead of being inferred from manufacturing features. Ellipses
require a source major-axis direction. Conic trim intervals are checked against
the actual upstream endpoint inversion before recognition. Only complete,
source-frame-aligned linear UV branches with endpoint/interior checks are
passed to Haecceity's p-curve sizing API; unsupported nonlinear branches remain
explicitly unattached, not approximated as lines. The STEP native snapshot v3
carries conic x axes and analytic surface frames/reference radii, and the STEP
document preserves them as geometry-local metadata. Legacy v2 snapshot fixtures
remain readable. Periodic NURBS and general exact 2D p-curve conversion remain
open; indirect frames are not published as right-handed source metadata.

### Original STEP path (OCCT/XDE import retained)

STEP import/display/instance placement still use OCCT/XDE. CAD-IR is the
identity and display data model, not a STEP parser. Recognition and HLR read
the original STEP file independently with Haecceity `StepFile`. A cached
definition-local Part is used for XDE geometries; the direct-open fallback uses
placed Parts. No STEP round-trip or regenerated analytic geometry is used for
this path. The original Part is passed unchanged into Quiddity and HLR.

Snapshot v4 publishes three independent OCCT trim witness points per
non-degenerate edge, alongside the existing face moments/identity evidence.
The importer retains these as derived geometry metadata. An ordered view of
the existing CAD-IR arena is built only after unique Face and Edge matches,
matching face moments, exact upstream edge evaluation at the witness points,
and source incidence. Original STEP entity/instance IDs are exported in audit
and dataset reports. Identical ambiguous parts, singular/degenerate topology,
kernel count differences, missing moments, and failed source/trim identity are
explicitly refused rather than guessed. Reopen STEP files imported before
witness metadata was added. Section projection shares the mapped native Part
in the HLR audit. This is an implementation, not yet a real-dataset acceptance.

### Phase 2: native recognition menu and inventory audit

The pinned Quiddity 0.7.3 evidence API is the source of truth
(`evidence_view::PHYSICAL_FAMILIES`, `RECESS_SOURCE_FAMILIES`).
The menu uses the adapter's shared catalog. The original HoleRecord's
`bottom`, `cbore`, `csink`, `spotface`, `outer_steps`, and `far_steps`
are projected as UI filters, as are the native SectionRecess's
`classification.feature_kind` and `classification.section_shape`.
These filters overlap; their counts must not be summed as distinct
physical features. Unknown hole bottoms are not classified as blind.
Standalone countersink records are not duplicated to manufacture holes.

Eight recess source families are consolidated by the original evidence
view into section_recesses. Those source families no longer have misleading
independent menu counters. Levels, risers and repeating radial profiles
remain supporting evidence, not accepted manufacturing occurrences.
No unsupported keyway/shaft subtype or geometric relationship is inferred
from these fields. The original records and exact IDs remain unchanged.

The headless upstream inventory export now includes
`original_inventory_parity`, with per-family accepted/support/refusal counts,
native schema and coordinate space, and the exact parameter/face/edge
inventory verification result. A topology-only/skipped recognizer run does
not claim complete recognition or successful parity. This is publication
parity for the same original run, not independent ground truth or a
real-model precision/recall claim. Real-model regressions and Windows build
remain mandatory.

The topology ribbon also displays native Haecceity `Part::arc` face-pair
classifications as distinct face-pair groups with both source Face IDs.
A multi-edge face pair can have an original aggregate result without proving
each individual edge's class; per-edge attribution remains unchanged.
Retired AAG and transition-candidate buttons are removed; verified original
fillet/chamfer groups remain. The generic geometric relationship buttons
still await an applicable original native relationship API.

### Phase 2: full native recognition reference and native subtypes

The STEP headless evaluator now runs Quiddity's separate native
`recognise_with` and `recognition::document` reference (recognition/6)
against the already identity-verified Haecceity Part. The report contains the
full native document and counts per family, unique defining-face matches,
exact constituent-face and parameter equality, and unmatched/ambiguous
records. Native unproved/refusal/support records are not counted as verified
manufacturing features. The two native publication APIs have different
coverage and frame handling; a difference is a diagnostic, not by itself a
ground-truth false negative. The reference is evaluation-only, so normal
interactive recognition is not run twice.

Additional menu filters project the published TurnedBody profile segment
kind/side and bores, Fillet side/turned and Chamfer turned fields, and the
original deserialised HolePattern variants. They do not classify geometry or
create occurrences. An external cone segment is not automatically a shaft
feature. Full recognition-only families still require explicit source-ID and
membership mapping before they can be added to the Evidence-based GUI.

Native member indices are retained in accepted feature records and also
included in the headless inventory. The exact source-member order and each
forward/backward mapped relation are audited before claiming Evidence parity.
An unknown member-bearing family, missing member or altered order is not
silently published as a complete combination.

### Phase 2: verified recognition/6 supplement in interactive recognition

The existing evidence/1 result is audited first, as before. On an ordered
CAD-IR/Haecceity mapping, the separate original recognition/6 API now supplies
the following additional families: cylindrical profiles, annular/face/round
grooves, tapers, V-grooves, semicircular blind slots, V-channels, rectangular
through notches, prismatic through cuts, gusset/slot/pocket/section-recess
patterns. Only native Verified records are considered. The adapter preserves
native record IDs, unmodified parameters, defining/constituent face indices
and mapped CAD-IR IDs. Native pattern membership is resolved in record order
against uniquely matching verified records with exact face identities; the
original record's constituent domain must contain all member constituent
faces. Unresolved members refuse the supplemental pattern rather than
inventing a match. In particular a legacy pocket source is not assumed to
equal an aggregated section recess. No extra geometric recognizer is used.

No evidence/1 index is claimed for a recognition/6 feature. The UI and batch
export identify both original namespaces and expose the supplement's
separate publication status and rejected-record reasons. Legacy recess
sources represented by section_recesses and oriented pattern aliases merged
by recognition/6 are not repeated as independent menu counters.

Interactive recognition currently invokes both native APIs: evidence/1
unframed for stable existing placement and recognition/6 for the missing
families. This is a temporary performance cost, not an alternative local
algorithm. The headless evaluator reuses the full native document (no third
recognition). Completion of all supplemental families is not a real-model
accuracy or Windows build claim.

### Phase 2: direct Haecceity analytic geometry relations

The pinned native `kernel::measure` module exposes `plane`, `axis`,
`parallel`, `perpendicular`, `coplanar`, `same_axis` and `coaxial`.
Drafton enumerates unordered resolved analytic carriers per original solid
(or the separate unowned/open topology scope) and publishes only these
predicates' positive results, with both source Face IDs. No application
tolerances or geometric fitting are introduced. In the original API
`same_axis` means the same line at any radius; `coaxial` also requires the
same diameter. Coplanar means same-facing plane normals, and perpendicular
axis directions do not establish an actual intersection. The native axis
extractor in this release admits cylinders only.

The relation evaluation has an explicit per-definition 250,000 candidate-pair
budget to protect large views from quadratic publication. A whole scope
outside the budget is left unexamined, not silently truncated. Eligible
faces, candidate/checked pairs, skipped scope count and relation count are
exposed in the property summary and headless export. This coverage is
separate from recognition of machining features and never implies complete
coverage of other surface types.

### Phase 2: native pattern members independent of GUI aliases

A verified recognition/6 pattern now keeps all native member IDs and exact
constituent groups even when an independent evidence/1 row is absent, such
as a pocket consolidated into section_recesses. Its native member payload
count, expected family, verification status, unique IDs, section-recess
ordinals, source index bounds, and inclusion within the parent's constituent
set must all pass. A missing, malformed or unproved **native** member still
refuses the entire pattern. Optional links to existing independent GUI rows
are created only for unique exact identities; unresolved links are exported
separately as `unlinked_ui_members`, not guessed or counted as vanished
physical pattern members. The original groups remain highlightable with
the parent pattern and the property view shows the native member IDs.


### Phase 2/3 corrective integration: native coverage and drawing requirements

- A successful CAD-IR recognition publishes the original Haecceity relation
  coverage from the mapped recognition result, not a second AAG-only summary.
- An incomplete supplemental recognition/6 mapping is a recognition failure
  for drawing eligibility; verified evidence/1 rows remain independently
  audited and available. Mapping parity is not machining ground-truth accuracy.
- Legacy feature/overall dimension-annotation builders compile only in tests
  as historical regression comparators. Preview and ordinary SVG export no
  longer derive hole depths, overall dimensions or centerlines from these
  builders.
- The output ribbon can attach the unchanged Quiddity native dimension
  requirements inventory to the exported SVG metadata, with explicit
  not-placed status. The native planner's fresh HLR projection index must
  match the cached native projection (typed origin, segment, visibility,
  samples and exact curve parameters); OCCT fallback cannot be bound to it.
  Plain geometry export remains available without the planner.
- Native PMI attachment/visible dimension placement is not yet certified.
  Never represent the requirements inventory as a complete dimensioned
  manufacturing drawing. Windows compilation and model-level accuracy
  regression are separate acceptance gates.

### Phase 3: original Haecceity linear PMI presentation

The pinned 0.7.3 `presentation` feature is enabled (no additional dependency).
`Required::dimension_kind`, native PMI face anchors, `measurements_for_part`,
`dimension` and `Ladder::draw` now drive a first constrained placement path.
Only a single unambiguous planar face at each end of a single location claim
is lowered. Witness stations, native measured nominal, direction, and the
front-facing true-size HLR view must agree with the Quiddity requirement.
Others retain an explicit unplaced reason; no dimensions are invented.
SVG uses native stroke polylines, including text and arrow glyphs, once, and
fits their bounds with the drawing. The report retains every required and
conveyed claim and reports native placement separately. This is not a complete
manufacturing drawing or a claim of model-level accuracy. Native size, pattern,
centreline, and datum/tolerance bindings remain a separate acceptance gate.

The next native PMI slice also binds a solitary, unthreaded, single-wall bore
with the original `bore.diameter` role. It checks native cylinder radius,
original nominal, resolved mouth, original visibility ray and the non-mirrored
orthographic view; `dimension_in` and `Layout::place` draw the annotation. The
layout reserves accepted native linear strokes before adding diameter callouts.
Compound, threaded, grouped, and ambiguous bores remain unplaced; no partial
coverage is reported as a fully dimensioned drawing.

### Phase 3: Native compound bore diameter stages

The adapter reads the exact `Size.stage` and role emitted by Quiddity, including
counterbore, spotface and explicitly indexed near/far steps. The bore's own
stage or the original simple-through-wall support is used only when given.
Haecceity axis/coaxial queries verify those constituents; no search for similar
cylinders is performed. All stage IDs remain in the SVG and the mouth face
must belong to that stage. The selected view must contain that stage's visible
projection, not merely some other face of the same compound hole. A cone,
thread, pattern, or unresolved stage remains unplaced. Split cylindrical
stages preserve all original face IDs, not just the chosen callout rim.

### Phase 3: native planar depth witnesses

For a non-threaded native hole size only, the explicit `DepthEnd::Faces`
start/end pair and original stage are bound to a native PMI size feature.
Unknown/through bore bottoms, ambiguous or nonplanar ends, and multi-member
claims remain unplaced. Haecceity measures the two actual faces and draws
through the shared native linear ladder, provided the native signed stations,
nominal, axis, end faces and true-size visible orthographic view agree. When
measurement is valid but the original endpoint projection is not visible, the
report keeps the native measurement and unplaced reason (section required),
not a misleading depth line on an ordinary drawing. The SVG publication
checks the ordered start/end IDs and the stage ID set independently.

### Phase 3: turned step diameter presentation

Use `Input.sizes`' original feature ID, role, nominal and constituent face
set directly. Haecceity validates the supplied common cylinder axis/diameter,
confirms an external shaft site with `shaft_end`, obtains the native feature
site, and draws the callout with `Layout::on_feature`. A true orthographic
annotation plane, visible original stage and native ray proof are required.
No matching cylinders are added to the original feature; all its source face
IDs are checked again at SVG publication. The drawing ribbon reports the
extended hole/shaft capability, not complete dimensioning.

### Phase 3: native section-bound hole depth

When annotation export is enabled, the section command uses the same Part
and the already returned `project_section_with_origin` curves to build its
Quiddity requirement inventory. It does not redo ordinary HLR views. A visible
Sharp Face origin is an original section trace in the pinned Haecceity API;
Outline silhouettes and unclassified edge-following cuts do not certify an
endpoint. The original cylinder axis must lie in the selected section plane,
both native planar end faces and a stage face must be cut, and both original
PMI witness feet must lie in the section plane. The native ladder's annotation
plane must match the selected view. Unresolved cases stay unplaced. SVG
publication independently checks cut identities and refuses section-bound
annotations on ordinary sheets. No new section, recognition, or sizing
algorithm is implemented.


### Phase 3: native counted bore PMI and plane-to-bore-axis locations

For counted `bore.diameter` requirements use only the planner's `covers`,
`count`, and (when present) original `Pattern::pmi_feature`. Equivalent
unpatterned holes use Haecceity's MultipleElements group, not an independent
grouping rule. Each member must have an exact verified recognition record
and a nonempty, disjoint bore stage. Counted drilling spans whose count
differs from the number of records are not flattened into a false group.
Every member's native mouth site must be visible in the same end-on
orthographic view; `dimension_in` generates the repeated-feature notation.
SVG publication rechecks all member and site identities.

A single verified bore's location from an original planar reference can
lower to native PMI when both anchor faces are explicit. Haecceity
`measure::between` checks the plane-to-axis quantity and direction, and the
native linear ladder draws the actual centreline witness, not a wall point.
The end-on view and ray visibility must agree; grouped, tangent or ambiguous
location claims stay unplaced. This does not implement new feature recognition.

Nested countersinks and mouth chamfers retain the original cone records and
distinct major-diameter, included-angle, radial-setback and surface-angle
quantities; they are not rendered as ambiguous generic size callouts yet.
The report publishes exact native deferred face bindings and counts by
placement state and refusal reason. These counts are adapter coverage,
not independent feature-recognition accuracy or drawing completeness.


### Phase 3: original countersink projection and native pattern pitch

Single-seat countersink diameter and included-angle requirements retain the
original verified nested record. Only the original cone's unique major
circular edge, matching the published diameter, position and cone angle,
can be used. Its original HLR edge projection must be an exact visible
circle in an end-on orthographic view; a native visibility ray must also
agree. Native PMI values and native presentation strokes provide the
diameter and full-angle notation, explicitly labelled CSK. A multi-seat,
split, hidden or ambiguous rim is not guessed.

Native grid/line pitch claims preserve the planner's covered-member IDs,
adjacent pair, direction, nominal and interval count. The actual two bore
axes are measured by Haecceity, with native witness and layout output;
the leader spans one adjacent pitch, not the total pattern span.

Paper settings now include explicit scales through 1:1000, configurable
frame margins and thickness, hidden-line dash/gap, native PMI stroke width,
and user-entered material, revision and checker. Native annotation text
height remains engine-owned and scales with the geometry; no false paper
font-height setting is exposed. These are sheet settings, not recognisers.


### Phase 3: deferred feature reference annotations, PCD and native HLR

A separate optional REF layer reads only verified original machining records
that exactly match a native deferred planner identity. Fillet radius, chamfer
legs, slot width/length, pocket width/length/depth, channel width and boss
diameter/height are displayed verbatim using native decimal notation, native
trimmed-face site and visibility queries and native placement strokes. This
layer is not a new dimension planner and is not included in established
required-dimension placement counts. Ambiguous, superseded or unproved
records and hidden sites are not placed. The ordinary-sheet ribbon explicitly
enables this layer; section sheets still use only certified section PMI.

The bolt-circle diameter is one native PCD requirement, not a repeated bore
diameter. The exact verified pattern record, centre, diameter and member
records must agree with the planner and the native member axes. The existing
grouped mouth-site placement is reused and the callout is explicitly PCD.
No new circle fit or fictitious physical circle is emitted.

The original Haecceity exact interval is checked against its sampled first
and last points without rebuilding or reversing it. Ordinary native HLR
no longer runs legacy projected-edge loop reconstruction; independent
visibility intervals are not closed section boundaries. Section contours
still need presentation closure verification because the native section
API returns individual intersection traces, and the OCCT fallback remains
available for mixed solid/shell input and independent comparison. Removal
of occt-hlr still requires platform compilation and real-model dual-engine
regression; occt-topology and CAD-IR extraction are independent.
