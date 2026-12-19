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
