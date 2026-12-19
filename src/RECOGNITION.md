# Recognition engine

Drafton retains Quiddity 0.7.3 and its Haecceity kernel as the recognition engine.
CAD-IR is the source B-Rep and topology ID namespace; cadrum/OCCT continue to
provide exact recovery, rendering, picking and HLR independently. The source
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
