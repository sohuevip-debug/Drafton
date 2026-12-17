# Recognition module layout

- `topology/`: B-Rep AAG, graph queries, generic matching, topology and geometry features, non-destructive folding. `EdgeAdjacencyKind` belongs here.
- `machining/`: feature-specific seed rules, native OCCT evidence, revolved profiles, planar recesses, hole patterns and instance inventory. `legacy_quiddity.rs` is the frozen legacy Quiddity compatibility implementation; do not extend it for native rules.
- `main.rs`: document lifetime, orchestration and UI. `drawing_engine.rs`: projection and drawing integration.

Native feature rules consume the original AAG; inferred folded connections are never physical edge IDs. Geometry uses definition-local coordinates and source units until evidence conversion to mm. Keep native evidence and legacy results separate.
 
`machining/evidence.rs` is the shared record contract. `machining/test_support.rs` is compiled only in tests. `rounded_recess.rs` verifies half-circle trims and tangent walls; outward arc sweep is not asserted.
