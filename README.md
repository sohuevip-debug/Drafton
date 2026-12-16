# Navifuse

**Navifuse** is a native Windows desktop application for reviewing, inspecting, and coordinating engineering models. It is built in Rust with **egui/eframe 0.38**, **wgpu 30**, and **cadrum 0.9.3** (the current OCCT-backed geometry integration).

The application brings model viewing, clash review, spatial inspection, revision comparison, and 4D coordination workflows into one desktop workspace.

> **Project status:** Active development. The Mesh-based cad-IR display path and the main coordination workflows are present. B-Rep and Hybrid data are retained and inventoried by the consumer, but their complete conversion into OCCT shapes is not finished. Some format paths are display-oriented rather than source-native reconstruction. See [IR-CONSUMER-MIGRATION.md](IR-CONSUMER-MIGRATION.md) for the detailed engineering status and fidelity boundaries.

## What Navifuse provides

- **Model workspace** — native desktop interface with a model tree, 3D viewport, properties/task panels, status bar, and application log.
- **3D review** — shaded model display, topology edges, model navigation, selection/picking, and view controls.
- **Clash review** — run and stop clash checks, configure tolerance and filtering rules, inspect result pairs, and review results with status, owner, reviewer, comments, grid location, and viewpoints.
- **Coordination** — revision comparison, difference filtering/export, viewpoint handling, and TimeLiner-style task/plan association.
- **Inspection tools** — measurement, spatial index/statistics and box queries, ray picking, grids, sectioning, and appearance rules.
- **Exchange and reporting** — model export options and coordination outputs, including clash reports and BCF-related workflows.

The available commands and their maturity can vary as development progresses; the presence of a UI command does not imply complete production validation for every file type or workflow.

## Model formats and data pipeline

Navifuse is moving to a single, format-neutral **cad-IR** consumption architecture:

```text
RVM / RVT / VUE / NWD / NWC
          |
          v
Format parser + parser-owned IR adapter
          |
          v
     cad_ir::Document
       Mesh / BRep / Hybrid
          |
          v
  cad-ir-consumer (one consumer)
          |
          v
   OCCT / viewport integration
```

- **RVM** — parsed through `rvm-rs`, including supported ATT/TXT sidecars, then converted to `cad_ir::Document`.
- **VUE** — converted through the `vue-rs` IR adapter.
- **NWD/NWC** — converted through the `nwdc-rs` IR bridge.
- **RVT** — currently uses the `rvt-rs` GLB display-export route and maps the recovered scene into IR. It preserves the available hierarchy, transforms, shared mesh references, and PBR materials, but is **not** source-exact Revit B-Rep or a reconstruction of all native Revit semantics.
- **GLB** — supported as a display-oriented mesh input path; the current IR schema does not assign it a dedicated source-format variant.
- **STEP** — remains on a separate OCCT-based path today. It has **not yet** been unified as a parser-to-IR input through the common consumer.

### Architecture boundaries

- The **cad-IR** repository owns the format-neutral document model and Mesh/BRep/Hybrid data contract. It remains independent of OCCT handles and frontend scene objects.
- Format-specific parser-to-IR adapters belong with their parser projects. Navifuse reuses those adapters rather than maintaining duplicate format bridges.
- Navifuse has one format-neutral `cad-ir-consumer`; it dispatches by IR representation, not by source file format.
- The consumer currently materializes Mesh data for viewport display. B-Rep and Hybrid hand-off references and mapping coverage are retained, but complete OCCT `TopoDS_Shape` construction is still outstanding.
- Unknown units and unsupported source information must remain explicit. Navifuse does not silently assume millimetres or fabricate missing topology mappings.
- Inventor support is deferred pending a dedicated parser. The abandoned cadmpeg/MPEG path is not part of this project.

For the verified migration inventory, fidelity notes, remaining work, and verification boundary, read [IR-CONSUMER-MIGRATION.md](IR-CONSUMER-MIGRATION.md).

## Technology

| Area | Technology |
|---|---|
| Language | Rust (edition 2024) |
| Desktop UI | egui / eframe 0.38 |
| GPU rendering | wgpu 30 |
| Geometry integration | cadrum 0.9.3 / Open CASCADE |
| IR contract | cad-IR |
| Coordination crate | `coordination` workspace member |
| IR integration | `cad-ir-consumer` workspace member |

The workspace currently contains the application, `cad-ir-consumer`, and `coordination`.

## Build on Windows

The supported CI build target is **Windows x64 MSVC**.

### Requirements

- Visual Studio Build Tools with the MSVC C++ toolchain and Windows SDK.
- Rust toolchain specified in [rust-toolchain.toml](rust-toolchain.toml) (currently Rust 1.95).
- Git access to the private `sohuevip-debug/cad-IR` dependency.
- The native OCCT build prerequisites required by the pinned cadrum revision.

### Local build

From the repository root, in a PowerShell terminal:

```powershell
rustup show
cargo check --workspace --all-targets
cargo build --workspace --release --bin navifuse
```

The first native build may take a while because the OCCT-backed dependency needs to be built. The Git dependencies are pinned in [Cargo.toml](Cargo.toml); update them deliberately and keep the related parser/IR contracts compatible.

### GitHub Actions

The **Navifuse Windows x64 Build** workflow supports pushes to `main` and manual dispatch. It builds the release executable for `x86_64-pc-windows-msvc` and uploads `navifuse.exe` plus `BUILD_INFO.txt` as the `Navifuse-Windows-x86_64` artifact (14-day retention).

The workflow needs a repository Actions secret named `PRIVATE_DEPS_TOKEN` with read access to the private `cad-IR` repository. It also caches the OCCT 8.0.2 native build directory to reduce subsequent build times.

## License

Navifuse project code is licensed under the **PolyForm Noncommercial License 1.0.0**. See [LICENSE](LICENSE) for the full terms.

This is a **noncommercial license**, not an OSI-approved open-source license. It does not grant general permission to use, distribute, or modify Navifuse for commercial purposes. Commercial use requires separate permission from the applicable copyright holder. Do not assume that internal use by a for-profit organization is automatically permitted; consult the license text for its exact permitted purposes and organization-specific provisions.

Third-party dependencies and bundled components retain their own licenses and obligations. Review the licenses of cadrum, Open CASCADE, cad-IR, and each format parser before redistribution.
