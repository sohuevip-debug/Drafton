# Drafton

**English** | [简体中文](README.zh-CN.md)

**A CAD engineering and manufacturing intelligence platform**

CAD Engineering · Technical Drawing · AI-assisted Manufacturing Analysis

[![Version](https://img.shields.io/badge/version-0.3.0-blue)](Cargo.toml)
[![Rust](https://img.shields.io/badge/Rust-2024-orange)](Cargo.toml)
[![Platform](https://img.shields.io/badge/platform-Windows%20x64-blue)](.github/workflows/windows-build.yml)
[![License](https://img.shields.io/badge/license-PolyForm%20Noncommercial-lightgrey)](LICENSE)
[![Windows Build](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml/badge.svg)](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml)

## Overview

Drafton is a Rust-based desktop CAD engineering application for mechanical design, process engineering, manufacturing assessment and industrial 3D data analysis. It connects heterogeneous CAD data, exact geometry and topology, engineering feature recognition, technical drawings, design for manufacturing (DFM), and AI-assisted manufacturing prediction.

Rather than replacing a full parametric CAD authoring system, Drafton focuses on reading, understanding and analyzing existing industrial models for downstream engineering decisions. Its guiding principles are **B-Rep first, a unified data model, traceable engineering results, and complementary deterministic and AI-based analysis**.

## Core capabilities

| Module | Scope |
| --- | --- |
| CAD import | Unified geometry definitions, assembly occurrences, units and transforms through CAD-IR |
| Exact geometry | B-Rep reconstruction with cadrum / OCCT and original face, edge and vertex identities |
| 3D visualization | GPU rendering, assembly browsing, selection, geometry highlighting and analysis overlays |
| Geometric topology | Surface and curve types, attributed adjacency graphs and geometric relationships |
| Machining features | Quiddity and AAG-rs integration for holes, slots, pockets, shafts, fillets and chamfers |
| Technical drawings | Hidden-line removal, multiple views, drawing workspace, annotation candidates, PMI and export |
| DFM | Process rules, geometry checks, wall thickness, draft, tool accessibility, undercuts and reporting |
| AI assessment | Model registry, on-demand inference, face-level process classification, part-level aggregation and AI/DFM comparison |

These are areas covered by the current codebase, not a claim that every format, feature class, process rule or prediction model has been validated for production use.

### 1. Multi-format CAD and exact geometry

CAD-IR provides a common data entry point targeting STEP, SolidWorks, Inventor, NX, CATIA, Creo and other industrial CAD formats. Separate definitions and occurrences represent part geometry and assembly instances while preserving geometric and topological identity.

Exact B-Rep geometry supports geometric queries, recognition, drawings and manufacturing analysis. Display meshes serve GPU rendering and are linked to topology through identity mappings; triangulation is not treated as equivalent to an exact solid. Failed geometry recovery must remain diagnosable, with approximate or unavailable assessments explicitly identified.

Native-format recovery, complex surfaces and assembly compatibility still require model-by-model regression testing.

### 2. Geometry understanding and machining feature recognition

Drafton separates geometric topology analysis from manufacturing semantics:

- **Geometric topology:** surfaces, curves, face adjacency, convexity and concavity, tangency, coaxiality and coplanarity.
- **Machining semantics:** multi-entity manufacturing features with associated faces, dimensions and positions.
- **AAG-rs:** attributed adjacency graphs and graph-learning capabilities.
- **Quiddity:** upstream recognition and annotation planning without unnecessarily duplicating established algorithms.

Stable face and edge identities connect recognition results to the 3D viewport and provide reusable geometric evidence for drawings and DFM.

### 3. Technical drawings and PMI

The drawing subsystem focuses on exact geometric projection, hidden-line removal, sheet organization and engineering annotations. The codebase includes a Haecceity projection path with an OCCT HLR fallback, drawing workspace and document modules, manual editing, review, export and product manufacturing information (PMI).

The objective is to maintain associations between 3D geometry, recognized features, 2D projections and annotations, while improving automatic view layout, multi-sheet management and drawing generation.

### 4. Design for manufacturing

The independent DFM-rs engine combines exact geometry, machining features and process rules for manufacturing workflows such as CNC machining, sheet metal, injection molding and additive manufacturing.

- Geometry checks and process constraint assessment.
- Material, equipment, tool and rule threshold configuration.
- Rule activation and JSON / CSV rule-pack management.
- Severity classification, associated-face highlighting, analysis overlays and JSON reports.
- Shared analysis results across repeated occurrences of the same geometry definition.

Assessment quality depends on geometry completeness, rule configuration and process data. Approximate results must not be presented as exact manufacturing conclusions.

### 5. AI manufacturing assessment and prediction

The AI module uses an independent model registry and on-demand inference through the AAG-rs manufacturing runtime. Current integration includes Process-GNN face-level process classification, probabilities, part-level aggregation, face coloring, caching and report export.

Process classes include rough turning, rough milling, drilling, finish turning, finish milling, and combined drilling/reaming, turning/grinding, milling/grinding and drilling/grinding operations.

Research directions include manufacturing feasibility assessment (BenDFM / BenDFM-U) and manufacturing performance prediction (VIRL), such as CNC machining time, additive manufacturing time and manufacturing residual stress. These tasks depend on available datasets, model weights, task heads and independent validation; they are not established prediction capabilities.

**AI prediction does not replace deterministic DFM.** Both can run independently and their results can be compared. Missing weights, unsuitable inputs or quarantined models must produce explicit unavailable statuses rather than fabricated predictions.

## System architecture

```mermaid
flowchart TD
    A["Industrial CAD files"] --> B["CAD-IR · Canonical data model"]
    B --> C["cad-ir-consumer · Exact geometry recovery"]
    C --> D["cadrum / OCCT · B-Rep"]
    B --> E["Assembly and display data"]
    D --> E
    D --> F["Topology extraction / AAG"]
    F --> G["Quiddity / Machining features"]
    D --> H["Haecceity / OCCT HLR"]
    H --> I["Drawings / PMI"]
    G --> I
    D --> J["DFM-rs · Deterministic analysis"]
    G --> J
    F --> K["AAG-rs · AI inference"]
    J --> L["Manufacturing assessment and comparison"]
    K --> L
    E --> M["egui / wgpu · Desktop viewport"]
    I --> M
    L --> M
```

## Technology stack and project ecosystem

| Component | Responsibility |
| --- | --- |
| Rust 2024 | Application, data processing and engineering logic |
| egui / eframe 0.38 | Native desktop UI |
| wgpu 30 | GPU rendering |
| [CAD-IR](https://github.com/sohuevip-debug/cad-IR) | CAD adapters and canonical intermediate representation |
| [cadrum](https://github.com/sohuevip-debug/cadrum) / OCCT | Exact geometry kernel and Rust bindings |
| cad-ir-consumer | Conversion from CAD-IR to exact geometry and display scenes |
| occt-topology | OCCT topology and attribute extraction |
| occt-hlr | OCCT hidden-line projection adapter and fallback |
| [AAG-rs](https://github.com/sohuevip-debug/AAG-rs) | Attributed adjacency graphs, feature analysis and AI manufacturing inference |
| Quiddity / Haecceity | Feature recognition, projection and engineering annotations |
| [DFM-rs](https://github.com/sohuevip-debug/DFM-rs) | Independent design-for-manufacturing analysis engine |

## Download and build

Windows x64 (MSVC) is the primary development and validation platform. Check [Releases](https://github.com/sohuevip-debug/Drafton/releases) or [Windows Build Actions](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml) for available build artifacts.

### Building from source

Requirements include Rust 1.95.0, MSVC C++ build tools, the Windows SDK and read access to the required dependency repositories. Native OCCT dependencies are handled by the cadrum build process.

The current Cargo configuration requires CAD-IR and DFM-rs as sibling directories:

```text
workspace/
├── Drafton/
├── cad-IR/
└── DFM-rs/
```

With compatible dependency revisions checked out, run the following commands from the Drafton directory:

```powershell
rustup toolchain install 1.95.0
rustup target add x86_64-pc-windows-msvc --toolchain 1.95.0
cargo +1.95.0 metadata --format-version 1
cargo +1.95.0 build --release --target x86_64-pc-windows-msvc -p cadrum
cargo +1.95.0 build --release --target x86_64-pc-windows-msvc -p drafton
```

Expected executable: `target/x86_64-pc-windows-msvc/release/drafton.exe`.

CAD-IR is currently a restricted-access dependency. CI requires a `PRIVATE_DEPS_TOKEN` or `SAICAD` secret with read access. Refer to [Cargo.toml](Cargo.toml) and the [Windows build workflow](.github/workflows/windows-build.yml) for dependency revisions. This is not yet a standalone distribution that can be built without authorization, and these instructions do not establish that the current revision has passed full CI.

## Development roadmap

| Area | Priorities |
| --- | --- |
| CAD data | Native-format exact B-Rep recovery, complex surfaces, assembly transforms and large-model performance |
| Visualization | Normals, outlines, lighting, materials, anti-aliasing and GPU resource management for large assemblies |
| Feature recognition | Per-class accuracy on real datasets, instance segmentation and topology mapping |
| Drawings | Projection accuracy, automatic annotations, multi-sheet layout and engineering deliverable quality |
| DFM | Process rule coverage, exact geometric evidence and real manufacturing case validation |
| AI | Weight and dataset management, prediction accuracy, applicability, model versioning and uncertainty |
| Engineering | Windows releases, reproducible builds, benchmarks and end-to-end regression |

## Contributing and feedback

Bug reports, feature requests and reproducible examples are welcome through [Issues](https://github.com/sohuevip-debug/Drafton/issues). For geometry, recognition or manufacturing analysis issues, include the application version, model format, expected and actual results, and diagnostic logs. Only share models you are authorized to distribute.

## License

Drafton is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE), which permits specified noncommercial uses. It is not an OSI-approved open-source license permitting unrestricted commercial use. Commercial use requires separate authorization. Third-party components remain subject to their respective licenses.

Drafton is under active development. Engineering analysis and prediction results require professional review and must not be used for production decisions without validation.

---

**Drafton — From CAD Geometry to Manufacturing Intelligence.**
