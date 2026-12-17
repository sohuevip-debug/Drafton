# Drafton Drawing Engine — Phase 1 reference HLR regression

This report records an **independent OCCT reference run** against four user-provided STEP models. It is useful for checking that the models are valid B-Rep inputs and that native HLR produces visible, hidden, outline, and G1-smooth output at realistic model sizes.

## Verification boundary

- Runtime: Python OCP 7.9.3.1 (OCCT 7.9.3 binding).
- Algorithm: `HLRBRep_Algo` + `HLRBRep_HLRToShape`.
- Views: Front, Top, Right, Isometric.
- Counts below are aggregate HLR filter counts from `VCompound()`, `HCompound()`, `OutLineVCompound()`, and `Rg1LineVCompound()`.
- The source STEP files were read from the user's file library and are **not copied into this repository**.
- This is **not** a pass of Drafton's Rust/CXX adapter or the pinned OCCT 8.0.2 build. Final acceptance still requires the manual Windows MSVC build and the same fixtures through `occt-hlr::project` plus CAD-IR `TopologyId` mapping.

## Model topology and HLR results

Counts are edges returned by the named aggregate HLR filter.

| STEP model | Solids | Faces | Edges | View | Visible | Hidden | Outline | Rg1 smooth | HLR time |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|
| Cabinet 3 step.STEP | 62 | 4,264 | 20,512 | Front | 112 | 7,343 | 0 | 18 | 1.82 s |
| Cabinet 3 step.STEP | 62 | 4,264 | 20,512 | Top | 210 | 6,416 | 0 | 24 | 1.39 s |
| Cabinet 3 step.STEP | 62 | 4,264 | 20,512 | Right | 130 | 7,048 | 0 | 16 | 1.67 s |
| Cabinet 3 step.STEP | 62 | 4,264 | 20,512 | Isometric | 404 | 8,144 | 36 | 88 | 1.73 s |
| N1303-TE112BFC.stp | 126 | 1,746 | 8,964 | Front | 505 | 2,877 | 0 | 12 | 3.43 s |
| N1303-TE112BFC.stp | 126 | 1,746 | 8,964 | Top | 51 | 3,146 | 0 | 0 | 2.34 s |
| N1303-TE112BFC.stp | 126 | 1,746 | 8,964 | Right | 11 | 3,458 | 0 | 0 | 2.32 s |
| N1303-TE112BFC.stp | 126 | 1,746 | 8,964 | Isometric | 267 | 4,146 | 0 | 10 | 2.41 s |
| N1316-NH14PS.stp | 1,038 | 14,230 | 72,924 | Front | 5,286 | 28,108 | 93 | 601 | 23.96 s |
| N1316-NH14PS.stp | 1,038 | 14,230 | 72,924 | Top | 313 | 30,519 | 0 | 6 | 17.27 s |
| N1316-NH14PS.stp | 1,038 | 14,230 | 72,924 | Right | 2,634 | 25,046 | 2 | 144 | 34.00 s |
| N1316-NH14PS.stp | 1,038 | 14,230 | 72,924 | Isometric | 6,720 | 31,787 | 84 | 643 | 28.91 s |
| N1329-N13PS.stp | 1,153 | 18,924 | 99,708 | Front | 629 | 36,324 | 2 | 29 | 39.19 s |
| N1329-N13PS.stp | 1,153 | 18,924 | 99,708 | Top | 172 | 39,035 | 0 | 0 | 33.20 s |
| N1329-N13PS.stp | 1,153 | 18,924 | 99,708 | Right | 4,466 | 32,317 | 4 | 236 | 52.90 s |
| N1329-N13PS.stp | 1,153 | 18,924 | 99,708 | Isometric | 2,469 | 47,514 | 10 | 174 | 36.02 s |

All four STEP files transferred successfully and exposed non-empty solid B-Rep topology. HLR returned non-empty visible and hidden edge compounds for every tested view.

## Per-source filter overhead spot check

For N1303-TE112BFC.stp (8,964 edges and 1,746 faces), calling the per-source overloads used by Drafton's adapter — six edge filters per source Edge and two outline filters per source Face — took 0.43 s in the reference binding, excluding curve sampling and serialization. This suggests that the per-source identity-preserving extraction loop itself is not the dominant cost at this model size.

## Remaining Phase 1 acceptance gates

1. Windows MSVC compile of the pinned OCCT 8.0.2 static build, including generated CXX header resolution.
2. Run the four STEP models through Drafton's own `occt-hlr::project` and `project_occt_views_with_source`.
3. Verify per-curve CAD-IR `TopologyId` provenance and source counts on multi-solid/assembly models.
4. Verify cleanup, EdgeWalker loop counts, common SVG scale, orthographic alignment, and SVG visual parity on those same models.
5. Keep Phase 2 (sections, hatch, centerlines, dimensions and feature association) blocked until these gates pass.
