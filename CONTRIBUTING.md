# Contributing to Drafton

**English** | [简体中文](CONTRIBUTING.zh-CN.md)

Thank you for helping improve Drafton, a Rust-based CAD engineering and manufacturing analysis project.

## Before contributing

- Review [README.md](README.md), [LICENSE](LICENSE), and the relevant subsystem.
- Open an issue before large architectural changes so the scope and interfaces can be discussed.
- Respect the existing architecture: CAD-IR for canonical CAD data, exact B-Rep for geometry-dependent engineering results, and explicit separation between deterministic DFM and AI predictions.
- Do not silently substitute display meshes for exact B-Rep, or report unvalidated model outputs as production-ready predictions.
- Do not upload proprietary CAD models or confidential manufacturing data without permission.

## Development environment

The primary target is Windows x64 with MSVC. See the README and the Windows CI workflow for the current Rust toolchain, sibling repository dependencies, and build commands. Some dependencies require authorized repository access.

## Pull requests

1. Keep changes focused on one subsystem or clearly defined issue.
2. Describe the problem, approach, affected modules, and compatibility considerations.
3. Document whether the change affects geometry identities, assembly transforms, recognition results, drawing projections, DFM rules, or AI outputs.
4. Include relevant verification evidence when available. If a build, test, or model regression was not run, say so explicitly.
5. Update both English and Chinese documentation when changing user-facing behavior.

## Reporting bugs

Include the operating system, application version or commit, CAD format, minimal reproduction steps, expected behavior, actual behavior, logs, and whether the input has exact B-Rep recovery. For geometry issues, include face/edge counts and diagnostic summaries where possible. Attach only redistributable test models.

## Engineering quality

Preserve stable topology mappings and traceability between input CAD, exact geometry, viewport selections, features, drawings, and manufacturing reports. Distinguish exact, approximate, unavailable, and experimental results.

## Licensing

Contributions are subject to the repository's [PolyForm Noncommercial License](LICENSE). Do not assume unrestricted commercial reuse of Drafton or its dependencies. For security-sensitive issues, follow [SECURITY.md](SECURITY.md).
