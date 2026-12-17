#pragma once
#include "rust/cxx.h"
#include <cstdint>
#include <vector>

namespace drafton_hlr {
rust::Vec<double> extract_single_solid_topology(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_solid_edges(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_shell_edges(rust::Slice<const uint8_t> payload);
rust::Vec<double> recognize_cylindrical_segments(rust::Slice<const uint8_t> payload);
rust::Vec<double> recognize_partial_bore_walls(rust::Slice<const uint8_t> payload);
rust::Vec<double> recognize_external_frusta(rust::Slice<const uint8_t> payload);
rust::Vec<double> recognize_round_recesses(rust::Slice<const uint8_t> payload);
rust::Vec<double> project_brep(
    rust::Slice<const uint8_t> solids_brep,
    rust::Slice<const uint8_t> shells_brep,
    double dx, double dy, double dz,
    double ux, double uy, double uz,
    double chord_tolerance,
    double angular_tolerance);
}
