#pragma once
#include "rust/cxx.h"
#include <cstdint>
#include <vector>

namespace drafton_topology {
struct StepXdeAssembly;
rust::Vec<double> extract_single_solid_topology(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_solid_edges(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_shell_edges(rust::Slice<const uint8_t> payload);
rust::Vec<double> extract_gaag_graph(rust::Slice<const uint8_t> payload);
rust::Vec<double> extract_process_graph(rust::Slice<const uint8_t> payload);
StepXdeAssembly read_step_xde(rust::Str path);
}
