#pragma once
#include "rust/cxx.h"
#include <cstdint>
#include <vector>

namespace drafton_topology {
rust::Vec<double> extract_single_solid_topology(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_solid_edges(rust::Slice<const uint8_t> payload);
rust::Vec<uint8_t> classify_shell_edges(rust::Slice<const uint8_t> payload);
}
