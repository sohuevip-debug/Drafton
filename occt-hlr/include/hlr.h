#pragma once
#include "rust/cxx.h"
#include <cstdint>
#include <vector>

namespace drafton_hlr {
rust::Vec<double> project_brep(
    rust::Slice<const uint8_t> brep,
    double dx, double dy, double dz,
    double ux, double uy, double uz,
    double chord_tolerance,
    double angular_tolerance);
}
