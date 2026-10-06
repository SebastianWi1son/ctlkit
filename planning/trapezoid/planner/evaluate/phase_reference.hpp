#pragma once

#include "../contracts/profile.hpp"

namespace ctl::planning::trapezoid::detail {

ReferenceState evaluate_phase_reference(const Phase &phase, float elapsed);

} // namespace ctl::planning::trapezoid::detail
