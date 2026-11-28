#pragma once

#include "pid/core/contracts/step.hpp"

namespace ctl::pid::detail {

// Internal, not part of the public contract: the single PID step behind Core::calc,
// Core::calc_with_diagnostics and PID. Same preconditions as Core::calc.
//
// On success writes history_next, observation and the status flags in place and returns
// CoreError::none, so a caller can pass its own persistent members instead of copying a
// Candidate. history_next and observation are written only after every check has passed,
// and every read of previous happens before that, so history_next may be the same object
// as previous. On failure neither is written; status and diagnostics may hold partial
// values, and callers that deliver diagnostics must clear them.
[[nodiscard]] CoreError step(const Config &configuration, const History &previous,
                             const StepInput &input, History &history_next, State &observation,
                             StepStatus &status, Diagnostics *diagnostics);

}
