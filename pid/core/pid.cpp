#include "pid/core/pid.hpp"
#include "pid/core/kernel_impl.hpp"

namespace ctl::pid {

namespace detail {
template Coefficients prepare<FullFeatures>(const Config &configuration, float dt);
template CoreError step<FullFeatures>(const Config &configuration, const Coefficients &coefficients,
                                      const History &previous, const StepInput &input,
                                      History &history_next, State &observation, StepStatus &status,
                                      Diagnostics *diagnostics);
}

Candidate Core::calc(const Config &configuration, const History &previous, const StepInput &input) {
    // No persistent state: the dt-dependent factors are computed for this call only.
    const auto coefficients = detail::prepare<detail::FullFeatures>(configuration, input.dt_);
    Candidate candidate;
    candidate.error_ = detail::step<detail::FullFeatures>(configuration, coefficients, previous, input,
                                                          candidate.history_, candidate.observation_,
                                                          candidate.status_, nullptr);
    return candidate;
}

Candidate Core::calc_with_diagnostics(const Config &configuration, const History &previous,
                                      const StepInput &input, Diagnostics &diagnostics) {
    diagnostics = {};
    const auto coefficients = detail::prepare<detail::FullFeatures>(configuration, input.dt_);
    Candidate candidate;
    candidate.error_ = detail::step<detail::FullFeatures>(configuration, coefficients, previous, input,
                                                          candidate.history_, candidate.observation_,
                                                          candidate.status_, &diagnostics);
    // A failed step may have written some fields; deliver the empty value instead.
    if (candidate.error_ != CoreError::none) { diagnostics = {}; }
    return candidate;
}

}
