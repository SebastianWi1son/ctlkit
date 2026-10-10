#pragma once

#include "pid/core/contracts/configuration.hpp"
#include "pid/core/contracts/history.hpp"

#include <limits>

namespace ctl::pid {


struct State {
    float error_ = 0.0f;
    float p_term_ = 0.0f;
    float d_term_ = 0.0f;
    float integral_ = 0.0f;
    float output_ = 0.0f;
    float ff_term_ = 0.0f;
};

// Per-call observations; unavailable stages remain NaN. No persistent history.
struct Diagnostics {
    float dt_used_ = std::numeric_limits<float>::quiet_NaN();
    float output_requested_ = std::numeric_limits<float>::quiet_NaN();
    float output_limited_ = std::numeric_limits<float>::quiet_NaN();
    float integral_feedback_ = std::numeric_limits<float>::quiet_NaN();
    float integral_next_ = std::numeric_limits<float>::quiet_NaN();
    bool ramp_limited_ = false;
    bool feedback_saturated_ = false;
};

// Algorithm flags; dt policy and sticky faults belong to the controller.
struct StepStatus {
    bool out_saturated_ = false;
    bool i_saturated_ = false;
    bool i_frozen_ = false;
    bool i_blocked_ = false;
    bool tracking_ = false;
};

struct StepInput {
    float command_ = 0.0f;
    float measure_ = 0.0f;
    float dt_ = 0.0f;
    float meas_dot_ = 0.0f;
    bool has_meas_dot_ = false;
    bool limit_pos_ = false;
    bool limit_neg_ = false;
    float feedforward_ = 0.0f;
    bool tracking_ = false;
    float tracking_output_ = 0.0f;
};

enum class CoreError {
    none,
    numerical_failure,
    tracking_unreachable,
};

struct Candidate {
    History history_;
    State observation_;
    StepStatus status_;
    CoreError error_ = CoreError::numerical_failure;
};


}
