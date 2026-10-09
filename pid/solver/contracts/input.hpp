#pragma once

namespace ctl::pid {

// External call ports; Core receives a value snapshot instead of these pointers.
struct Ports {
    const float *meas_dot_ = nullptr;   // external derivative source injection（外部微分：观测器提供，量纲/符号 = d(measure)/dt）
    bool limit_pos_ = false;           // Increasing output is limited downstream.
    bool limit_neg_ = false;           // Decreasing output is limited downstream.

    float feedforward_ = 0.0f;
    bool tracking_ = false; // Balance I against the actual output on this tick.
    float tracking_output_ = 0.0f;
};

// Lifecycle input for PID::initialize; not a complete runtime checkpoint.
struct InitialState {
    float error_prev_ = 0.0f;
    float measure_prev_ = 0.0f;
    float integral_ = 0.0f;
    float d_filter_output_ = 0.0f;
    float output_ = 0.0f;
};

}
