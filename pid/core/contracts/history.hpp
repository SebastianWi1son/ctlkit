#pragma once

namespace ctl::pid {


struct History {
    float integral_ = 0.0f;
    float error_previous_ = 0.0f;
    float measure_previous_ = 0.0f;
    float output_derivative_ = 0.0f;
    float output_previous_ = 0.0f;
    bool integral_frozen_ = false; // Separation memory; tracking steps preserve it.
};


}
