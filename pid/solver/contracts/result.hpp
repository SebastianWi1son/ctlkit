#pragma once

#include "pid/solver/contracts/error.hpp"

#include <limits>

namespace ctl::pid {

struct Status {
    bool out_saturated_ = false;            // is_out_limited
    bool i_saturated_ = false;              // 被采纳的积分值真被限幅器削过（分离冻结不算）
    bool i_frozen_ = false;                 // 分离丢弃本拍误差积分候选；反算仍可修正下一拍积分。
    bool dt_rejected_ = false;              // Accepted tick used a substitute dt; rejected ticks retain previous Status.
    bool i_blocked_ = false;                // This tick's increment was rejected by conditional integration.
    bool tracking_ = false;                 // This accepted tick balanced I against an actual output.
};

struct Result {
    float value_ = std::numeric_limits<float>::quiet_NaN();
    Error error_ = Error::numerical_failure;
};

}
