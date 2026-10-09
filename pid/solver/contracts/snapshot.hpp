#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/solver/contracts/period.hpp"
#include "pid/solver/contracts/result.hpp"

#include <cstdint>

namespace ctl::pid {

// In-memory checkpoint; not a binary wire or persistent storage format.
struct Snapshot {
    static constexpr std::uint32_t version_supported = 1;
    std::uint32_t version_ = version_supported;
    Config configuration_;
    PeriodPolicy period_policy_;
    History history_;
    State state_;
    Status status_;
    bool input_fault_ = false;
};

}
