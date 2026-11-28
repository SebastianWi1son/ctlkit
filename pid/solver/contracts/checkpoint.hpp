#pragma once

#include "pid/core/contracts/history.hpp"
#include "pid/core/contracts/step.hpp"
#include "pid/solver/contracts/result.hpp"

namespace ctl::pid {

// Everything a PID call may change, without the configuration: for per-tick
// transaction rollback. Valid only for the PID that produced it; not validated.
struct Checkpoint {
    History history_;
    State state_;
    Status status_;
    bool input_fault_ = false;
};

}
