#pragma once

#include "pid/core/contracts/step.hpp"
#include "pid/core/kernel.hpp"
#include "pid/solver/contracts/checkpoint.hpp"
#include "pid/solver/contracts/input.hpp"
#include "pid/solver/contracts/period.hpp"
#include "pid/solver/contracts/result.hpp"
#include "pid/solver/contracts/snapshot.hpp"

namespace ctl::pid {

class PID {
public:
    explicit PID(const Config &configuration);
    explicit PID(const Config &configuration, const PeriodPolicy &period_policy);

    [[nodiscard]] Result solve(float command, float measure, float dt,
                              const Ports *ports = nullptr);
    [[nodiscard]] Result solve_with_diagnostics(float command, float measure, float dt,
                                               Diagnostics &diagnostics, const Ports *ports = nullptr);
    [[nodiscard]] float calc(float command, float measure, float dt,
                            const Ports *ports = nullptr);

    void reset();
    void set_integral(float value);
    void set_gains(const Gains &gains);
    [[nodiscard]] bool initialize(const InitialState &initial);
    [[nodiscard]] Snapshot snapshot() const;
    [[nodiscard]] bool restore(const Snapshot &snapshot);
    // State-only checkpoint for rolling back this instance; the configuration is neither saved nor restored.
    [[nodiscard]] Checkpoint checkpoint() const noexcept { return {history_, state_, status_, input_fault_}; }
    void rollback(const Checkpoint &checkpoint) noexcept {
        history_ = checkpoint.history_;
        state_ = checkpoint.state_;
        status_ = checkpoint.status_;
        input_fault_ = checkpoint.input_fault_;
    }

    const State &get_state() const { return state_; }
    Status status() const { return status_; }
    bool input_fault() const { return input_fault_; }
    // Validated when the configuration is set (construction, set_gains, restore), not per call.
    [[nodiscard]] Error configuration_error() const { return configuration_error_; }

private:
    Result solve_tick(float command, float measure, float dt, const Ports *ports,
                      Diagnostics *diagnostics);
    Result reject_tick(Error error);

    Config configuration_;
    PeriodPolicy period_policy_;
    Error configuration_error_ = Error::none;
    // dt-dependent factors for configuration_; cleared whenever the configuration changes.
    detail::Coefficients coefficients_;
    History history_;
    State state_;
    Status status_;
    bool input_fault_ = false;
};

}
