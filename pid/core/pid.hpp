#pragma once

#include "pid/core/contracts/step.hpp"

namespace ctl::pid {

class Core {
public:
    // Requires checked configuration, finite history/input and normalized positive dt.
    // Returns a candidate without changing persistent controller state.
    [[nodiscard]] static Candidate calc(const Config &configuration,
                                        const History &previous,
                                        const StepInput &input);
    [[nodiscard]] static Candidate calc_with_diagnostics(const Config &configuration,
                                                        const History &previous,
                                                        const StepInput &input, Diagnostics &diagnostics);
};

}
