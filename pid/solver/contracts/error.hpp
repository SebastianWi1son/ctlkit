#pragma once

namespace ctl::pid {


enum class Error {
    none,
    invalid_configuration,
    invalid_input,
    invalid_dt,
    numerical_failure,
    tracking_unreachable,
};


}
