// tests/golden_test.cpp —— 黄金向量回归（期望值 100% 来自 oracle）
//
// 规矩（见 AGENTS.md §2 oracle 规则）：
//   · 期望值不得由被测对象算出 —— 本文件只读 tests/golden/*.csv（oracle 生成），
//     不含任何手写数值断言；
//   · 容差来自 CSV 头部记录的推导值：
//       tol = 8·(oracle float32 自身偏差) + 1e-6·scale
//     （推导过程见 oracle/gen_golden.py 文件头）；
//   · 判别力：故意改坏一行算法实现 → 本测试必须变红（见 oracle/README.md）。

#include <signal/deadzone/core/deadzone.hpp>
#include <signal/lpf/core/lpf.hpp>
#include <pid/solver/pid_solver.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <planning/trapezoid/core/math/math.hpp>
#include <planning/trapezoid/core/trapezoid.hpp>

#include <cmath>
#include <cerrno>
#include <set>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::string trim(const std::string &s) {
    const std::size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return std::string();
    const std::size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

struct Case {
    std::string name;
    std::string component;
    std::map<std::string, float> params;
    double tol;
    std::vector<std::vector<float> > rows;   // 输入字段 + 末列 = expected

    Case() : tol(0.0) {}
};

// 文件是测试输入；拒绝截断、缺字段和非有限数，不能把坏数据洗成默认值。
bool parse_number(const std::string &token, double &value) {
    char *end = nullptr;
    errno = 0;
    value = std::strtod(token.c_str(), &end);
    return !token.empty() && end != token.c_str() && *end == '\0'
            && errno != ERANGE && std::isfinite(value);
}

bool parse_float(const std::string &token, float &value) {
    double parsed;
    if (!parse_number(token, parsed)) return false;
    value = static_cast<float>(parsed);
    return std::isfinite(value) && (parsed == 0.0 || value != 0.0f);
}

bool parse_file(const std::string &path, Case &c) {
    std::ifstream in(path.c_str());
    if (!in) {
        std::printf("FAIL 无法打开黄金文件：%s\n", path.c_str());
        return false;
    }
    std::set<std::string> seen;
    std::string columns;
    std::string line;
    std::size_t line_no = 0;
    const auto invalid = [&](const char *reason) {
        std::printf("FAIL 黄金文件格式：%s:%zu: %s\n", path.c_str(), line_no, reason);
        return false;
    };
    while (std::getline(in, line)) {
        ++line_no;
        line = trim(line);
        if (line.empty()) continue;
        if (line[0] == '#') {
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) continue;
            const std::string key = trim(line.substr(1, colon - 1));
            const std::string val = trim(line.substr(colon + 1));
            if (key != "case" && key != "component" && key != "tol"
                    && key != "params" && key != "columns") continue;
            if (!c.rows.empty()) return invalid("数据之后不许重新定义元数据");
            if (!seen.insert(key).second) return invalid("重复元数据");
            if (key == "case") {
                if (val.empty()) return invalid("case 不能为空");
                c.name = val;
            } else if (key == "component") {
                c.component = val;
            } else if (key == "tol") {
                if (!parse_number(val, c.tol) || c.tol < 0.0)
                    return invalid("tol 必须是完整、有限、非负数");
            } else if (key == "columns") {
                columns = val;
            } else if (key == "params") {
                std::istringstream ss(val);
                std::string kv;
                while (ss >> kv) {
                    const std::size_t eq = kv.find('=');
                    float value;
                    if (eq == std::string::npos || eq == 0
                            || !parse_float(kv.substr(eq + 1), value))
                        return invalid("参数必须是 name=有限数值");
                    if (!c.params.insert(std::make_pair(kv.substr(0, eq), value)).second)
                        return invalid("重复参数");
                }
            }
            continue;
        }
        std::istringstream ss(line);
        std::vector<float> row;
        std::string token;
        while (ss >> token) {
            float value;
            if (!parse_float(token, value)) return invalid("数据行包含非法/非有限数值");
            row.push_back(value);
        }
        c.rows.push_back(row);
    }
    if (in.bad()) return invalid("读取失败");
    for (const char *key : {"case", "component", "tol", "params", "columns"}) {
        if (!seen.count(key)) return invalid("缺少必需元数据");
    }
    if (c.rows.empty()) return invalid("没有测试数据");

    std::string expected_columns;
    std::set<std::string> allowed;
    std::set<std::string> required;
    if (c.component == "pid" || c.component == "pid_flags" || c.component == "pid_ports"
            || c.component == "pid_conditional" || c.component == "pid_initialized"
            || c.component == "pid_feedforward" || c.component == "pid_tracking") {
        expected_columns = c.component == "pid" ? "cmd measure dt expected"
                : c.component == "pid_flags" ? "cmd measure dt expected out_sat i_sat"
                : c.component == "pid_ports" ? "cmd measure dt measure_dot expected"
                : "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg "
                  "expected error p_term integral d_term out_sat i_sat i_frozen dt_rejected i_blocked";
        allowed = {"kp", "ki", "kd", "out_enabled", "out_lower", "out_upper", "i_enabled", "i_lower", "i_upper", "thresh_i_sep",
                   "d_filter_Tf", "conditional_integration", "thresh_i_resume", "i_sep_hysteresis", "back_calculation_Tt"};
        if (c.component == "pid") {
            // Optional online retune: set_gains(retune_kp, retune_ki, retune_kd) before row retune_step.
            allowed.insert({"retune_step", "retune_kp", "retune_ki", "retune_kd"});
            const int retune = static_cast<int>(c.params.count("retune_step")) + static_cast<int>(c.params.count("retune_kp"))
                + static_cast<int>(c.params.count("retune_ki")) + static_cast<int>(c.params.count("retune_kd"));
            if (retune != 0 && retune != 4) return invalid("在线改增益参数不完整");
            if (retune == 4) {
                const float step = c.params.at("retune_step");
                if (step < 1.0f || std::floor(step) != step
                    || step >= static_cast<float>(c.rows.size())) return invalid("改增益的拍号非法");
            }
        }
        if (c.component == "pid_feedforward" || c.component == "pid_tracking") {
            expected_columns = "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg feedforward "
                               "expected error p_term integral d_term ff_term out_sat i_sat i_frozen dt_rejected i_blocked";
        }
        if (c.component == "pid_tracking") {
            expected_columns = "cmd measure dt measure_dot use_measure_dot limit_pos limit_neg feedforward tracking tracking_output "
                               "expected error p_term integral d_term ff_term out_sat i_sat i_frozen dt_rejected i_blocked tracking_active";
        }
        for (const char *prefix : {"out", "i"}) {
            const std::string base(prefix);
            const bool any = c.params.count(base + "_enabled") || c.params.count(base + "_lower")
                || c.params.count(base + "_upper");
            if (any) {
                if (!c.params.count(base + "_enabled") || !c.params.count(base + "_lower")
                    || !c.params.count(base + "_upper")) return invalid("限幅区间参数不完整");
                const float enabled = c.params.at(base + "_enabled");
                if (enabled != 0.0f && enabled != 1.0f) return invalid("限幅开关必须是 0 或 1");
                if (enabled != 0.0f && (c.params.at(base + "_lower") > 0.0f
                    || c.params.at(base + "_upper") < 0.0f)) return invalid("限幅区间必须包含零");
            }
        }
        bool has_seed = false;
        for (const auto &entry : c.params) {
            has_seed = has_seed || entry.first.compare(0, 8, "initial_") == 0;
        }
        if (c.component == "pid_initialized" || ((c.component == "pid_feedforward" || c.component == "pid_tracking") && has_seed)) {
            required = {"initial_error_prev", "initial_measure_prev", "initial_integral",
                        "initial_d_filter_output", "initial_output"};
            allowed.insert(required.begin(), required.end());
        }
    } else if (c.component == "lpf") {
        expected_columns = "raw dt expected";
        allowed = required = {"Tf"};
    } else if (c.component == "ramp") {
        expected_columns = "cmd dt expected";
        allowed = required = {"max_rate"};
    } else if (c.component == "smooth_planner") {
        expected_columns = "cmd dt expected";
        allowed = required = {"max_rate", "Tf"};
    } else if (c.component == "kinematic_math") {
        expected_columns = "operation first second third expected";
    } else if (c.component == "trapezoid_boundary") {
        expected_columns = "elapsed value rate accel t_accel t_cruise t_brake tol_value tol_rate tol_time";
        allowed = required = {"start", "target", "start_rate", "max_rate", "max_accel"};
    } else if (c.component == "trapezoid_core") {
        expected_columns = "elapsed value rate accel";
        allowed = required = {"start", "target", "start_rate", "max_rate", "max_accel",
                              "phase_accel", "t_accel", "t_cruise", "t_brake"};
    } else if (c.component == "deadzone") {
        expected_columns = "error expected";
        allowed = {"range", "soft"};
    } else {
        return invalid("未知 component");
    }
    if (columns != expected_columns) return invalid("columns 与组件契约不符");
    for (const auto &kv : c.params) {
        if (!allowed.count(kv.first)) return invalid("未知参数名");
        if ((kv.first == "conditional_integration" || kv.first == "i_sep_hysteresis")
            && kv.second != 0.0f && kv.second != 1.0f)
            return invalid("条件积分开关必须是 0 或 1");
    }
    for (const auto &key : required) {
        if (!c.params.count(key)) return invalid("缺少组件必需参数");
    }
    if ((c.component == "trapezoid_core" || c.component == "trapezoid_boundary")
        && (c.params.at("max_rate") <= 0.0f || c.params.at("max_accel") <= 0.0f
            || std::fabs(c.params.at("start_rate")) > c.params.at("max_rate")))
        return invalid("梯形核心输入非法");
    if (c.component == "trapezoid_core"
        && (c.params.at("t_accel") < 0.0f || c.params.at("t_cruise") < 0.0f || c.params.at("t_brake") < 0.0f))
        return invalid("梯形核心阶段时长非法");
    std::istringstream column_stream(columns);
    std::string column;
    std::size_t width = 0;
    while (column_stream >> column) ++width;
    for (const auto &row : c.rows) {
        if (row.size() != width) return invalid("数据列数与 columns 不符");
        if (c.component == "trapezoid_boundary"
            && (row[0] < 0.0f || row[4] < 0.0f || row[5] < 0.0f || row[6] < 0.0f
                || row[7] < 0.0f || row[8] < 0.0f || row[9] < 0.0f))
            return invalid("边界轨迹时间或误差预算不得为负");
        if (c.component == "trapezoid_core" && row[0] < 0.0f)
            return invalid("梯形核心 elapsed 不得为负");
        if (c.component == "kinematic_math") {
            const float op = row[0];
            if (op < 0.0f || op > 5.0f || std::floor(op) != op)
                return invalid("未知基础公式编号");
            if (((op == 2.0f || op == 5.0f) && row[3] == 0.0f)
                || (op == 4.0f && row[2] == 0.0f))
                return invalid("基础公式分母不得为零");
        }
        if (c.component == "pid_flags"
                && ((row[4] != 0.0f && row[4] != 1.0f) || (row[5] != 0.0f && row[5] != 1.0f)))
            return invalid("标志列必须是 0 或 1");
        if (c.component == "pid_conditional" || c.component == "pid_initialized") {
            for (std::size_t col : {4u, 5u, 6u, 12u, 13u, 14u, 15u, 16u}) {
                if (row[col] != 0.0f && row[col] != 1.0f)
                    return invalid("条件积分输入/状态标志必须是 0 或 1");
            }
        }
        if (c.component == "pid_feedforward") {
            for (std::size_t col : {4u, 5u, 6u, 14u, 15u, 16u, 17u, 18u}) {
                if (row[col] != 0.0f && row[col] != 1.0f)
                    return invalid("前馈输入/状态标志必须是 0 或 1");
            }
        }
        if (c.component == "pid_tracking") {
            for (std::size_t col : {4u, 5u, 6u, 8u, 16u, 17u, 18u, 19u, 20u, 21u}) {
                if (row[col] != 0.0f && row[col] != 1.0f) { return invalid("跟踪输入/状态标志必须是 0 或 1"); }
            }
        }
    }
    return true;
}

float param(const Case &c, const std::string &k, float dflt = 0.0f) {
    const std::map<std::string, float>::const_iterator it = c.params.find(k);
    return it == c.params.end() ? dflt : it->second;
}

ctl::pid::PID make_pid(const Case &c, bool normalized_separation) {
    ctl::pid::Config cfg;
    cfg.gains_.kp_ = param(c, "kp");
    cfg.gains_.ki_ = param(c, "ki");
    cfg.gains_.kd_ = param(c, "kd");
    cfg.limits_.out_range_ = {param(c, "out_enabled") != 0.0f,
                             param(c, "out_lower"), param(c, "out_upper")};
    cfg.limits_.i_range_ = {param(c, "i_enabled") != 0.0f,
                           param(c, "i_lower"), param(c, "i_upper")};
    if (normalized_separation) {
        if (param(c, "i_sep_hysteresis") != 0.0f) {
            cfg.integral_separation(param(c, "thresh_i_sep"), param(c, "thresh_i_resume"));
        } else {
            cfg.integral_separation(param(c, "thresh_i_sep"));
        }
    } else {
        cfg.tunings_.thresh_i_sep_ = param(c, "thresh_i_sep");
        cfg.tunings_.thresh_i_resume_ = param(c, "thresh_i_resume");
        cfg.tunings_.i_sep_hysteresis_ = param(c, "i_sep_hysteresis") != 0.0f;
    }
    cfg.tunings_.back_calculation_Tt_ = param(c, "back_calculation_Tt");
    cfg.tunings_.d_filter_Tf_ = param(c, "d_filter_Tf");
    cfg.tunings_.conditional_integration_ = param(c, "conditional_integration") != 0.0f;
    return ctl::pid::PID(cfg);
}

struct Outcome {
    int bad;
    double max_dev;

    Outcome() : bad(0), max_dev(0.0) {}
};

void check_row(float got, float expected, double tol, Outcome &o) {
    const double dev = std::fabs(static_cast<double>(got) - static_cast<double>(expected));
    if (dev > o.max_dev) o.max_dev = dev;
    if (!(dev <= tol)) {
        ++o.bad;
        if (o.bad <= 3) {
            std::printf("      · 超差行：got=%.9g expected=%.9g dev=%.3e > tol=%.3e\n",
                        static_cast<double>(got), static_cast<double>(expected), dev, tol);
        }
    }
}

bool run_case(const Case &c, Outcome &o, bool normalized_separation = false) {
    std::size_t i;
    if (c.component == "pid") {
        ctl::pid::PID inst = make_pid(c, normalized_separation);
        const bool retune = c.params.count("retune_step") != 0;
        for (i = 0; i < c.rows.size(); ++i) {
            if (c.rows[i].size() != 4) return false;
            if (retune && static_cast<float>(i) == param(c, "retune_step")) {
                inst.set_gains(ctl::pid::Gains{param(c, "retune_kp"), param(c, "retune_ki"), param(c, "retune_kd")});
            }
            check_row(inst.calc(c.rows[i][0], c.rows[i][1], c.rows[i][2]), c.rows[i][3], c.tol, o);
            check_row(inst.get_state().output_, c.rows[i][3], c.tol, o);
        }
    } else if (c.component == "pid_flags") {
        // 观测用例：末两列是本拍饱和标志（0/1），精确比对（不进容差）；粘滞的 input_fault 不在黄金向量里（见 smoke）
        ctl::pid::PID inst = make_pid(c, normalized_separation);
        for (i = 0; i < c.rows.size(); ++i) {
            const std::vector<float> &r = c.rows[i];
            if (r.size() != 6) return false;
            const float got = inst.calc(r[0], r[1], r[2]);
            check_row(got, r[3], c.tol, o);
            check_row(inst.get_state().output_, r[3], c.tol, o);
            const ctl::pid::Status st = inst.status();
            const float sat = st.out_saturated_ ? 1.0f : 0.0f;
            const float isat = st.i_saturated_ ? 1.0f : 0.0f;
            if (sat != r[4] || isat != r[5]) {
                ++o.bad;
                if (o.bad <= 3) {
                    std::printf("      · 标志不符：out_sat=%g/期望 %g，i_sat=%g/期望 %g\n",
                                static_cast<double>(sat), static_cast<double>(r[4]),
                                static_cast<double>(isat), static_cast<double>(r[5]));
                }
            }
        }
    } else if (c.component == "pid_ports") {
        // 端口用例：第 4 列是外部微分（喂给 PIDPorts.meas_dot_），末列是期望输出
        ctl::pid::PID inst = make_pid(c, normalized_separation);
        for (i = 0; i < c.rows.size(); ++i) {
            const std::vector<float> &r = c.rows[i];
            if (r.size() != 5) return false;
            ctl::pid::Ports ports;
            ports.meas_dot_ = &r[3];
            check_row(inst.calc(r[0], r[1], r[2], &ports), r[4], c.tol, o);
            check_row(inst.get_state().output_, r[4], c.tol, o);
        }
    } else if (c.component == "pid_conditional" || c.component == "pid_initialized"
               || c.component == "pid_feedforward" || c.component == "pid_tracking") {
        ctl::pid::PID inst = make_pid(c, normalized_separation);
        const bool tracking = c.component == "pid_tracking";
        const bool ff = c.component == "pid_feedforward" || tracking;
        if (c.component == "pid_initialized" || c.params.count("initial_output")) {
            ctl::pid::InitialState seed;
            seed.error_prev_ = param(c, "initial_error_prev");
            seed.measure_prev_ = param(c, "initial_measure_prev");
            seed.integral_ = param(c, "initial_integral");
            seed.d_filter_output_ = param(c, "initial_d_filter_output");
            seed.output_ = param(c, "initial_output");
            if (!inst.initialize(seed)) return false;
        }
        for (const std::vector<float> &r : c.rows) {
            if (r.size() != (tracking ? 22u : ff ? 19u : 17u)) { return false; }
            ctl::pid::Ports ports;
            ports.meas_dot_ = r[4] != 0.0f ? &r[3] : nullptr;
            ports.limit_pos_ = r[5] != 0.0f;
            ports.limit_neg_ = r[6] != 0.0f;
            if (ff) ports.feedforward_ = r[7];
            if (tracking) {
                ports.tracking_ = r[8] != 0.0f;
                ports.tracking_output_ = r[9];
            }
            const std::size_t first_value = tracking ? 10 : ff ? 8 : 7;
            check_row(inst.calc(r[0], r[1], r[2], &ports), r[first_value], c.tol, o);
            const ctl::pid::State &s = inst.get_state();
            const float values[] = {s.output_, s.error_, s.p_term_, s.integral_, s.d_term_};
            for (std::size_t col = 0; col < 5; ++col) {
                check_row(values[col], r[first_value + col], c.tol, o);
            }
            check_row(s.ff_term_, ff ? r[first_value + 5] : 0.0f, c.tol, o);
            const ctl::pid::Status st = inst.status();
            const bool flags[] = {st.out_saturated_, st.i_saturated_, st.i_frozen_,
                                  st.dt_rejected_, st.i_blocked_};
            for (std::size_t col = 0; col < 5; ++col) {
                check_row(flags[col] ? 1.0f : 0.0f, r[first_value + (ff ? 6 : 5) + col], 0.0, o);
            }
            if (tracking) { check_row(st.tracking_ ? 1.0f : 0.0f, r[21], 0.0, o); }
            if (inst.input_fault()) return false;
        }
    } else if (c.component == "lpf") {
        ctl::signal::lpf::LPF inst(param(c, "Tf"));
        for (i = 0; i < c.rows.size(); ++i) {
            if (c.rows[i].size() != 3) return false;
            check_row(inst.calc(c.rows[i][0], c.rows[i][1]), c.rows[i][2], c.tol, o);
        }
    } else if (c.component == "ramp") {
        ctl::signal::ramp::Ramp inst(param(c, "max_rate"));
        for (i = 0; i < c.rows.size(); ++i) {
            if (c.rows[i].size() != 3) return false;
            check_row(inst.calc(c.rows[i][0], c.rows[i][1]), c.rows[i][2], c.tol, o);
        }
    } else if (c.component == "smooth_planner") {
        ctl::planning::smooth_planner::SmoothPlanner inst(param(c, "max_rate"), param(c, "Tf"));
        for (i = 0; i < c.rows.size(); ++i) {
            if (c.rows[i].size() != 3) return false;
            check_row(inst.calc(c.rows[i][0], c.rows[i][1]), c.rows[i][2], c.tol, o);
        }
    } else if (c.component == "trapezoid_boundary") {
        namespace tp = ctl::planning::trapezoid;
        const tp::RateTrapezoidConstrains limits{param(c, "max_rate"), param(c, "max_accel")};
        const auto profile = tp::RateTrapezoidPlanner::plan_trajectory(
            param(c, "start"), param(c, "target"), limits, param(c, "start_rate"));
        for (const auto &r : c.rows) {
            const auto state = tp::RateTrapezoidPlanner::reference_at(profile, r[0]);
            check_row(state.value_, r[1], r[7], o);
            check_row(state.rate_, r[2], r[8], o);
            check_row(state.accel_, r[3], 0.0f, o);
            for (unsigned int j = 0; j < 3; ++j)
                check_row(profile.phase_[j].duration_, r[4+j], r[9], o);
            check_row(profile.duration_, r[4]+r[5]+r[6], r[9], o);
            if (r[0] == 0.0f) {
                check_row(state.value_, param(c, "start"), 0.0f, o);
                check_row(state.rate_, param(c, "start_rate"), 0.0f, o);
            }
        }
    } else if (c.component == "trapezoid_core") {
        namespace tp = ctl::planning::trapezoid;
        const tp::RateTrapezoidConstrains limits{param(c, "max_rate"), param(c, "max_accel")};
        const auto profile = tp::RateTrapezoidPlanner::plan_trajectory(param(c, "start"), param(c, "target"), limits, param(c, "start_rate"));
        const float times[] = {param(c, "t_accel"), param(c, "t_cruise"), param(c, "t_brake")};
        for (unsigned int j = 0; j < 3; ++j) check_row(profile.phase_[j].duration_, times[j], c.tol, o);
        check_row(profile.duration_, times[0] + times[1] + times[2], c.tol, o);
        for (const auto &r : c.rows) {
            const auto state = tp::RateTrapezoidPlanner::reference_at(profile, r[0]);
            check_row(state.value_, r[1], c.tol, o);
            check_row(state.rate_, r[2], c.tol, o);
            check_row(state.accel_, r[3], c.tol, o);
            if (param(c, "start_rate") == 0.0f) {
                const auto default_profile = tp::RateTrapezoidPlanner::plan_trajectory(param(c, "start"), param(c, "target"), limits);
                const auto default_state = tp::RateTrapezoidPlanner::reference_at(default_profile, r[0]);
                check_row(default_state.value_, r[1], c.tol, o);
                check_row(default_state.rate_, r[2], c.tol, o);
                check_row(default_state.accel_, r[3], c.tol, o);
            }
        }
    } else if (c.component == "kinematic_math") {
        namespace math = ctl::planning::trapezoid::math;
        for (const auto &r : c.rows) {
            float got = 0.0f;
            switch (static_cast<int>(r[0])) {
            case 0: got = math::span(r[1], r[2]); break;
            case 1: got = math::span(r[1], r[2], r[3]); break;
            case 2: got = math::span(math::RateChange{r[1], r[2]}, r[3]); break;
            case 3: got = math::rate_at(r[1], r[2], r[3]); break;
            case 4: got = math::duration(r[1], r[2]); break;
            case 5: got = math::duration(math::RateChange{r[1], r[2]}, r[3]); break;
            default: return false;
            }
            check_row(got, r[4], c.tol, o);
        }
    } else if (c.component == "deadzone") {
        ctl::signal::deadzone::Deadzone inst(param(c, "range"), param(c, "soft", 1.0f) != 0.0f);
        for (i = 0; i < c.rows.size(); ++i) {
            if (c.rows[i].size() != 2) return false;
            check_row(inst.calc(c.rows[i][0]), c.rows[i][1], c.tol, o);
        }
    } else {
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char **argv) {
    if (argc < 2) {
        std::printf("FAIL 没有传入黄金向量（应由 CMake 收集 tests/golden/*.csv 作为参数）\n");
        return 2;
    }

    int total_bad = 0;
    std::printf("%-28s %-15s %5s %12s %12s\n", "case", "component", "rows", "max_dev", "tol");
    std::printf("%-28s %-15s %5s %12s %12s\n", "----", "---------", "----", "-------", "---");

    for (int k = 1; k < argc; ++k) {
        Case c;
        Outcome o;
        if (!parse_file(argv[k], c)) return 2;
        if (!run_case(c, o)) {
            std::printf("FAIL 用例无法执行（component 未知或列数不符）：%s\n", argv[k]);
            return 2;
        }
        // Both configuration paths use external CSV expectations; neither
        // derives numerical truth or subsequent inputs from the other PID.
        if (c.component.rfind("pid", 0) == 0 && !run_case(c, o, true)) {
            std::printf("FAIL 组合分离配置无法执行：%s\n", argv[k]);
            return 2;
        }
        const bool ok = (o.bad == 0);
        if (!ok) total_bad += o.bad;
        std::printf("%-28s %-15s %5d %12.3e %12.3e %s\n", c.name.c_str(), c.component.c_str(),
                    static_cast<int>(c.rows.size()), o.max_dev, c.tol, ok ? "OK" : "FAIL");
    }

    std::printf("\n");
    if (total_bad) {
        std::printf("❌ 黄金向量回归失败：%d 行超差\n", total_bad);
        return 1;
    }
    std::printf("✅ 黄金向量回归全部通过（期望值来源 oracle/refctl.py；容差见各 CSV 头部）\n");
    return 0;
}
