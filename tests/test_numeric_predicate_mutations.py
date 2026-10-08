"""Independent value classes exercise the library's standard finite guard."""
from check_mutation_support import verify_suite

SOURCE = 'signal/shared/input_checks.hpp'
MUTATIONS = [
    ('infinity accepted', SOURCE, 'std::isfinite(value_config)', '!std::isnan(value_config)'),
    ('sign policy injected', SOURCE, 'std::isfinite(value_config)',
     'std::isfinite(value_config) && value_config > 0.0f'),
    ('zero policy injected', SOURCE, 'std::isfinite(value_config)',
     'std::isfinite(value_config) && value_config != 0.0f'),
    ('subnormal rejected', SOURCE, 'std::isfinite(value_config)',
     'std::isfinite(value_config) && std::fabs(value_config) >= 0x1p-126f'),
    ('nonfinite union', SOURCE, 'std::isfinite(value_config)',
     'std::isfinite(value_config) || std::isinf(value_config)'),
]

if __name__ == '__main__':
    verify_suite('numeric_predicate', [SOURCE], ['tests/numeric_predicates_test.cpp'],
                 ['common/numeric_predicates.hpp', SOURCE], MUTATIONS,
                 ['common/numeric_predicates.hpp'],
                 'ctlkit predicates require finite-value checks')
