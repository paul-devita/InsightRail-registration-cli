// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <cstddef>

namespace MethodB6 {

    struct HuberSettings {
        size_t irls_iterations;
        double huber_threshold;
        double a_convergence_threshold;
        double s_convergence_threshold;
    };

    struct ModelASettings {
        double thermal_mode_tolerance;
        double minimum_slope;
        HuberSettings huber_settings;
    };

    struct ModelBSettings {
        double reference_gradient;
        double minimum_normalized_determinant;
        double minimum_slope;
        HuberSettings huber_settings;
    };

    namespace detail {
        struct HuberResult {
            double a;
            double s;
        };
    }
}


