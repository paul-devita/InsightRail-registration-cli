// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <span>
#include <vector>

#include <MethodB6Types.hpp>

namespace MethodB6 {

    /*
     * Requirements:
     *      - all temperature samples must be finite
     *      - all height values must be finite
     *      - prioritize readability
     *
     * Settings to implement
     *      - thermal_mode_tolerance => tolerance when testing validity of thermal mode before normalization
     *      - huber settings (iterations, normalization_scale, tuning_constant
     *
     * Questions to ask
     *      - Do you consider failure to converge in a huber regression an unrecoverable failure?
     *      - How do you want the report formatted? Is a text file fine?
     *
     *      - How many profiles do we use for the method? Many profiles => reverse loop, few profiles, unraveled design, potential 15% improvement on average
     *          - run experiment to determine cutoffs for either method, might be cool to do
     *          - 3000 points, potential downsampling that cuts down points
     *          - 100-150 profiles, even up to 300-500 for tests
     *          - for final product
     */
    double temperatureOnlyThermalMode(
        const std::vector<std::span<const double>>& profiles,
        std::span<const double> tor_temps,
        std::span<const double> web_temps,
        const ModelASettings& settings,
        bool generate_report = false
    );

    double thermalGradientDecomposition(
        const std::vector<std::span<const double>>& profiles,
        std::span<const double> tor_temps,
        std::span<const double> web_temps,
        const ModelBSettings& settings,
        bool generate_report = false
    );
}
