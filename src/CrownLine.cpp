// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLine.hpp>

#include <optional>

#include "CrownLineImpl.hpp"

using namespace CrownLine;

Detection CrownLine::detectCrown(
    const HeightMapView& map,
    const Settings& settings
) {
    // collapse each transverse profile into a single median height value
    const std::vector<double> representative_profile = detail::representativeProfile(map);

    // using the profile, calculate the global crown
    const GlobalCrown global = detail::locateGlobalCrown(representative_profile, map.dy_mm, settings);
    const double y_global = global.peak.y_mm;

    // for each transverse station of the rail, attempt to calculate a local crown
    std::vector<LocalCrown> local;
    local.reserve(map.data.size() / map.height);
    for (size_t x = 0; x < map.data.size(); x += map.height) {
        const std::span<const double> transverse_station{
            map.data.begin() + x,
            map.height
        };

        local.push_back(
          detail::locateLocalCrown(transverse_station, map.dy_mm, y_global, settings)
        );
    }

    // smooth crown trajectory or fallback to constant global crown
    const std::vector<double> path_y_mm = detail::smoothTrajectory(local, map.dx_mm, y_global, settings);

    // return the results
    return Detection{
        .global = global,
        .local = local,
        .path_y_mm = path_y_mm
    };
}

Profile CrownLine::extractProfile(
    const HeightMapView& map,
    const std::span<const double> path_y_mm,
    const Settings& settings,
    const std::span<const LocalCrown> fitted
) {
    const double W_b = settings.band_width_mm;

    std::vector<double> scratch;
    scratch.reserve(map.height);

    for (size_t i = 0; i < map.width; i++) {
        const double y_c = path_y_mm[i];




    }

    // I think that there are 2 modes, which means there needs to be a setting in settings.
    // default is median, which is what I will implement here, this populates the band_median_mm field
    // then, cleanProfile is used to populate the subsequent fields within the Profile structure, which is the returned by this function
}