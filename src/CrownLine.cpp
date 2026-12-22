// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLine.hpp>

#include <optional>

#include "CrownLineImpl.hpp"
#include "IRRegistration.h"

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

FrozenReference CrownLine::makeReference(
    const HeightMapView &first,
    const PathView& path,
    const double manual_offset_mm
) {
    FrozenReference result{};

    // resample the reference profile
    result.accepted_y_mm = detail::resamplePath(
        path,
        first.width,
        first.dx_mm
    );

    // add manual offset to every position
    for (double& y : result.accepted_y_mm)
        y += manual_offset_mm;

    result.signature_mm = detail::representativeProfile(first);

    result.dx_mm = first.dx_mm;
    result.dy_mm = first.dy_mm;

    return result;
}

AlignedReference CrownLine::alignReference(
    const HeightMapView &current,
    const FrozenReference &reference,
    const Settings &settings
) {
    AlignedReference result{};

    // calculate the representative profile of the current TIFF
    std::vector<double> current_signature_mm = detail::representativeProfile(current);

    // estimate the shift
    result.shift = detail::estimateShift(
        reference.signature_mm,
        current_signature_mm,
        current.dy_mm,
        settings
    );

    // resample the current image
    result.path_y_mm = detail::resamplePath(
        PathView{ .y_mm = reference.accepted_y_mm, .dx_mm = reference.dx_mm },
        current.width,
        current.dx_mm
    );

    // if the shift is not 0.0, apply it to every point
    if (result.shift.applied_mm > std::numeric_limits<double>::epsilon())
        for (double& y : result.path_y_mm)
            y+= result.shift.applied_mm;

    return result;
}

// todo: implement optimization https://chatgpt.com/s/t_6b25a24516cc8191a0cab1fb50bdebc8
std::optional<Profile> CrownLine::extractProfile(
    const HeightMapView &map,
    const std::span<const double> path_y_mm,
    const Settings &settings,
    const std::span<const LocalCrown> fitted
) {
    // validate the supplied crown trajectory
    if (path_y_mm.size() != map.width)
        throw std::invalid_argument(
            "Crown trajectory length must match longitudinal sample count"
        );

    // fitted extraction requires a local crown record for every longitudinal position.
    if (settings.alternate_crown_extraction &&
        fitted.size() != map.width)
        throw std::invalid_argument(
            "Fitted crown extraction requires local crown data "
            "for every longitudinal position"
        );

    // center index to be utilized for conversion from index to mm
    const double center_index = static_cast<double>(map.height - 1) / 2.0;

    // half width window utilized to accept points
    const double W_b_d2 = settings.band_width_mm / 2.0;

    // result structure
    Profile result{};
    result.raw_elevation_mm.reserve(map.width);

    // reused scratch memory for median calculation
    std::vector<double> scratch;
    scratch.reserve(map.height);

    // amount of valid samples post band calculation
    size_t new_valid_count = 0;

    for (size_t i = 0; i < map.width; i++) {
        const double y_c_mm = path_y_mm[i];

        // (7.1) extract points within W_b of the path_y_mm at that index
        for (size_t j = 0; j < map.height; j++) {
            const double y_mm = (static_cast<double>(j) - center_index) * map.dy_mm;
            if (const double diff = std::abs(y_mm - y_c_mm); diff <= W_b_d2) {
                const size_t index = j * map.width + i;
                if (const double z = map.data[index]; std::isfinite(z))
                    scratch.push_back(z);
            }
        }

        // (7.3) Alternate Extraction: fitted crown
        if (settings.alternate_crown_extraction && // if the alternate crown extraction is enabled
            fitted[i].peak.has_value()) // ensure that the fit is valid, if not fall back on median method
        {
            result.raw_elevation_mm.push_back(fitted[i].peak->z_mm);
            new_valid_count++; // increment valid counts, since we added a valid value
            scratch.clear();
            continue;
        }

        // (7.2) Default extraction: crown-band median
        // if there are no samples, do not take median instead insert NaN
        if (scratch.empty())
            result.raw_elevation_mm.push_back(std::numeric_limits<double>::quiet_NaN());
        else {
            // if there are sufficient samples, take the median and add it
            const double median = detail::medianOfVector(scratch);
            result.raw_elevation_mm.push_back(median);
            new_valid_count++; // increment valid counts, since we added a valid value
        }
        // clear the scratch vector
        scratch.clear();
    }

    // ensure that there are at least 2 valid samples, rejecting the scan otherwise
    if (new_valid_count < 2)
        return std::nullopt;

    const double new_valid_ratio = static_cast<double>(new_valid_count) / static_cast<double>(map.width);

    // ensure that the ratio of new valid samples to originally valid samples is within the threshold
    if (new_valid_ratio < settings.min_valid_fraction)
        return std::nullopt;

    result.original_valid_fraction = new_valid_ratio;

    // once valid, perform cleanup on the raw extracted profile
    result.elevation_mm =  detail::cleanProfile(result, map.dx_mm, settings);

    // return the resulting profile
    return result;
}