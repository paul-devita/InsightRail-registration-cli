// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLine.hpp>

#include "CrownLineImpl.hpp"

namespace CrownLine {
namespace {
    /// Borrow the calibrated height buffer without copying it or taking ownership.
    [[nodiscard]] HeightMapView asHeightMap(const LaserData& scan) {
        if (constexpr auto max_samples = (std::numeric_limits<std::size_t>::max)() / sizeof(double);
            !scan.data || scan.width == 0 || scan.height == 0 ||
            scan.width > max_samples / scan.height)
            throw std::invalid_argument("Invalid laser buffer or dimensions");
        if (!std::isfinite(scan.dx_mm) || scan.dx_mm <= 0.0 ||
            !std::isfinite(scan.dy_mm) || scan.dy_mm <= 0.0)
            throw std::invalid_argument("Laser spacing must be finite and positive");


        return HeightMapView{
            .data = std::span<const double>{scan.data.get(), scan.width * scan.height},
            .width = scan.width,
            .height = scan.height,
            .dx_mm = scan.dx_mm,
            .dy_mm = scan.dy_mm
        };
    }
}

std::optional<FirstScanResult> detectFirstCrownLine(
    const LaserData &scan,
    const Settings& settings,
    const double manual_offset_mm
) {
    // pre-define optional value to avoid copying upon return
    std::optional<FirstScanResult> result = std::make_optional(FirstScanResult{});

    // convert laser data to height map view
    const HeightMapView map = asHeightMap(scan);

    if (!std::isfinite(manual_offset_mm))
        throw std::invalid_argument("Manual offset must be finite");

    // calculate the representative profile
    result->reference.signature_mm = detail::representativeProfile(map);
    {
        // detect the crown line for the first scan
        const auto [global, local, path_y_mm] = detail::detectCrown(map, result->reference.signature_mm, settings);

        // populate the frozen reference
        result->reference.accepted_y_mm = std::move(path_y_mm);
        result->reference.dx_mm = map.dx_mm;
        result->reference.dy_mm = map.dy_mm;

        // todo: for GUI version, prompt for manual y offset for crown line and apply it here

        // populate the local and global crowns
        result->global = global;
        result->local = local;
    }

    const std::optional<Profile> profile = detail::extractProfile(
        map,
        result->reference.accepted_y_mm,
        settings
    );
    if (!profile)
        return std::nullopt;

    // if it succeeds, move the profile into the result structure
    result->profile = Profile{
        .raw_elevation_mm = std::move(profile->raw_elevation_mm),
        .elevation_mm = std::move(profile->elevation_mm),
        .original_valid_fraction = profile->original_valid_fraction
    };

    return result;
}

std::optional<SubsequentScanResult> detectSubsequentCrownLine(
    const LaserData& scan,
    const FrozenReference& reference,
    const Settings& settings
) {
    // pre-define optional value to avoid copying upon return
    std::optional<SubsequentScanResult> result = std::make_optional(SubsequentScanResult{});

    // convert laser data to height map view
    const HeightMapView map = asHeightMap(scan);

    // align the scan according to the provided reference
    result->aligned = detail::alignReference(
        map,
        reference,
        settings
    );

    // extract the profile
    const std::optional<Profile> profile = detail::extractProfile(
        map,
        result->aligned.path_y_mm,
        settings
    );
    if (!profile)
        return std::nullopt;

    // if it succeeds, move the profile into the result structure
    result->profile = Profile{
        .raw_elevation_mm = std::move(profile->raw_elevation_mm),
        .elevation_mm = std::move(profile->elevation_mm),
        .original_valid_fraction = profile->original_valid_fraction
    };

    return result;
}
}
