// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLine.hpp>
#include <CrownLineImpl.hpp>

namespace CrownLine {

std::optional<FirstScanResult> detectFirstCrownLine(
    const HeightMapView& map,
    const Settings& settings,
    const double manual_offset_mm
) {
    // pre-define optional value to avoid copying upon return
    std::optional<FirstScanResult> result = std::make_optional(FirstScanResult{});

    if (!std::isfinite(manual_offset_mm))
        throw std::invalid_argument("manual offset must be finite");

    // calculate the representative profile
    result->reference.signature_mm = detail::representativeProfile(map);
    {
        // detect the crown line for the first scan
        auto [global, local, path_y_mm] = detail::detectCrown(map, result->reference.signature_mm, settings);

        // populate the frozen reference
        result->reference.accepted_y_mm = std::move(path_y_mm);
        result->reference.dx_mm = map.dx_mm;
        result->reference.dy_mm = map.dy_mm;

        // todo: for GUI version, prompt for manual y offset for crown line and apply it here

        // populate the local and global crowns
        result->global = global;
        result->local = local;
    }

    std::optional<Profile> profile = detail::extractProfile(
        map,
        result->reference.accepted_y_mm,
        settings
    );
    if (!profile)
        return std::nullopt;

    // if it succeeds, move the profile into the result structure
    result->profile = std::move(*profile);

    return result;
}

std::optional<SubsequentScanResult> detectSubsequentCrownLine(
    const HeightMapView& map,
    const FrozenReference& reference,
    const Settings& settings
) {
    // pre-define optional value to avoid copying upon return
    std::optional<SubsequentScanResult> result = std::make_optional(SubsequentScanResult{});

    // align the scan according to the provided reference
    result->aligned = detail::alignReference(
        map,
        reference,
        settings
    );

    // extract the profile
    std::optional<Profile> profile = detail::extractProfile(
        map,
        result->aligned.path_y_mm,
        settings
    );
    if (!profile)
        return std::nullopt;

    // if it succeeds, move the profile into the result structure
    result->profile = std::move(*profile);

    return result;
}
}
