// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <CrownLineTypes.hpp>

#include <optional>
#include <memory>

namespace CrownLine {

    /**
     * @brief Detect the first crown line, freeze it and measure the reference TOR profile.
     * @param map Calibrated first scan, aligned to the rail and cropped to the common AOI.
     * @param settings Detection, smoothing, band extraction and cleanup parameters.
     * @param manual_offset_mm Signed displacement added once to the detected y positions.
     * @pre scan.data owns at least scan.width * scan.height contiguous doubles.
     * @return The fit diagnostics, accepted path, original signature and measured profile.
     *         Returns std::nullopt if detection fails or the profile fails coverage checks.
     * @throws std::invalid_argument For invalid scan geometry, offset or algorithm settings.
     * @note Uses the band median for frozen-reference measurements, even if
     *       alternate_crown_extraction is enabled. The caller's settings are unchanged.
     */
    [[nodiscard]] std::optional<FirstScanResult> detectFirstCrownLine(
        const HeightMapView& map,
        const Settings& settings = {},
        double manual_offset_mm = 0.0
    );

    /**
     * @brief Align the first scan's accepted crown line and measure the current TOR profile.
     * @param map Calibrated scan in the same physical AOI and orientation as the first.
     * @param reference Original reference returned by detectFirstScan. Reuse it for every scan.
     * @param settings Registration, band extraction and cleanup parameters.
     * @pre scan.data owns at least scan.width * scan.height contiguous doubles.
     * @return Aligned path, shift diagnostics and measured profile, or std::nullopt if
     *         the profile fails coverage checks. Weak or undefined correlation applies
     *         zero shift and still permits extraction on the reference path.
     * @throws std::invalid_argument For invalid geometry, incompatible grids or invalid settings.
     * @note Both scans must share the transverse grid and physical x extent. A different
     *       x spacing is allowed. Only the path moves. Measurements use the band median.
     */
    [[nodiscard]] std::optional<SubsequentScanResult> detectSubsequentCrownLine(
        const HeightMapView& map,
        const FrozenReference& reference,
        const Settings& settings = {}
    );
}
