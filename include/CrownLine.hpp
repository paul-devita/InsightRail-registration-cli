// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <CrownLineTypes.hpp>

#include <optional>
#include <span>

namespace CrownLine {
    /**
     * @brief Detect the global crown, accepted local vertices, and final transverse path.
     * @param map Calibrated AOI; x = i*dx and y = (j - (columns-1)/2.0)*dy in mm.
     * @param settings Detection, fitting and smoothing parameters.
     * @return Owned detection, or std::nullopt when the map has no finite height.
     *         A rejected local fit affects only its row. Local fits are retained when
     *         following is disabled so that fitted-apex extraction remains available.
     * @throws std::invalid_argument For malformed map geometry, buffer length or settings.
     */
    [[nodiscard]] Detection detectCrown(const HeightMapView& map,
                                                      const Settings& settings = {});

    /**
     * @brief Accept a detected or previously saved path on the first scan's grid.
     * @param first First scan in the common physical AOI; supplies the reference signature.
     * @param path Detected or saved path with its own physical x spacing and the same extent.
     * @param manual_offset_mm Additional signed transverse translation, applied once after
     *        x resampling. Pass zero for an already accepted path requiring no new translation.
     * @return Owned path and unshifted transverse signature. Use accepted_y_mm to extract
     *         the first profile as well as to establish the baseline for later scans.
     * @throws std::invalid_argument For a malformed grid/path, incompatible extent or
     *         nonfinite offset or translated coordinate.
     */
    [[nodiscard]] FrozenReference makeReference(const HeightMapView& first, const PathView& path,
                                                double manual_offset_mm = 0.0);

    /**
     * @brief Place an accepted reference path on the current scan.
     * @param current Scan sharing the reference's physical AOI, orientation and transverse grid.
     * @param reference Accepted reference. Longitudinal spacing may differ for the same extent.
     * @param settings Shift-search bound and minimum correlation.
     * @return Resampled path plus one signed shift, with the correlation decision retained.
     *         No local re-detection or transverse height-map resampling is performed.
     * @throws std::invalid_argument For malformed inputs, incompatible geometry or invalid settings.
     */
    [[nodiscard]] AlignedReference alignReference(const HeightMapView& current,
                                                  const FrozenReference& reference,
                                                  const Settings& settings = {});

    /**
     * @brief Measure and clean a longitudinal profile on the supplied path.
     * @param map Calibrated map from which to measure heights.
     * @param path_y_mm One finite transverse center per row on this exact grid.
     * @param settings Bandwidth, minimum original coverage and Hampel parameters.
     * @param fitted Optional row records from detectCrown on this exact map. Omit for
     *        band-median extraction (including frozen-reference comparisons). Supplying
     *        the records selects fitted-apex extraction with a band fallback per rejection.
     * @return Band medians, original coverage, and cleaned selected elevations if accepted std::nullopt otherwise.
     * @throws std::invalid_argument For malformed input, mismatched row counts, or invalid settings.
     */
    [[nodiscard]] std::optional<Profile> extractProfile(const HeightMapView &map, std::span<const double> path_y_mm,
                                                        const Settings &settings = {},
                                                        std::span<const LocalCrown> fitted = {});
}
