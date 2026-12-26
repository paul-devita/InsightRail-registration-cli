// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <CrownLineTypes.hpp>

#include <vector>
#include <optional>
#include <span>

#include <eigen3/Eigen/Core>

namespace CrownLine::detail {
    /**
     * @brief Takes the median of the vector in O(N) average time using std::nth_element.
     *
     * Will rearrange the elements of the vector provided, so elements will not be in the same
     * order they were at the start of the function.
     *
     * @param v vector of double precision floating point values to take the median of.
     * @return The median of the vector.
     */
    double medianOfVector(std::vector<double>& v) noexcept;

    /**
     * @brief Interpolates values between valid points within the input vector. Leading invalid values within
     *        the vector are replaced by the first valid value, and trailing invalid values are replaced by the
     *        last valid value.
     *
     * @param[in,out] v input vector containing at least 2 valid, finite points. Contains interpolated
     *                    values after the function completes.
     */
    void interpolateMissingValues(std::vector<double>& v) noexcept;

    /**
     * @brief Collapse the map along the rail by taking a finite-only median along the y-axis.
     * @param map Valid calibrated map.
     * @return One height per y-coordinate; NaN if that whole column is missing.
     */
    [[nodiscard]] std::vector<double> representativeProfile(const HeightMapView& map);

    /**
     * @brief Refine the highest representative sample to a global subpixel crown.
     * @param representative_mm Column-median heights, with missing columns marked nonfinite.
     * @param dy_mm Positive centered-grid spacing in mm.
     * @param settings Global half-width and fitting parameters.
     * @return No crown for an all-missing signature; otherwise a valid in-AOI vertex
     *         or the discrete peak. Global R-squared is diagnostic only.
     */
    [[nodiscard]] GlobalCrown locateGlobalCrown(std::span<const double> representative_mm,
                                                              double dy_mm, const Settings& settings);

    /**
     * @brief Fit z = a*y*y + b*y + c by ordinary least squares followed by Huber IRLS.
     * @param samples Finite transverse samples selected by the caller, in mm.
     * @param settings Huber threshold, iteration cap and relative coefficient tolerance.
     * @return Last finite full-rank fit with unweighted quality metrics; std::nullopt if
     *         there are fewer than three distinct positions or a required solve fails.
     *         At the iteration cap, use the last successful update.
     */
    [[nodiscard]] QuadraticFit fitQuadratic(std::span<const PointYZ> samples,
                                            const Settings& settings);

    /**
     * @brief Fit one transverse row and apply all local acceptance gates in section 5.3.
     * @param transverse_station_mm Contiguous transverse station (hold x constant, vary y) in calibrated mm.
     * @param dy_mm Positive centered-grid spacing in mm.
     * @param global_y_mm Same global fitting center for every row.
     * @param settings Local half-width, sample-count, curvature/quality, deviation rules
     *        and the near-flat curvature cutoff.
     * @return Finite sample count, fit if solved, and vertex only when accepted.
     */
    [[nodiscard]] LocalCrown locateLocalCrown(std::span<const double> transverse_station_mm, double dy_mm,
                                             double global_y_mm, const Settings& settings);

    /**
     * @brief Convert accepted local positions to a continuous, bounded path.
     * @param local Raw transverse results in longitudinal order.
     * @param dx_mm Positive row spacing in mm.
     * @param global_y_mm Global fallback and center of the lateral bounds.
     * @param settings Following flag, smoothing length and maximum local deviation.
     * @return One finite position per row after median filtering, gap filling and clipping;
     *         constant global_y_mm if following is off or fewer than two rows were accepted.
     */
    [[nodiscard]] std::vector<double> smoothTrajectory(std::span<const LocalCrown> local, double dx_mm,
                                                      double global_y_mm, const Settings& settings);

    /**
     * @brief Evaluate a stored trajectory on target longitudinal stations by linear interpolation.
     * @param path Finite positions on the source x grid beginning at x = 0.
     * @param target_width Number of target stations beginning at the same x origin.
     * @param target_dx_mm Positive target longitudinal spacing.
     * @return A position for each target station, including the original endpoints.
     * @throws std::invalid_argument For malformed paths or incompatible physical extents.
     */
    [[nodiscard]] std::vector<double> resamplePath(const PathView& path, std::size_t target_width, double target_dx_mm);

    /**
     * @brief Estimate the single transverse correction from overlapping signature correlations.
     * @param reference_mm Raw reference column medians.
     * @param current_mm Raw current column medians on the same transverse grid.
     * @param dy_mm Positive transverse spacing in mm.
     * @param settings Nominal search range and minimum acceptable Pearson correlation.
     * @return Signed correction and best integer-lag score; undefined or weak correlation
     *         yields zero correction. A boundary maximum retains its integer lag.
     */
    [[nodiscard]] RigidShift estimateShift(std::span<const double> reference_mm,
                                           std::span<const double> current_mm, double dy_mm,
                                           const Settings& settings);

    /**
     * @brief Check original coverage, fill longitudinal gaps, then replace isolated spikes.
     * @param profile cleans raw_elevation_mm into new vector. Interpolates missing values then passes
     *                them through a isolated-spike Hampel filter, replacing outlier terms with the local
     *                median.
     * @param dx_mm Positive longitudinal spacing used for the Hampel window.
     * @param settings Minimum coverage, Hampel window length and robust threshold.
     *
     * @return Cleaned elevation vector.
     */
    [[nodiscard]] std::vector<double> cleanProfile(const Profile& profile, double dx_mm, const Settings& settings);

    /**
     * @brief Detect the global crown, accepted local vertices, and final transverse path.
     * @param map Calibrated AOI; x = i*dx and y = (j - (columns-1)/2.0)*dy in mm.
     * @param representative_mm representative transverse profile in mm.
     * @param settings Detection, fitting and smoothing parameters.
     * @return Owned detection, or std::nullopt when the map has no finite height.
     *         A rejected local fit affects only its row. Local fits are retained when
     *         following is disabled so that fitted-apex extraction remains available.
     * @throws std::invalid_argument For malformed map geometry, buffer length or settings.
     */
    [[nodiscard]] Detection detectCrown(const HeightMapView& map,
                                        std::span<const double> representative_mm,
                                        const Settings& settings);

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

    /**
     * @brief Perform Sections 3–6 using an already computed representative profile.
     * @param map First scan on its native grid.
     * @param signature_mm One raw representative height per y, in original order.
     * @param settings Global fitting, local fitting and trajectory smoothing parameters.
     * @return Global and local diagnostics and one finite y per x, or std::nullopt
     *         if no global crown can be established.
     * @throws std::invalid_argument For incompatible dimensions or invalid settings.
     * @note Call locateGlobalCrown with signature_mm, then perform the local fits
     *       and smoothTrajectory. Preserve the signature, including missing values.
     */
    [[nodiscard]] std::optional<Detection> detectFirstCrown(
        const HeightMapView& map,
        std::span<const double> signature_mm,
        const Settings& settings
    );
}