// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <cstdint>
#include <span>
#include <optional>
#include <vector>
#include <memory>

namespace CrownLine {

    /// temporary LaserData structure for testing
    struct LaserData {
        std::unique_ptr<double> data;
        std::size_t width;
        std::size_t height;
        double dx_mm;
        double dy_mm;
    };

    /// A calibrated, rail-aligned, cropped grid. Row i starts at index i * width.
    struct HeightMapView {
        std::span<const double> data;  ///< Borrowed, row-major. Nonfinite means missing.
        std::size_t width;                  ///< Longitudinal stations (x).
        std::size_t height;                ///< Transverse samples (y).
        double dx_mm;                      ///< Positive longitudinal station spacing.
        double dy_mm;                      ///< Positive transverse column spacing.
    };

    /// A finite transverse position for each station, starting at physical x = 0.
    struct PathView {
        std::span<const double> y_mm;
        double dx_mm;
    };

    /// Algorithm parameters. Initializers reproduce the defaults in sections 4–11.
    struct Settings {
        double global_half_width_mm = 20.0;
        double local_half_width_mm = 8.0;
        std::size_t min_fit_samples = 7;
        std::size_t min_smoothing_sample_count = 3;
        double min_local_r_squared = 0.80;
        double max_local_deviation_mm = 3.0;
        double huber_threshold = 1.35;
        std::size_t max_irls_iterations = 30;
        double irls_tolerance = 1e-10;
        double near_flat_curvature_cutoff = 1e-15;
        bool follow_crown = true;
        bool alternate_crown_extraction = false;
        double smoothing_length_mm = 25.0;
        double band_width_mm = 5.0;        ///< Full extraction width.
        double max_shift_mm = 2.0;         ///< Nominal integer-lag search bound.
        double min_correlation = 0.80;
        double min_valid_fraction = 0.70;
        double hampel_length_mm = 3.0;
        double hampel_threshold = 4.0;
    };

    /// A transverse position and elevation in the cropped coordinate system.
    struct PointYZ { double y_mm; double z_mm; };

    /// z(y) = a*y*y + b*y + c in physical AOI coordinates.
    struct QuadraticFit {
        double a;                          ///< Quadratic coefficient (1/mm). Second derivative is 2*a.
        double b;                          ///< Linear coefficient (mm/mm).
        double c;                          ///< Height at y = 0 (mm).
        std::optional<double> r_squared;   ///< Unweighted; absent for effectively constant data.
        double rms_mm;                     ///< Unweighted residual RMS over the fit samples.
    };

    /// On fallback, peak is the measured representative maximum and fit may be absent.
    struct GlobalCrown {
        PointYZ peak;
        std::optional<QuadraticFit> fit;
        bool used_discrete_peak;
    };

    /// An empty peak marks a rejected row. A solved but rejected fit remains inspectable.
    struct LocalCrown {
        std::size_t valid_samples;
        std::optional<QuadraticFit> fit;
        std::optional<PointYZ> peak;       ///< Accepted raw vertex and fitted apex height.
    };

    /// One local record and one final path coordinate per input row.
    struct Detection {
        GlobalCrown global;
        std::vector<LocalCrown> local;
        std::vector<double> path_y_mm;     ///< Smoothed and bounded, or constant at the global crown.
    };

    /// Owned reference data. The accepted path already includes any approved manual offset.
    struct FrozenReference {
        std::vector<double> accepted_y_mm;
        double dx_mm;
        std::vector<double> signature_mm; ///< Unnormalized representative profile of the first scan.
        double dy_mm;
    };

    struct RigidShift {
        double applied_mm;                 ///< Add to reference y; zero if correlation is unusable.
        std::optional<double> correlation; ///< Best finite integer-lag score, even when below threshold.
    };

    struct AlignedReference {
        std::vector<double> path_y_mm;     ///< Reference on current x stations, plus the rigid shift.
        RigidShift shift;
    };

    struct Profile {
        std::vector<double> raw_elevation_mm; ///< Measured band statistic per row, NaN for an empty band.
        std::vector<double> elevation_mm;   ///< Cleaned output; empty if the scan fails coverage checks.
        double original_valid_fraction;     ///< Finite selected elevations / rows, before filling.
    };

    /// First scan measurements and the owned reference for all later scans.
    struct FirstScanResult {
        GlobalCrown global;
        std::vector<LocalCrown> local;
        FrozenReference reference;
        Profile profile;
    };

    /// Measurements from one subsequent scan.
    struct SubsequentScanResult {
        AlignedReference aligned;
        Profile profile;
    };

}