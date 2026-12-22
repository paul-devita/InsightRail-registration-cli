// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLineImpl.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <vector>
#include <span>

#include <eigen3/Eigen/Core>
#include <Eigen/QR>

#include "IRImageProcessingDefaults.h"

using namespace CrownLine;

double detail::medianOfVector(std::vector<double>& v) {
    double median;

    const size_t middle = v.size() / 2;
    std::ranges::nth_element(
        v.begin(),
        v.begin() + middle,
        v.end()
    );
    const double upper = v.at(middle);

    // if the width is even, find the maximum within [0, mid) and average them
    if (v.size() % 2 == 0) {
        const double lower = *std::ranges::max_element(
            v.begin(),
            v.begin() + middle
        );
        median = std::midpoint(upper, lower);
    }
    // if the width is odd, upper is the median
    else
        median = upper;

    return median;
}

std::vector<double> detail::representativeProfile(
    const HeightMapView &map
) {
    // result vector, of size |transverse|
    std::vector<double> result;
    result.reserve(map.height);

    // maintain a scratch vector to find the median per each transverse y coordinate
    std::vector<double> scratch;
    scratch.reserve(map.width); // reserve longitudinal amount of elements within the vector

    // keep y direction fixed, and find the median along the x-axis of the rail
    for (size_t y = 0; y < map.height; y++) { // todo: modify this to work with an AOI rather than the whole image
        // clear the vector
        scratch.clear();

        // first copy the elements from this row, adding only valid points
        for (size_t x = 0; x < map.width; x++)
            if (const double z = map.data[y * map.width + x]; std::isfinite(z))
                scratch.push_back(z);

        // if there are no valid points, add NaN to the result vector and continue
        if (scratch.size() == 0) {
            result.push_back(std::numeric_limits<double>::quiet_NaN());
            continue;
        }

        // calculate the median using the scratch vector and std::nth_element
        double median = medianOfVector(scratch);

        // add the median to the result vector and clear the scratch data
        result.push_back(median);
    }

    // after we have processed all transverse positions, return the vector
    return result;
}

[[nodiscard]] static std::vector<PointYZ> findGlobalCrownFittingRegion(
    const std::span<const double> representative_mm,
    const size_t j_0,
    const double dy_mm,
    const Settings& settings,
    const bool expand_fit=false
) {
    const double center_index = (static_cast<double>(representative_mm.size()) - 1.0) / 2.0;

    // retain samples satisfying |j - j_0|*dy <= global_half_width_mm
    std::vector<PointYZ> result;
    result.reserve(representative_mm.size());

    for (size_t j = 0; j < representative_mm.size(); j++)
        if (const double z = representative_mm[j],
            offset_pixels = static_cast<double>(j) - static_cast<double>(j_0);
            std::isfinite(z) &&
            (expand_fit || std::abs(offset_pixels) * dy_mm <= settings.global_half_width_mm))
        {
            const double y_mm = (static_cast<double>(j) - center_index) * dy_mm;
            // add z to z matrix
            result.push_back({.y_mm = y_mm, .z_mm = z});
        }

    // if the amount of samples are less than the minimum, re-run with expand_fit=true
    const bool insufficient_samples = result.size() < settings.min_fit_samples;
    if (!expand_fit && insufficient_samples) {
        // release memory of old vectors
        result.clear(); result.shrink_to_fit();
        // call with expand_fit=true
        return findGlobalCrownFittingRegion(representative_mm, j_0, dy_mm, settings, true);
    }
    if (expand_fit && insufficient_samples)
        throw std::runtime_error("insufficient transverse height samples after expanding fit");

    // if we have sufficient samples, return the two vectors
    return result;
}

QuadraticFit detail::fitQuadratic(
    const std::span<const PointYZ> samples,
    const Settings& settings
) {
    using DesignMatrix = Eigen::Matrix<double, Eigen::Dynamic, 3>;

    if (samples.size() < 3)
        throw std::runtime_error("quadratic fit requires at least 3 samples");

    // samples participating in the fit
    const Eigen::Index sample_count = static_cast<Eigen::Index>(samples.size());

    Eigen::VectorXd z(sample_count);
    DesignMatrix X(sample_count, 3);

    for (Eigen::Index j = 0; j < sample_count; j++) {
        const auto& [y_mm, z_mm] = samples[j];
        z(j) = z_mm;
        X(j, 0) = y_mm * y_mm;
        X(j, 1) = y_mm;
        X(j, 2) = 1.0;
    }

    // pre-allocated QR decomposition internal storage
    Eigen::ColPivHouseholderQR<DesignMatrix> qr(sample_count, 3);

    qr.compute(X);
    if (qr.rank() < 3)
        throw std::runtime_error("initial quadratic fit is rank deficient");

    // stores updated coefficients
    Eigen::Vector3d beta_k = qr.solve(z); // initialize to beta_0 via ordinary least squares
    if (!beta_k.allFinite())
        throw std::runtime_error("initial quadratic coefficients are nonfinite");

    // reusable weighted least-squares buffer
    Eigen::Matrix<double, Eigen::Dynamic, 3> weighted_X(sample_count, 3);

    // single memory backing for residual, absolute deviations
    std::vector<double> residuals(sample_count);
    std::vector<double> scratch(sample_count);

    // map residual memory to an eigen VectorXd object
    Eigen::Map<Eigen::VectorXd> r_k(residuals.data(), residuals.size());

    // calculate beta_k for max_irls_iterations, or until convergence
    for (size_t k = 0; k < settings.max_irls_iterations; k++) {
        // perform calculation to find each r_k
        r_k = z;
        r_k.noalias() -= X * beta_k;

        // calculate the median residual
        std::ranges::copy(residuals, scratch.begin()); // copy residuals into scratch vector
        const double m_r = medianOfVector(scratch); // samples must be in order, perform median on scratch data

        // calculate each absolute deviation from the median residual
        for (double& val : scratch)
            val = std::abs(val - m_r); // scratch data contains residuals for absolute deviation calculation

        // calculate median absolute deviation
        const double mad = medianOfVector(scratch); // scratch data contains absolute deviations
        constexpr double epsilon_mach = std::numeric_limits<double>::epsilon();

        // (4.1) estimate residual scale
        const double s = (std::max)(1.4826 * mad, epsilon_mach);

        // (4.2) calculate the huber weights
        const double cutoff = settings.huber_threshold * s;
        for (size_t j = 0; j < scratch.size(); j++) {
            const double abs_residual = std::abs(residuals.at(j));
            scratch.at(j) = abs_residual <= cutoff
                ? 1.0
                : cutoff / abs_residual; // scratch data now contains regression weights, in order
        }

        // (4.3) weighted least-squares update
        Eigen::Map<Eigen::VectorXd> weighted_z(residuals.data(), sample_count);

        // scale each X and z row by the corresponding weight
        for (Eigen::Index j = 0; j < sample_count; ++j) {
            const double scale = std::sqrt(scratch.at(static_cast<size_t>(j))); // scratch contains huber weights
            weighted_X.row(j) = scale * X.row(j);
            weighted_z(j) = scale * z(j);
        }

        // compute column-pivoted QR decomposition
        qr.compute(weighted_X);
        // ensure that all three coefficients can be determined
        if (qr.rank() < 3)
            throw std::runtime_error("unable to determine quadratic coefficients: qr decomposition is rank deficient");

        // apply Q^T to the weighted elevations in place
        weighted_z.applyOnTheLeft(qr.householderQ().adjoint());
        // extract the first three transformed elevations
        Eigen::Vector3d beta_kplus1 = weighted_z.head<3>();
        // solve the upper triangular system in place
        qr.matrixR()
            .topLeftCorner<3, 3>()
            .triangularView<Eigen::Upper>()
            .solveInPlace(beta_kplus1);
        // restore original coefficient ordering
        beta_kplus1 = qr.colsPermutation() * beta_kplus1;
        // ensure the result is all finite numbers
        if (!beta_kplus1.allFinite())
            throw std::runtime_error("final coefficient vector not all finite");

        // check for convergence
        const bool converged = (beta_kplus1 - beta_k).norm() <= settings.irls_tolerance * (std::max)(1.0, beta_k.norm());
        // retain most recent coefficients
        beta_k = beta_kplus1;

        // if we have converged, exit the loop
        if (converged)
            break;
    }

    // calculate the sum of squared error
    Eigen::Map<Eigen::VectorXd> r_final(residuals.data(), residuals.size());
    r_final = z;
    r_final.noalias() -= X * beta_k;
    const double sse = r_final.squaredNorm();

    // calculate the total sum of squares
    const double z_mean = z.mean();
    const double sst = (z.array() - z_mean).square().sum();

    const double scale = (std::max)(1.0, z.cwiseAbs().maxCoeff());
    const double tolerance = std::numeric_limits<double>::epsilon() * scale;
    const double sst_threshold = sample_count * tolerance * tolerance;
    const std::optional<double> r_squared = sst > sst_threshold
        ? std::make_optional(1 - sse / sst)
        : std::nullopt;

    const double rms = std::sqrt(sse / sample_count);

    // return the quadratic fit object
    return {
        .a = beta_k(0),
        .b = beta_k(1),
        .c = beta_k(2),
        .r_squared = r_squared,
        .rms_mm = rms
    };
}

GlobalCrown detail::locateGlobalCrown(
    const std::span<const double> representative_mm,
    const double dy_mm,
    const Settings &settings
) {
    // identify the transverse pixel with the maximum representative height
    size_t j_0 = 0;
    double max_z = -std::numeric_limits<double>::infinity();
    for (size_t j = 0; j < representative_mm.size(); j++)
        if (const double z = representative_mm[j]; std::isfinite(z) && z > max_z) {
            j_0 = j;
            max_z = z;
        }
    if (!std::isfinite(max_z))
        throw std::runtime_error("no finite elevations in representative profile");

    // define the global fitting region
    const std::vector<PointYZ> global_fitting_region = findGlobalCrownFittingRegion(
        representative_mm,
        j_0,
        dy_mm,
        settings
    );

    // fit the quadratic to obtain coefficients a, b, and c
    std::optional<QuadraticFit> quadratic_fit;
    try {
        quadratic_fit = std::make_optional(fitQuadratic(global_fitting_region, settings));
    }
    catch (std::runtime_error& e) {
        std::cerr << "quadratic fit error: " << e.what() << std::endl;
        quadratic_fit = std::nullopt;
    }

    PointYZ peak;
    bool used_discrete_peak = false;
    // apply fallback rules if applicable
    if (quadratic_fit == std::nullopt ||
        quadratic_fit.value().a >= 0.0 ||
        std::abs(quadratic_fit.value().a) <= settings.near_flat_curvature_cutoff) { // todo: add AOI extent check
        const double center_index = (static_cast<double>(representative_mm.size()) - 1.0) / 2.0;
        const double y_mm = (static_cast<double>(j_0) - center_index) * dy_mm;
        peak = {.y_mm = y_mm, .z_mm = max_z};
        used_discrete_peak = true;
    }
    // otherwise, use the fit to determine the peak
    else {
        const QuadraticFit& qf = quadratic_fit.value();
        peak = {
            .y_mm = - qf.b / (2 * qf.a),
            .z_mm = qf.c - (qf.b * qf.b) / (4 * qf.a)
        };
    }

    // return the global crown result
    return {
        .peak = peak,
        .fit = quadratic_fit,
        .used_discrete_peak = used_discrete_peak
    };
}

LocalCrown detail::locateLocalCrown(
    const std::span<const double> transverse_station_mm,
    const double dy_mm,
    const double global_y_mm,
    const Settings& settings
) {
    const double center_index = (static_cast<double>(transverse_station_mm.size()) - 1.0) / 2.0;
    std::vector<PointYZ> samples;
    samples.reserve(transverse_station_mm.size());

    for (size_t y = 0; y < transverse_station_mm.size(); y++) {
        const double y_mm = (static_cast<double>(y) - center_index) * dy_mm;
        // retain the sample if it is within the local half width
        if (const double diff = std::abs(y_mm - global_y_mm);
            diff <= settings.local_half_width_mm)
            if (const double z = transverse_station_mm[y]; isfinite(z))
                samples.push_back({.y_mm = y_mm, .z_mm = z});
    }

    // CRITERION 1: if we do not find the required amount of samples, report the amount we found and return
    if (samples.size() <= settings.min_fit_samples)
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };

    // perform a quadratic fit on the data
    std::optional<QuadraticFit> quadratic_fit;
    try {
        quadratic_fit = std::make_optional(fitQuadratic(samples, settings));
    }
    catch (std::runtime_error& e) {
        std::cerr << "quadratic fit error: " << e.what() << std::endl;
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };
    }

    // CRITERION 2: ensure that a is negative and outside of the near flat curvature cutoff
    if (quadratic_fit->a >= 0 || std::abs(quadratic_fit->a) <= settings.near_flat_curvature_cutoff)
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };

    // calculate the mean z value of the samples and the maximum absolute value z
    double sum = 0;
    double max_abs_z = 0;
    for (const auto& [_, z] : samples) {
        sum += z;
        if (const double z_abs = std::abs(z); z_abs > max_abs_z)
            max_abs_z = z_abs;
    }
    const double z_bar = sum / static_cast<double>(samples.size());

    // calculate R^2
    double sse = 0;
    double sst = 0;
    // for each sample, accumulate sum of squares error (SSE) and and total sum of squares (SST)
    for (const auto& [y, z] : samples) {
        const double z_hat = quadratic_fit->a * (y * y) + quadratic_fit->b * y + quadratic_fit->c;
        const double sse_diff = z - z_hat;
        const double sst_diff = z - z_bar;
        sse += sse_diff * sse_diff;
        sst += sst_diff * sst_diff;
    }
    // set a scale to ensure we do not divide by 0 or a very small number
    const double scale = (std::max)(1.0, max_abs_z);
    const double tolerance = std::numeric_limits<double>::epsilon() * scale;

    // CRITERION 3: ensure that the R^2 value is finite
    if (const double sst_threshold = samples.size() * tolerance * tolerance;
        sst <= sst_threshold)
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };

    // CRITERION 4: ensure R^2 is above the minimum threshold
    if (const double r_squared = 1.0 - sse / sst; r_squared < settings.min_local_r_squared)
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };

    // calculate the unconstrained local crown position
    const double y_apex = - quadratic_fit->b / (2.0 * quadratic_fit->a);
    // CRITERION 5: ensure the y_apex deviation from the global y position is within the threshold
    if (std::abs(y_apex - global_y_mm) > settings.max_local_deviation_mm)
        return {
            .valid_samples = samples.size(),
            .fit = std::nullopt,
            .peak = std::nullopt
        };

    // calculate the associated apex height value
    const double z_apex = quadratic_fit->c - (quadratic_fit->b * quadratic_fit->b) / (4.0 * quadratic_fit->a);

    // return the calculated fit and apex
    return {
        .valid_samples = samples.size(),
        .fit = quadratic_fit,
        .peak = PointYZ{ .y_mm = y_apex, .z_mm = z_apex }
    };
}

/**
 * @brief Calculates a centered sliding median over a sequence
 *        of projected scalar values.
 *
 * Maintains a sorted sliding window containing finite projected
 * values. The window is truncated at the boundaries of the input
 * sequence. Empty windows produce NaN.
 *
 * @tparam Range Indexable container providing size() and operator[].
 * @tparam GetValue Callable accepting an element of Range and
 *         returning a value convertible to double. Defaults to
 *         std::identity.
 *
 * @param values Input sequence in longitudinal order.
 * @param H Half-window size expressed in longitudinal samples.
 * @param getValue Optional projection used to extract a scalar
 *        value from each element. Must produce consistent results
 *        for repeated accesses to the same element.
 *
 * @return A vector of median-filtered values with the same size
 *         as the input sequence.
 */
template<typename Range, typename GetValue = std::identity>
[[nodiscard]] static std::vector<double> slidingMedian(
    const Range& values,
    size_t H,
    GetValue getValue = {}
) {
    const size_t n = values.size();

    if (n == 0)
        return {};

    // Limit the half-window to the available longitudinal extent.
    H = (std::min)(H, n - 1);

    // Initialize all output values as undefined.
    std::vector<double> result(
        n,
        std::numeric_limits<double>::quiet_NaN()
    );

    // Reserve storage for the largest possible window.
    std::vector<double> window;
    window.reserve(H >= n / 2 ? n : 2 * H + 1);

    // Extract the scalar value at the specified index.
    const auto valueAt = [&](size_t k) -> double {
        return std::invoke(getValue, values[k]);
    };

    // Insert a finite value while maintaining sorted order.
    const auto insert = [&](size_t k) {
        if (const double value = valueAt(k); std::isfinite(value)) {
            const auto pos =
                std::ranges::lower_bound(window, value);

            window.insert(pos, value);
        }
    };

    // Prepopulate the initial window.
    for (size_t k = 0; k < H; ++k)
        insert(k);

    // Advance the sliding window longitudinally.
    for (size_t i = 0; i < n; ++i) {
        // Remove the value leaving the window.
        if (i > H)
            if (const double value = valueAt(i - H - 1); std::isfinite(value)) {
                const auto pos =
                    std::ranges::lower_bound(window, value);

                window.erase(pos);
            }

        // Insert the value entering the window.
        if (H < n - i)
            insert(i + H);

        // Preserve NaN for empty windows.
        if (window.empty())
            continue;

        // Retrieve the median from the sorted window.
        const size_t mid = window.size() / 2;

        // set the correct y value in result
        result.at(i) = window.size() % 2 == 0
            ? std::midpoint(window.at(mid - 1), window.at(mid))
            : window.at(mid);
    }

    return result;
}

void detail::interpolateMissingValues(std::vector<double>& vec) noexcept {
    // find the first valid point
    size_t i1;
    for (i1 = 0; i1 < vec.size(); i1++)
        if (std::isfinite(vec.at(i1))) {
            // fill in preceding values with the nearest value, which is the value at i1
            std::ranges::fill(vec.begin(), vec.begin() + i1, vec.at(i1));
            break;
        }

    // interpolate each point
    for (size_t i2 = i1 + 1; i2 < vec.size(); i2++) {
        if (!std::isfinite(vec.at(i2)))
            continue;

        // for each point in between valid points, interpolate between i1 and i2
        for (size_t i = i1 + 1; i < i2; i++) {
            const double t = static_cast<double>(i - i1) / static_cast<double>(i2 - i1);
            vec.at(i) = std::lerp(vec.at(i1), vec.at(i2), t);
        }
        // advance the lower endpoint
        i1 = i2;
    }

    // fill in the remaining invalid points, if any
    std::ranges::fill(vec.begin() + i1 + 1, vec.end(), vec.at(i1));
}

std::vector<double> detail::smoothTrajectory(
    const std::span<const LocalCrown> local,
    const double dx_mm,
    const double global_y_mm,
    const Settings& settings
) {
    // (6.4) use a constant trajectory if follow crown is disabled
    if (!settings.follow_crown)
        return std::vector<double>(local.size(), global_y_mm);

    // ensure that the number of accepted crowns is at least 2
    size_t accepted_count = 0;
    for (const auto& crown : local)
        if (crown.peak.has_value() && ++accepted_count == 2)
            break;

    // (6.4) Insufficient accepted local crowns
    // if fewer than 2 local fits succeeded, fall back to the global crown constant trajectory
    if (accepted_count < 2)
        return std::vector<double>(local.size(), global_y_mm);

    // (6.1) Determine the longitudinal smoothing window
    size_t N_s = (std::max)(
        settings.min_smoothing_sample_count,
        static_cast<size_t>(std::round(settings.smoothing_length_mm / dx_mm))
    );
    if (N_s % 2 == 0) N_s++;

    // define the half window size
    const size_t H = N_s / 2;

    // (6.2) Perform longitudinal median filtering
    std::vector<double> y_tildes = slidingMedian(
        local,
        H,
        [](const LocalCrown& lc) -> double {
            return lc.peak.has_value()
                ? lc.peak->y_mm
                : std::numeric_limits<double>::quiet_NaN();
        }
    );

    // (6.3) Linear Interpolation
    // by this point, we have confirmed that we will have at least 2 valid points
    // the number of valid smoothed points is at least the number of raw accepted points
    interpolateMissingValues(y_tildes);

    // (6.4) Impose lateral bounds
    const double lower = global_y_mm - settings.max_local_deviation_mm;
    const double upper = global_y_mm + settings.max_local_deviation_mm;
    for (double& y : y_tildes)
        y = std::clamp(y, lower, upper);

    return y_tildes;
}

std::vector<double> detail::resamplePath(
    const PathView& path,
    const std::size_t target_width,
    const double target_dx_mm
) {
    const size_t& source_width = path.y_mm.size();
    const double& source_dx_mm = path.dx_mm;

    // calculate the longitudinal extent of the source path and target
    const double source_extent = (source_width - 1) * source_dx_mm;
    const double target_extent = (target_width - 1) * target_dx_mm;

    // if the extents are the same, copy the original path and return it
    if (std::abs(source_extent - target_extent) <= std::numeric_limits<double>::epsilon()) {
        const std::vector<double> result{path.y_mm.begin(), path.y_mm.end()};
        return result;
    }

    // for each point in the target line, interpolate from the source line
    std::vector<double> result(target_width);
    for (size_t i = 0; i < target_width; i++) {
        const double u = static_cast<double>(i) * target_dx_mm / source_dx_mm;
        const size_t i1 = static_cast<size_t>(std::floor(u));
        const size_t i2 = static_cast<size_t>(std::ceil(u));
        result.at(i) = std::lerp(
            path.y_mm[i1],
            path.y_mm[i2],
            u - static_cast<double>(i1)
        );
    }

    return result;
}

/**
 * @brief Calculates the Pearson correlation between two
 *        equally sized, finite sequences.
 *
 * @param a First sequence of overlapping elevations.
 * @param b Second sequence of overlapping elevations.
 *
 * @return Pearson correlation, or std::nullopt when
 *         correlation is undefined.
 */
[[nodiscard]] static double pearsonCorrelation(
    const std::span<const double> a,
    const std::span<const double> b
) {
    if (a.size() != b.size() || a.size() < 2)
        return std::numeric_limits<double>::quiet_NaN();

    const Eigen::Map<const Eigen::VectorXd> A(a.data(), a.size());
    const Eigen::Map<const Eigen::VectorXd> B(b.data(), b.size());

    const double a_bar = A.mean();
    const double b_bar = B.mean();

    const auto a_centered = A.array() - a_bar;
    const auto b_centered = B.array() - b_bar;

    // calculate the cross-deviation sum
    const double numerator = (a_centered * b_centered).sum();

    // calculate the individual sums of squared deviations
    const double a_sst = a_centered.square().sum();
    const double b_sst = b_centered.square().sum();

    const double denominator = std::sqrt(a_sst) * std::sqrt(b_sst);

    if (!std::isfinite(denominator) || denominator <= 0.0)
        return std::numeric_limits<double>::quiet_NaN();

    const double correlation = numerator / denominator;

    if (!std::isfinite(correlation))
        return std::numeric_limits<double>::quiet_NaN();

    return std::clamp(correlation, -1.0, 1.0);
}

RigidShift detail::estimateShift(
    std::span<const double> reference_mm,
    std::span<const double> current_mm,
    const double dy_mm,
    const Settings &settings
) {
    // aligned reference returned on failure
    constexpr RigidShift UNUSABLE_CORRELATION = {
        .applied_mm = 0.0, // indicates that the correlation is unusable
        .correlation = std::nullopt
    };

    // ensure that the two profiles have the same longitudinal extent
    if (reference_mm.size() != current_mm.size())
        throw std::invalid_argument("current height map and reference profile have different longitudinal extents");

    // ensure there are at least 2 valid points before interpolation
    size_t current_valid_count = 0;
    for (const double& c : current_mm) {
        current_valid_count += static_cast<size_t>(std::isfinite(c));
        if (current_valid_count >= 2)
            break;
    }
    if (current_valid_count < 2)
        return UNUSABLE_CORRELATION;

    // amount of samples
    const size_t n = reference_mm.size();

    // interpolated vectors
    std::vector<double> ref_interpolated(reference_mm.begin(), reference_mm.end());
    std::vector<double> cur_interpolated(current_mm.begin(), current_mm.end());

    // interpolate both signatures
    detail::interpolateMissingValues(ref_interpolated);
    detail::interpolateMissingValues(cur_interpolated);

    // normalize both signatures
    std::vector<double> scratch;
    scratch.reserve(n);
    const auto normalizeSignature = [&scratch](std::vector<double>& vec) -> bool {
        // eigen map to the vector
        Eigen::Map<Eigen::VectorXd> vals(
            vec.data(),
            vec.size()
        );
        // calculate the standard deviation
        const double mean = vals.mean();
        const double stddev = std::sqrt(
            (vals.array() - mean).square().mean()
        );
        // ensure that the stddev is non-zero
        if (std::abs(stddev) <= std::numeric_limits<double>::epsilon())
            return false;

        // copy the vector to preserve order after median calculation
        scratch = vec;
        const double median = detail::medianOfVector(scratch);

        // normalize using median and standard deviation
        vals.array() -= median;
        vals.array() /= stddev;
        return true;
    };
    if (!normalizeSignature(ref_interpolated) || !normalizeSignature(cur_interpolated))
        return UNUSABLE_CORRELATION;

    // search integer transverse lags
    const ptrdiff_t L = static_cast<ptrdiff_t>(std::round(settings.max_shift_mm / dy_mm));

    constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    // store the winning lag and its associated correlations
    ptrdiff_t lstar = 0;

    double p_lstar = -std::numeric_limits<double>::infinity();
    double p_lstar_left = nan;
    double p_lstar_right = nan;

    // maintain the previous correlation and indicate whether
    // the next correlation is the current maximum's right neighbor.
    double prev = nan;
    bool save_right_neighbor = false;

    // calculate the correlations, saving the maximum lag
    for (ptrdiff_t l = -L; l <= L; l++) {
        const size_t offset = static_cast<size_t>(std::abs(l));
        const size_t overlap = n - offset;

        const size_t ref_start = l < 0 ? offset : 0;
        const size_t cur_start = l > 0 ? offset : 0;

        const std::span<const double> ref_overlap = std::span{ref_interpolated}.subspan(ref_start, overlap);
        const std::span<const double> cur_overlap = std::span{cur_interpolated}.subspan(cur_start, overlap);

        const double p_l = pearsonCorrelation(ref_overlap, cur_overlap);

        // update the maximum correlation and its left neighbor
        if (std::isfinite(p_l) && p_l > p_lstar) {
            lstar = l;
            p_lstar = p_l;
            p_lstar_left = prev;
            p_lstar_right = nan;

            save_right_neighbor = true;
        }
        // save the right neighbor of the current maximum
        else if (save_right_neighbor) {
            p_lstar_right = p_l;
            save_right_neighbor = false;
        }

        // preserve the immediate predecessor for the next iteration
        prev = p_l;
    }

    // no valid correlation found
    if (!std::isfinite(p_lstar))
        return UNUSABLE_CORRELATION;
    // reject insufficiently correlated registrations
    if (p_lstar < settings.min_correlation)
        return RigidShift{ .applied_mm = 0.0, .correlation = p_lstar };

    // if p_lstar is invalid, default to the integer lag
    double delta_lag = 0.0;

    // perform parabolic subpixel refinement when possible.
    if (std::isfinite(p_lstar_left) && std::isfinite(p_lstar_right)) {
        const double denominator = p_lstar_left - 2.0 * p_lstar + p_lstar_right;

        if (constexpr double tolerance = 8.0 * std::numeric_limits<double>::epsilon();
            std::abs(denominator) > tolerance) {
            const double candidate =
                0.5 * (p_lstar_left - p_lstar_right)
                / denominator;

            if (std::isfinite(candidate) &&
                std::abs(candidate) <= 1.0)
                delta_lag = candidate;
        }
    }

    return RigidShift{
        .applied_mm = (static_cast<double>(lstar) + delta_lag) * dy_mm,
        .correlation = p_lstar
    };
}

std::vector<double> detail::cleanProfile(
    const Profile &profile,
    const double dx_mm,
    const Settings &settings
) {
    // total number of samples to be processed
    const size_t n = profile.raw_elevation_mm.size();
    if (n == 0)
        return {};

    // copy raw values
    std::vector<double> result = profile.raw_elevation_mm;

    // linearly interpolate missing values
    interpolateMissingValues(result);

    // determine the number of samples within the window length
    size_t N_s = static_cast<size_t>(std::round(settings.hampel_length_mm / dx_mm));
    if (N_s % 2 == 0) N_s++;

    // define the half window size
    const size_t H = N_s / 2;

    // determine the medians using general sliding median function
    const std::vector<double> medians = slidingMedian(profile.raw_elevation_mm, H);

    // create vector of absolute deviations
    std::vector<double> absolute_deviations(n);
    for (size_t i = 0; i < n; i++)
        absolute_deviations.at(i) = std::abs(profile.raw_elevation_mm.at(i) - medians.at(i));

    // create vector of median absolute deviations
    const std::vector<double> mads = slidingMedian(absolute_deviations, H);

    const auto isOutlier = [&](const size_t i) -> bool {
        const double s_i = 1.4826 * mads.at(i);
        return s_i > 0.0 && absolute_deviations.at(i) > settings.hampel_threshold * s_i;
    };

    // replace isolated spikes with the median value
    for (size_t i = 1; i < n - 1; i++) {
        if (isOutlier(i) &&
            !isOutlier(i - 1) &&
            !isOutlier(i + 1))
            result.at(i) = medians.at(i);
    }

    return result;
}

Detection detail::detectCrown(
    const HeightMapView& map,
    const std::span<const double> representative_mm,
    const Settings& settings
) {
    Detection result{};

    // using the profile, calculate the global crown
    result.global = locateGlobalCrown(
        representative_mm,
        map.dy_mm,
        settings
    );
    const double y_global = result.global.peak.y_mm;

    // for each transverse station of the rail, attempt to calculate a local crown
    result.local.reserve(map.width);
    // reusable storage for a single transverse station
    std::vector<double> scratch(map.height);

    // calculate the local crown at each longitudinal position'
    for (size_t x = 0; x < map.width; x++) {
        // hold x constant and collect all transverse samples
        for (size_t y = 0; y < map.height; y++)
            scratch.at(y) = map.data[y * map.width + x];
        // calculate and store the local crown
        result.local.push_back(
            locateLocalCrown(
                scratch,
                map.dy_mm,
                y_global,
                settings
            )
        );
    }

    // smooth the trajectory or fall back to the global crown
    result.path_y_mm = detail::smoothTrajectory(
        result.local,
        map.dx_mm,
        y_global,
        settings
    );

    return result;
}

AlignedReference detail::alignReference(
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
std::optional<Profile> detail::extractProfile(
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