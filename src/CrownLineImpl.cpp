// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLineImpl.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <vector>
#include <span>
#include <iostream>
#include <iterator>

#include <eigen3/Eigen/Core>
#include <Eigen/QR>

using namespace CrownLine;

double detail::medianOfVector(std::vector<double>& v) noexcept {
    if (v.empty())
        return std::numeric_limits<double>::quiet_NaN();

    double median;

    const size_t middle = v.size() / 2;
    std::ranges::nth_element(
        v.begin(),
        v.begin() + middle,
        v.end()
    );
    const double upper = v.at(middle);

    // if the number of supplied samples is even, find the maximum within [0, mid) and average them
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

void detail::interpolateMissingValues(std::vector<double>& v) noexcept {
    // do nothing if the vector is empty
    if (v.empty())
        return;

    // find the first valid point
    size_t i1;
    for (i1 = 0; i1 < v.size(); i1++)
        if (std::isfinite(v.at(i1))) {
            // fill in preceding values with the nearest value, which is the value at i1
            std::ranges::fill(v.begin(), v.begin() + i1, v.at(i1));
            goto found_valid_value;
        }
    // no valid value found, so no work to be done
    return;

    found_valid_value:
    // interpolate each point
    for (size_t i2 = i1 + 1; i2 < v.size(); i2++) {
        if (!std::isfinite(v.at(i2)))
            continue;

        // for each point in between valid points, interpolate between i1 and i2
        for (size_t i = i1 + 1; i < i2; i++) {
            const double t = static_cast<double>(i - i1) / static_cast<double>(i2 - i1);
            v.at(i) = std::lerp(v.at(i1), v.at(i2), t);
        }
        // advance the lower endpoint
        i1 = i2;
    }

    // fill in the remaining invalid points, if any
    std::ranges::fill(v.begin() + i1 + 1, v.end(), v.at(i1));
}

static void validateHeightMap(const HeightMapView& map) {
    if (map.width == 0 || map.height == 0)
        throw std::invalid_argument(
            "height map dimensions must be nonzero"
        );

    if (map.width > map.data.size() / map.height)
        throw std::invalid_argument(
            "height map buffer is smaller than its dimensions"
        );

    if (!std::isfinite(map.dx_mm) || map.dx_mm <= 0.0 ||
        !std::isfinite(map.dy_mm) || map.dy_mm <= 0.0)
        throw std::invalid_argument(
            "height map spacings must be finite and positive"
        );
}

std::vector<double> detail::representativeProfile(
    const HeightMapView& map
) {
    // validate the height map
    validateHeightMap(map);

    // result vector, with height elements
    std::vector<double> result;
    result.reserve(map.height);

    // maintain a scratch vector to find the median per each transverse y coordinate
    std::vector<double> scratch;
    scratch.reserve(map.width); // reserve longitudinal amount of elements within the vector

    // keep y direction fixed, and find the median along the x-axis of the rail
    for (size_t y = 0; y < map.height; y++) {
        // clear the vector
        scratch.clear();

        // first copy the elements from this row, adding only valid points
        for (size_t x = 0; x < map.width; x++)
            if (const double z = map.data[y * map.width + x]; std::isfinite(z))
                scratch.push_back(z);

        // if there are no valid points, add NaN to the result vector and continue
        // otherwise, add the calculated median to the result
        double median = scratch.empty()
            ? std::numeric_limits<double>::quiet_NaN()
            : medianOfVector(scratch);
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
    // ensure that j_0 is within the size of representative_mm
    if (j_0 >= representative_mm.size())
        throw std::invalid_argument("index corresponding to maximum height exceeds representative profile size");
    // ensure global half width is non-zero and positive
    if (!std::isfinite(settings.global_half_width_mm) ||
        settings.global_half_width_mm <= 0.0)
        throw std::invalid_argument("global half width must be finite and positive");
    // ensure dy_mm is strictly positive and finite
    if (!std::isfinite(dy_mm) || dy_mm <= 0.0)
        throw std::invalid_argument("per-pixel y-displacement must be finite and strictly positive");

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
            // add the point to the result vector
            result.push_back(PointYZ{.y_mm = y_mm, .z_mm = z});
        }

    // if the amount of samples is less than the minimum, re-run with expand_fit=true
    const bool insufficient_samples = result.size() < settings.min_fit_samples;
    if (!expand_fit && insufficient_samples) {
        // release memory of old vectors
        result.clear(); result.shrink_to_fit();
        // call with expand_fit=true
        return findGlobalCrownFittingRegion(representative_mm, j_0, dy_mm, settings, true);
    }
    if (expand_fit && insufficient_samples)
        throw std::runtime_error("insufficient transverse height samples after expanding fit");

    // if we have sufficient samples, return the vector
    return result;
}

QuadraticFit detail::fitQuadratic(
    const std::span<const PointYZ> samples,
    const Settings& settings
) {
    using DesignMatrix = Eigen::Matrix<double, Eigen::Dynamic, 3>;

    // verify there are sufficient samples
    if (samples.size() < 3)
        throw std::invalid_argument("quadratic fit requires at least 3 samples");
    // verify max IRLS iterations is non-zero
    if (settings.max_irls_iterations == 0)
        throw std::invalid_argument("maximum IRLS iterations must be non-zero");
    // verify huber threshold is strictly positive
    if (!std::isfinite(settings.huber_threshold) || settings.huber_threshold <= 0.0)
        throw std::invalid_argument("huber threshold must be finite and strictly positive");
    // verify that the irls tolerance is nonnegative and finite
    if (!std::isfinite(settings.irls_tolerance) || settings.irls_tolerance < 0.0)
        throw std::invalid_argument("IRLS tolerance must be finite and nonnegative");

    // samples participating in the fit
    const Eigen::Index n = static_cast<Eigen::Index>(samples.size());

    Eigen::VectorXd z(n);
    DesignMatrix X(n, 3);

    for (Eigen::Index j = 0; j < n; j++) {
        const auto& [y_mm, z_mm] = samples[j];
        const double y_squared = y_mm * y_mm;
        if (!std::isfinite(y_squared) || !std::isfinite(z_mm))
            throw std::invalid_argument("quadratic fitting requires finite coordinates");

        z(j) = z_mm;
        X(j, 0) = y_squared;
        X(j, 1) = y_mm;
        X(j, 2) = 1.0;
    }

    // pre-allocated QR decomposition internal storage
    Eigen::ColPivHouseholderQR<DesignMatrix> qr(n, 3);

    qr.compute(X);
    if (qr.rank() < 3)
        throw std::runtime_error("initial quadratic fit is rank deficient");

    // stores updated coefficients
    Eigen::Vector3d beta_k = qr.solve(z); // initialize to beta_0 via ordinary least squares
    if (!beta_k.allFinite())
        throw std::runtime_error("initial quadratic coefficients are nonfinite");

    // reusable weighted least-squares buffer
    Eigen::Matrix<double, Eigen::Dynamic, 3> weighted_X(n, 3);

    // single memory backing for residual, absolute deviations
    std::vector<double> residuals(n);
    std::vector<double> scratch(n);

    // map residual memory to an eigen VectorXd object
    Eigen::Map<Eigen::VectorXd> r_k(residuals.data(), residuals.size());

    // calculate beta_k for max_irls_iterations, or until convergence
    for (size_t k = 0; k < settings.max_irls_iterations; k++) {
        // perform calculation to find each r_k
        r_k = z;
        r_k.noalias() -= X * beta_k;
        if (!r_k.allFinite())
            throw std::runtime_error("quadratic fitting produced nonfinite residuals");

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
        Eigen::Map<Eigen::VectorXd> weighted_z(residuals.data(), n);

        // scale each X and z row by the square root of the corresponding weight
        for (Eigen::Index j = 0; j < n; ++j) {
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

    // calculate the sum of squares error
    Eigen::Map<Eigen::VectorXd> r_final(residuals.data(), residuals.size());
    r_final = z;
    r_final.noalias() -= X * beta_k;
    const double sse = r_final.squaredNorm();

    // calculate the total sum of squares
    const double z_mean = z.mean();
    const double sst = (z.array() - z_mean).square().sum();

    const double scale = (std::max)(1.0, z.cwiseAbs().maxCoeff());
    const double tolerance = std::numeric_limits<double>::epsilon() * scale;
    const double sst_threshold = n * tolerance * tolerance;
    const std::optional<double> r_squared = sst > sst_threshold
        ? std::make_optional(1 - sse / sst)
        : std::nullopt;

    const double rms = std::sqrt(sse / n);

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
    // ensure dy_mm is strictly positive and finite
    if (!std::isfinite(dy_mm) || dy_mm <= 0.0)
        throw std::invalid_argument("per-pixel y-displacement must be finite and strictly positive");
    // ensure the near flat curvature cutoff is non-zero
    if (!std::isfinite(settings.near_flat_curvature_cutoff) ||
        settings.near_flat_curvature_cutoff < 0.0)
        throw std::invalid_argument("near flat curvature cutoff must be finite and nonnegative");

    GlobalCrown result{};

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
    try {
        result.fit = std::make_optional(fitQuadratic(global_fitting_region, settings));
    }
    catch (std::runtime_error& e) {
        std::cerr << "quadratic fit error: " << e.what() << std::endl;
        result.fit = std::nullopt;
    }

    const double center_index = static_cast<double>(representative_mm.size() - 1) / 2.0;
    const double y_limit = center_index * dy_mm;

    // default to the measured discrete maximum
    result.peak = PointYZ{
        .y_mm = (static_cast<double>(j_0) - center_index) * dy_mm,
        .z_mm = max_z
    };
    result.used_discrete_peak = true;

    // accept the fitted vertex only if all criteria pass
    if (result.fit && result.fit->a < -settings.near_flat_curvature_cutoff) {
        const QuadraticFit& qf = result.fit.value();
        const double y_apex = -qf.b / (2.0 * qf.a);
        const double z_apex = std::fma( // fused multiply-add to maximize precision
            0.5 * qf.b,
            y_apex,
            qf.c
        );

        // if both coordinates are finite and the point is within the AOI
        if (std::isfinite(y_apex) &&
            std::isfinite(z_apex) &&
            std::abs(y_apex) <= y_limit) {
            result.peak = {
                .y_mm = y_apex,
                .z_mm = z_apex
            };
            result.used_discrete_peak = false;
        }
    }

    // return the global crown result
    return result;
}

LocalCrown detail::locateLocalCrown(
    const std::span<const double> transverse_station_mm,
    const double dy_mm,
    const double global_y_mm,
    const Settings& settings
) {
    // ensure dy_mm is strictly positive and finite
    if (!std::isfinite(dy_mm) || dy_mm <= 0.0)
        throw std::invalid_argument("per-pixel y-displacement must be finite and strictly positive");
    // ensure global_y_mm is finite
    if (!std::isfinite(global_y_mm))
        throw std::invalid_argument("global crown line y value must be finite");

    // ensure the local half width is positive and non-zero
    if (!std::isfinite(settings.local_half_width_mm) ||
        settings.local_half_width_mm <= 0.0)
        throw std::invalid_argument("local half width must be finite and positive");
    // ensure the near flat curvature cutoff is positive
    if (!std::isfinite(settings.near_flat_curvature_cutoff) ||
        settings.near_flat_curvature_cutoff < 0.0)
        throw std::invalid_argument("curvature cutoff must be finite and nonnegative");
    // ensure the max local deviation is positive
    if (!std::isfinite(settings.max_local_deviation_mm) ||
        settings.max_local_deviation_mm < 0.0)
        throw std::invalid_argument("maximum local deviation must be finite and nonnegative");
    // ensure the minimum accepted R-squared is finite
    if (!std::isfinite(settings.min_local_r_squared))
        throw std::invalid_argument("minimum local R-squared must be finite");
    // ensure we accept at least 3 samples
    if (settings.min_fit_samples < 3)
        throw std::invalid_argument("minimum fit samples must be at least three");

    const double center_index = (static_cast<double>(transverse_station_mm.size()) - 1.0) / 2.0;
    std::vector<PointYZ> samples;
    samples.reserve(transverse_station_mm.size());

    for (size_t y = 0; y < transverse_station_mm.size(); y++) {
        const double y_mm = (static_cast<double>(y) - center_index) * dy_mm;
        // retain the sample if it is within the local half width
        if (const double diff = std::abs(y_mm - global_y_mm);
            diff <= settings.local_half_width_mm)
            if (const double z = transverse_station_mm[y]; std::isfinite(z))
                samples.push_back({.y_mm = y_mm, .z_mm = z});
    }

    // CRITERION 1: if we do not find the required amount of samples, report the amount we found and return
    if (samples.size() < settings.min_fit_samples)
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

    // preserve the calculated quadratic fit
    LocalCrown result{
        .valid_samples = samples.size(),
        .fit = quadratic_fit,
        .peak = std::nullopt
    };
    const QuadraticFit& qf = quadratic_fit.value();

    // (5.3) require a sufficiently concave quadratic
    if (qf.a >= -settings.near_flat_curvature_cutoff)
        return result;

    // (5.3) require a finite and sufficiently high R-squared
    if (!qf.r_squared ||
        !std::isfinite(qf.r_squared.value()) ||
        qf.r_squared.value() < settings.min_local_r_squared)
        return result;

    // calculate the fitted vertex
    const double y_apex = -qf.b / (2.0 * qf.a);
    // (5.3) enforce lateral admissibility
    if (!std::isfinite(y_apex) ||
        std::abs(y_apex - global_y_mm) > settings.max_local_deviation_mm)
        return result;
    const double z_apex = std::fma(
        0.5 * qf.b,
        y_apex,
        qf.c
    );
    if (!std::isfinite(z_apex))
        return result;

    // all acceptance criteria have passed
    result.peak = PointYZ{
        .y_mm = y_apex,
        .z_mm = z_apex
    };

    return result;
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

    // limit the half-window to the available longitudinal extent
    H = (std::min)(H, n - 1);

    // initialize all output values as undefined
    std::vector<double> result(
        n,
        std::numeric_limits<double>::quiet_NaN()
    );

    // reserve storage for the largest possible window
    std::vector<double> window;
    window.reserve(H >= n / 2 ? n : 2 * H + 1);

    // extract the scalar value at the specified index
    const auto valueAt = [&](size_t k) -> double {
        return std::invoke(getValue, values[k]);
    };

    // insert a finite value while maintaining sorted order
    const auto insert = [&](const size_t k) {
        if (const double value = valueAt(k); std::isfinite(value)) {
            const auto pos =
                std::ranges::lower_bound(window, value);

            window.insert(pos, value);
        }
    };

    // prepopulate the initial window
    for (size_t k = 0; k < H; ++k)
        insert(k);

    // advance the sliding window longitudinally
    for (size_t i = 0; i < n; ++i) {
        // remove the value leaving the window
        if (i > H)
            if (const double value = valueAt(i - H - 1); std::isfinite(value)) {
                const auto pos =
                    std::ranges::lower_bound(window, value);

                window.erase(pos);
            }

        // insert the value entering the window
        if (H < n - i)
            insert(i + H);

        // preserve NaN for empty windows
        if (window.empty())
            continue;

        // retrieve the median from the sorted window
        const size_t mid = window.size() / 2;

        // set the correct y value in result
        result.at(i) = window.size() % 2 == 0
            ? std::midpoint(window.at(mid - 1), window.at(mid))
            : window.at(mid);
    }

    return result;
}

[[nodiscard]] static size_t calculateHalfWindow(
    const double length_mm,
    const double dx_mm,
    const size_t min_samples,
    const size_t n
) {
    if (!std::isfinite(length_mm) || length_mm < 0.0)
        throw std::invalid_argument("window length must be finite and nonnegative");
    if (!std::isfinite(dx_mm) || dx_mm <= 0.0)
        throw std::invalid_argument("longitudinal spacing must be finite and positive");

    if (n < 2)
        return 0;

    const double half_window = std::round(length_mm / dx_mm) / 2.0;

    // if the half window size exceeds the sample count, return the sample count
    if (half_window >= static_cast<double>(n - 1))
        return n - 1;

    const size_t H = (std::max)(
        min_samples / 2,
        static_cast<size_t>(half_window)
    );

    return (std::min)(H, n - 1);
}

std::vector<double> detail::smoothTrajectory(
    const std::span<const LocalCrown> local,
    const double dx_mm,
    const double global_y_mm,
    const Settings& settings
) {
    // ensure dx_mm is strictly positive and finite
    if (!std::isfinite(dx_mm) || dx_mm <= 0.0)
        throw std::invalid_argument("per-pixel x-displacement must be finite and strictly positive");
    // ensure global_y_mm is finite
    if (!std::isfinite(global_y_mm))
        throw std::invalid_argument("global crown line y value must be finite");

    // ensure that the max local deviation is positive
    if (!std::isfinite(settings.max_local_deviation_mm) || settings.max_local_deviation_mm < 0.0)
        throw std::invalid_argument("maximum local deviation must be finite and positive");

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
    const size_t H = calculateHalfWindow(
    settings.smoothing_length_mm,
    dx_mm,
    settings.min_smoothing_sample_count,
    local.size()
    );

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
    // if the target width is 0, return an empty vector
    if (target_width == 0)
        return {};
    // if the source path is empty, return a vector of all invalid values
    if (path.y_mm.empty())
        return std::vector<double>(target_width, std::numeric_limits<double>::quiet_NaN());
    // validate longitudinal sampling intervals
    if (!std::isfinite(path.dx_mm) || path.dx_mm <= 0.0 ||
        !std::isfinite(target_dx_mm) || target_dx_mm <= 0.0)
        throw std::invalid_argument("longitudinal spacings must be finite and positive");

    const size_t& source_width = path.y_mm.size();
    const double& source_dx_mm = path.dx_mm;

    // calculate the longitudinal extent of the source path and target
    const double source_extent = (source_width - 1) * source_dx_mm;
    const double target_extent = (target_width - 1) * target_dx_mm;

    // Ensure both paths cover the same physical region.
    if (constexpr double relative_tolerance = 1e-9;
        !std::isfinite(source_extent) ||
        !std::isfinite(target_extent) ||
        std::abs(source_extent - target_extent) >
        relative_tolerance * (std::max)(
        source_extent,
        target_extent
        ))
        throw std::invalid_argument("paths cover different longitudinal extents");

    // identical sampling grids require no interpolation
    if (source_width == target_width)
        return {path.y_mm.begin(), path.y_mm.end()};

    // Fractional source index advancement per target sample.
    const double step = static_cast<double>(source_width - 1) / static_cast<double>(target_width - 1);

    // for each point in the target line, interpolate from the source line
    std::vector<double> result(target_width);

    // both endpoints are shared by the two trajectories
    result.front() = path.y_mm.front();
    result.back() = path.y_mm.back();

    for (size_t i = 1; i < target_width - 1; i++) {
        const double u = static_cast<double>(i) * step;
        const size_t left = (std::min)(
            static_cast<size_t>(u),
            source_width - 2
        );
        const double t = std::clamp(
            u - static_cast<double>(left),
            0.0,
            1.0
        );
        result.at(i) = std::lerp(
            path.y_mm[left],
            path.y_mm[left + 1],
            t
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
 * @return Pearson correlation, or NaN when correlation is undefined.
 */
static double pearsonCorrelation(
    const std::span<const double> a,
    const std::span<const double> b
) noexcept {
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

    // ensure dy_mm is strictly positive and finite
    if (!std::isfinite(dy_mm) || dy_mm <= 0.0)
        throw std::invalid_argument("per-pixel y-displacement must be finite and strictly positive");

    // ensure the maximum shift is positive
    if (!std::isfinite(settings.max_shift_mm) || settings.max_shift_mm < 0.0)
        throw std::invalid_argument("maximum shift must be nonnegative and finite");
    // ensure the minimum correlation is finite
    if (!std::isfinite(settings.min_correlation) ||
        settings.min_correlation < -1.0 ||
        settings.min_correlation > 1.0)
        throw std::invalid_argument("minimum correlation must be finite and within [-1, 1]");
    // ensure that the two profiles have the same longitudinal extent
    if (reference_mm.size() != current_mm.size())
        throw std::invalid_argument("current height map and reference profile have different transverse sample counts");

    const auto hasTwoValidSamples = [](const std::span<const double>& v) -> bool {
        size_t count = 0;
        for (const double& d : v)
            if (std::isfinite(d) && ++count == 2)
                return true;
        return false;
    };
    // ensure there are at least 2 valid points before interpolation
    if (!hasTwoValidSamples(reference_mm) || !hasTwoValidSamples(current_mm))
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
        if (!std::isfinite(stddev) || std::abs(stddev) <= std::numeric_limits<double>::epsilon())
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
    // max lag that preserves at least two overlapping samples
    constexpr std::ptrdiff_t MIN_OVERLAP = 3;
    const std::ptrdiff_t max_lag = (std::max)(
        std::ptrdiff_t{0},
        std::ssize(ref_interpolated) - MIN_OVERLAP
    );
    // max lag requested by the user
    const double requested = std::round(settings.max_shift_mm / dy_mm);
    // restrict the search to valid overlapping regions
    const std::ptrdiff_t L = requested < static_cast<double>(max_lag)
        ? static_cast<std::ptrdiff_t>(requested)
        : max_lag;

    constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    // store the winning lag and its associated correlations
    ptrdiff_t l_star = 0;

    double p_l_star = -std::numeric_limits<double>::infinity();
    double p_l_star_left = nan;
    double p_l_star_right = nan;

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
        constexpr double tie_tolerance = 8.0 * std::numeric_limits<double>::epsilon();
        if (const bool tied = std::abs(p_l - p_l_star) <= tie_tolerance;
                std::isfinite(p_l) &&
                (tied ? std::abs(l) < std::abs(l_star)
                      : p_l > p_l_star)) {
            l_star = l;
            p_l_star = p_l;
            p_l_star_left = prev;
            p_l_star_right = nan;

            save_right_neighbor = true;
        }
        // save the right neighbor of the current maximum
        else if (save_right_neighbor) {
            p_l_star_right = p_l;
            save_right_neighbor = false;
        }

        // preserve the immediate predecessor for the next iteration
        prev = p_l;
    }

    // no valid correlation found
    if (!std::isfinite(p_l_star))
        return UNUSABLE_CORRELATION;
    // reject insufficiently correlated registrations
    if (p_l_star < settings.min_correlation)
        return RigidShift{ .applied_mm = 0.0, .correlation = p_l_star };

    // if p_l_star is invalid, default to the integer lag
    double delta_lag = 0.0;

    // perform parabolic subpixel refinement when possible.
    if (std::isfinite(p_l_star_left) && std::isfinite(p_l_star_right)) {
        const double denominator = p_l_star_left - 2.0 * p_l_star + p_l_star_right;

        if (constexpr double tolerance = 8.0 * std::numeric_limits<double>::epsilon();
            std::abs(denominator) > tolerance) {
            const double candidate =
                0.5 * (p_l_star_left - p_l_star_right)
                / denominator;

            if (std::isfinite(candidate) &&
                std::abs(candidate) <= 1.0)
                delta_lag = candidate;
        }
    }

    return RigidShift{
        .applied_mm = (static_cast<double>(l_star) + delta_lag) * dy_mm,
        .correlation = p_l_star
    };
}

std::vector<double> detail::cleanProfile(
    const Profile &profile,
    const double dx_mm,
    const Settings &settings
) {
    // ensure dx_mm is strictly positive and finite
    if (!std::isfinite(dx_mm) || dx_mm <= 0.0)
        throw std::invalid_argument("per-pixel x-displacement must be finite and strictly positive");

    // ensure the Hampel length is positive and finite
    if (settings.hampel_length_mm < 0.0 || !std::isfinite(settings.hampel_length_mm))
        throw std::invalid_argument("Hampel length must be finite and positive");
    // ensure the Hampel threshold is positive and finite
    if (settings.hampel_threshold < 0.0 || !std::isfinite(settings.hampel_threshold))
        throw std::invalid_argument("Hampel threshold must be finite and positive");

    // total number of samples to be processed
    const size_t n = profile.raw_elevation_mm.size();
    if (n == 0)
        return {};

    // copy raw values
    std::vector<double> result = profile.raw_elevation_mm;

    // linearly interpolate missing values
    interpolateMissingValues(result);

    // define the half window size
    const size_t H = calculateHalfWindow(
        settings.hampel_length_mm,
        dx_mm,
        1,
        n
    );

    // determine the medians using general sliding median function
    const std::vector<double> medians = slidingMedian(result, H);

    // create vector of absolute deviations
    std::vector<double> absolute_deviations(n);
    for (size_t i = 0; i < n; i++)
        absolute_deviations.at(i) = std::abs(result.at(i) - medians.at(i));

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
    // validate the height map
    validateHeightMap(map);
    // ensure profile and map have the same relevant dimensions
    if (representative_mm.size() != map.height)
        throw std::invalid_argument("representative profile length must match the transverse sample count");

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

    // calculate the local crown at each longitudinal position
    for (size_t x = 0; x < map.width; x++) {
        // hold x constant and collect all transverse samples
        for (size_t y = 0; y < map.height; y++)
            scratch.at(y) = map.data[y * map.width + x];
        // calculate and store the local crown
        const LocalCrown local_crown = locateLocalCrown(
                scratch,
                map.dy_mm,
                y_global,
                settings
        );
        result.local.push_back(local_crown);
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
    const HeightMapView& current,
    const FrozenReference& reference,
    const Settings& settings
) {
    // ensure the pixel displacements are valid and match between frozen reference and current height map
    if (constexpr double relative_tolerance = 1e-9; !std::isfinite(reference.dy_mm) ||
                                                    !std::isfinite(current.dy_mm) ||
                                                    reference.dy_mm <= 0.0 ||
                                                    current.dy_mm <= 0.0 ||
                                                    std::abs(reference.dy_mm - current.dy_mm) >
                                                    relative_tolerance * (std::max)(
                                                        reference.dy_mm,
                                                        current.dy_mm
                                                    ))
        throw std::invalid_argument("reference and current transverse spacings must match");

    // validate the height map
    validateHeightMap(current);

    // ensure the reference trajectory is non-empty
    if (reference.accepted_y_mm.empty())
        throw std::invalid_argument(
            "accepted reference trajectory cannot be empty"
        );
    // ensure all positions of the reference trajectory are valid
    if (!std::ranges::all_of(
            reference.accepted_y_mm,
            [](const double& y) { return std::isfinite(y); }
        ))
        throw std::invalid_argument("accepted reference trajectory must contain finite positions");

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

    // resample the accepted reference trajectory onto
    // the longitudinal positions of the current scan
    result.path_y_mm = detail::resamplePath(
        PathView{ .y_mm = reference.accepted_y_mm, .dx_mm = reference.dx_mm },
        current.width,
        current.dx_mm
    );

    // if the shift is not 0.0, apply it to every point
    if (result.shift.applied_mm != 0.0)
        for (double& y : result.path_y_mm)
            y += result.shift.applied_mm;

    return result;
}

// todo: implement optimization https://chatgpt.com/s/t_6b25a24516cc8191a0cab1fb50bdebc8
std::optional<Profile> detail::extractProfile(
    const HeightMapView &map,
    const std::span<const double> path_y_mm,
    const Settings &settings,
    const std::span<const LocalCrown> fitted
) {
    validateHeightMap(map);

    // validate the supplied crown trajectory
    if (path_y_mm.size() != map.width)
        throw std::invalid_argument(
            "Crown trajectory length must match longitudinal sample count"
        );
    // fitted extraction requires a local crown record for every longitudinal position.
    const bool use_fitted = !fitted.empty();
    if (use_fitted && fitted.size() != map.width)
        throw std::invalid_argument(
            "Fitted crown extraction requires local crown data "
            "for every longitudinal position"
        );

    // ensure the bandwidth is positive
    if (!std::isfinite(settings.band_width_mm) || settings.band_width_mm <= 0.0)
        throw std::invalid_argument("band width must be positive and finite");
    // ensure the min_valid fraction is between 0 and 1 inclusive and is finite.
    if (!std::isfinite(settings.min_valid_fraction) || settings.min_valid_fraction < 0.0 || settings.min_valid_fraction > 1.0)
        throw std::invalid_argument("minimum valid fraction of samples must be finite and within [0, 1]");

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
        // (7.3) Alternate Extraction: fitted crown
        if (settings.alternate_crown_extraction &&
            fitted[i].peak &&
            std::isfinite(fitted[i].peak->z_mm)) {
            result.raw_elevation_mm.push_back(fitted[i].peak->z_mm);
            new_valid_count++;
            continue;
        }
        scratch.clear();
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