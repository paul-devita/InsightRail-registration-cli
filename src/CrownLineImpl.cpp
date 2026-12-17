// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLineImpl.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <vector>

#include <eigen3/Eigen/Core>
#include <Eigen/QR>

#include "IRImageProcessingDefaults.h"

using namespace CrownLine;

static double medianOfVector(std::vector<double>& v) {
    // calculate the median using the scratch vector and std::nth_element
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
            result.push_back(std::nan(""));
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

    // confirm there are at least min_fit_samples samples within the selected row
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