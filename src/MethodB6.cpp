// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <memory>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <algorithm>

#include <MethodB6.hpp>

namespace MethodB6 {
    namespace detail {
        double medianOf(const std::span<double>& v) noexcept {
            // return NaN on empty input
            if (v.empty())
                return std::numeric_limits<double>::quiet_NaN();

            const size_t n = v.size();
            const auto middle = static_cast<ptrdiff_t>(n / 2);
            std::ranges::nth_element(
                v.begin(),
                v.begin() + middle,
                v.end()
            );

            double median = v[middle];
            // if the number of supplied samples is even, find the maximum within [0, mid) and average them
            if (n % 2 == 0) {
                const double lower = *std::ranges::max_element(
                    v.begin(),
                    v.begin() + middle
                );
                median = std::midpoint(median, lower);
            }

            return median;
        }

        HuberResult huberRegression(
            const std::span<const double> T,
            const std::span<const double> q,
            const double a_0,
            const double s_0,
            const HuberSettings& settings
        ) {
            // validate the settings
            if (settings.irls_iterations == 0)
                throw std::invalid_argument("IRLS iterations must be nonzero");
            if (!std::isfinite(settings.huber_threshold) || settings.huber_threshold <= 0.0)
                throw std::invalid_argument("huber threshold must be finite and strictly positive");
            // validate the source vectors
            if (T.size() != q.size())
                throw std::invalid_argument("sources of unequal sizes for huber regression");
            if (T.empty())
                throw std::invalid_argument("sources empty for huber regression");
            // validate initial values
            if (!std::isfinite(a_0) || !std::isfinite(s_0))
                throw std::invalid_argument("initial regression values must be finite");

            const size_t n = T.size();

            double a = a_0;
            double s = s_0;

            // workspace buffer size
            const size_t buffer_size = 2 * n;
            // workspace-backing buffer
            const auto buffer = std::make_unique_for_overwrite<double[]>(buffer_size);
            // total working memory
            const std::span<double> workspace{buffer.get(), buffer_size};
            // residuals buffer
            const std::span<double> residuals = workspace.first(n);
            // scratch buffer
            const std::span<double> scratch = workspace.last(n);

            for (size_t k = 0; k < settings.irls_iterations; k++) {
                // calculate residuals
                for (size_t i = 0; i < n; i++)
                    residuals[i] = scratch[i] = q[i] - std::fma(s, T[i], a);
                // calculate median residual
                const double r_med = medianOf(scratch);

                // calculate absolute deviations
                for (size_t i = 0; i < n; i++)
                    scratch[i] = std::abs(r_med - residuals[i]);
                // calculate median absolute deviation
                const double mad = medianOf(scratch);

                // calculate huber threshold
                const double sigma_hat = (std::max)(
                    1.4826 * mad,
                    std::numeric_limits<double>::epsilon()
                );
                const double huber_threshold = settings.huber_threshold * sigma_hat;

                // scratch buffer becomes huber weights buffer
                const std::span<double>& w = scratch;
                // weighted mean temperature
                double T_bar = 0.0;
                // weighted mean modal coordinate
                double q_bar = 0.0;
                // sum of huber weights
                double w_sum = 0.0;
                // calculate each huber weight and calculate weighted mean
                // temperatures and weighted mean modal coordinate
                for (size_t i = 0; i < n; i++) {
                    // calculate huber weights
                    const double r_abs_i = std::abs(residuals[i]);
                    w[i] = r_abs_i > huber_threshold
                        ? huber_threshold / r_abs_i
                        : 1.0;
                    // accumulate weighted sums
                    T_bar = std::fma(w[i], T[i], T_bar);
                    q_bar = std::fma(w[i], q[i], q_bar);
                    w_sum += w[i];
                }

                // ensure all sums are finite
                if (!std::isfinite(w_sum))
                    throw std::range_error("sum of huber weights is nonfinite");
                if (!std::isfinite(T_bar))
                    throw std::range_error("sum of temperatures is nonfinite");
                if (!std::isfinite(q_bar))
                    throw std::range_error("sum of modal coordinates is nonfinite");
                // ensure the sum of huber weights is nonzero
                if (std::abs(w_sum) <= std::numeric_limits<double>::epsilon())
                    throw std::domain_error("sum of huber weights is zero; residuals vastly exceed threshold");

                T_bar /= w_sum;
                q_bar /= w_sum;

                // calculate s
                double numerator = 0.0;
                double denominator = 0.0;
                for (size_t i = 0; i < n; i++) {
                    const double T_centered_i = T[i] - T_bar;
                    const double q_centered_i = q[i] - q_bar;

                    numerator = std::fma(
                        T_centered_i * q_centered_i,
                        w[i],
                        numerator
                    );
                    denominator = std::fma(
                        T_centered_i * T_centered_i,
                        w[i],
                        denominator
                    );
                }

                // ensure that both operands are finite
                if (!std::isfinite(numerator))
                    throw std::range_error("weighted temperature modal coordinate product sum is nonfinite");
                if (!std::isfinite(denominator))
                    throw std::range_error("weighted temperature squared sum is nonfinite");
                // ensure that the denominator is nonzero
                if (denominator <= std::numeric_limits<double>::epsilon())
                    throw std::domain_error("insufficient weighted temperature variation");

                const double s_k = numerator / denominator;
                if (!std::isfinite(s_k))
                    throw std::range_error("calculated s_k value nonfinite");

                // calculate a = q_bar - s * T_bar
                const double a_k = std::fma(-s_k, T_bar, q_bar);
                if (!std::isfinite(a_k))
                    throw std::range_error("calculated a_k value nonfinite");

                // check for convergence
                const double s_delta = std::abs(s_k - s);
                const double a_delta = std::abs(a_k - a);
                if (!std::isfinite(s_delta) || !std::isfinite(a_delta))
                    throw std::range_error("calculated iterative deltas nonfinite");

                const bool s_converged = s_delta <= settings.s_convergence_threshold;
                const bool a_converged = a_delta <= settings.a_convergence_threshold;

                // update slope and intercept
                a = a_k;
                s = s_k;

                // return result on successful convergence
                if (s_converged && a_converged)
                    return { .a = a, .s = s };
            }
            // throw an exception should the regression fail to converge
            throw std::runtime_error("huber regression failed to converge");
        }
    }

    double temperatureOnlyThermalMode(
        const std::vector<std::span<const double>>& profiles,
        const std::span<const double> tor_temps,
        const std::span<const double> web_temps,
        const ModelASettings& settings,
        const bool generate_report
    ) {
        // temperature sample and profile count
        const size_t n = tor_temps.size();
        // temperature sample and profile count, expressed as a double
        const auto n_double = static_cast<double>(n);
        // ensure that the amount of temperature samples are the same
        if (tor_temps.size() != web_temps.size())
            throw std::invalid_argument("temperature sample counts differ between tor and web");
        // ensure that the amount of longitudinal profiles equals the amount of temperatures
        if (profiles.size() != n)
            throw std::invalid_argument("profile count and temperature sample count differ");
        //ensure n is nonzero
        if (n == 0)
            throw std::invalid_argument("sample count must be nonzero");

        // longitudinal samples per profile
        const size_t m = profiles.front().size();
        // ensure every profile has the same size
        for (const std::span<const double>& p : profiles)
            if (p.size() != m)
                throw std::invalid_argument("profile sample counts must be equal");
        // ensure the profile size is nonzero
        if (m == 0)
            throw std::invalid_argument("profile sample count must be nonzero");

        // allocate working memory
        if (constexpr size_t max_doubles =
                std::numeric_limits<size_t>::max() / sizeof(double);
            m > max_doubles || n > (max_doubles - m) / 2)
            throw std::length_error("working buffer size overflow");

        const size_t buffer_size = 2 * n + m;
        const auto buffer = std::make_unique_for_overwrite<double[]>(buffer_size);
        const std::span<double> workspace{buffer.get(), buffer_size};

        // temperature buffer
        const std::span<double> T = workspace.first(n);
        // modal coordinate buffer
        const std::span<double> q = workspace.subspan(n, n);
        // thermal sensitivity buffer, initialized to 0
        const std::span<double> beta = workspace.last(m);
        std::ranges::fill(beta.begin(), beta.end(), 0.0);

        // sum of T values
        double T_sum = 0.0;
        // verification and calculation of temperature vectors in a single pass
        for (size_t i = 0; i < n; i++) {
            const double& tor_i = tor_temps[i];
            const double& web_i = web_temps[i];

            // ensure the ith tor or web temp is finite
            if (!std::isfinite(tor_i) || !std::isfinite(web_i))
                throw std::invalid_argument("temperature samples must be finite");

            // populate the temperature vector and add to the sum
            T_sum += T[i] = std::midpoint(tor_i, web_i);
        }

        // calculate the mean temperature, also check for overflow
        if (!std::isfinite(T_sum))
            throw std::range_error("centered temperature sum value is nonfinite");
        const double T_bar = T_sum / n_double;
        if (!std::isfinite(T_bar))
            throw std::range_error("centered temperature mean is nonfinite");

        // find the acquisition whose temperature is closest to the mean
        size_t ref_index = 0;
        double min_difference = std::abs(T.front() - T_bar);
        for (size_t i = 1; i < n; i++)
            if (const double difference = std::abs(T[i] - T_bar); difference < min_difference) {
                min_difference = difference;
                ref_index = i;
            }
        // profile to reduce common elevation offset
        const std::span<const double> ref = profiles[ref_index];

        // mean centered temperature squared sum, to be accumulated
        double theta_squared_sum = 0.0;
        // for each profile, accumulate the corresponding values in beta
        for (size_t i = 0; i < n; i++) {
            const std::span<const double>& profile = profiles[i];
            const double theta_i = T[i] - T_bar;

            // each acquisition contributes once to the shared theta squared sum denominator
            theta_squared_sum = std::fma(theta_i, theta_i, theta_squared_sum);

            // accumulate the contribution of this profile at every longitudinal coordinate
            for (size_t j = 0; j < m; j++) {
                const double z_ij = profile[j];
                // ensure every height is finite
                if (!std::isfinite(z_ij))
                    throw std::invalid_argument("height samples must be finite");

                // subtract the common height reference to reduce cancellation
                const double dz = z_ij - ref[j];
                // accumulate beta
                beta[j] = std::fma(theta_i, dz, beta[j]);
            }
        }

        // validate the accumulated theta squared
        if (!std::isfinite(theta_squared_sum))
            throw std::range_error("mean centered temperature squared sum overflow");
        if (theta_squared_sum <= std::numeric_limits<double>::epsilon())
            throw std::domain_error("insufficient temperature variation");

        // beta squared sum for norm calculation
        double beta_squared_sum = 0.0;
        // convert and validate accumulated numerators
        for (double& beta_j : beta) {
            // ensure accumulated thermal sensitivity sum is finite
            if (!std::isfinite(beta_j))
                throw std::range_error("mean centered temperature height sum overflow");
            // calculate the jth thermal sensitivity
            beta_j /= theta_squared_sum;
            // ensure the calculated value is finite
            if (!std::isfinite(beta_j))
                throw std::range_error("thermal deformation sensitivity value is nonfinite");
            // accumulate beta squared
            beta_squared_sum = std::fma(beta_j, beta_j, beta_squared_sum);
        }

        // calculated thermal mode for normalization
        const double A = std::sqrt(beta_squared_sum);

        // validate the thermal mode
        if (!std::isfinite(A))
            throw std::range_error("thermal sensitivity norm is nonfinite");
        if (A <= std::numeric_limits<double>::epsilon())
            throw std::domain_error("thermal mode is not identifiable");

        // phi becomes alias for beta
        const std::span<double>& phi = beta;
        // normalize thermal sensitivity vector in place
        for (double& phi_j : phi)
            phi_j /= A;

        // perform modal projection
        double q_sum = 0.0;
        for (size_t i = 0; i < n; i++) {
            const std::span<const double>& profile = profiles[i];
            double q_i = 0.0;
            // project the measured profile onto the normalized thermal mode
            for (size_t j = 0; j < m; j++)
                q_i = std::fma(profile[j], phi[j], q_i);
            // validate modal coordinate
            if (!std::isfinite(q_i))
                throw std::range_error("modal coordinate is nonfinite");
            q[i] = q_i;
            q_sum += q_i;
        }

        // mean modal coordinate is also the projection of the mean geometry
        const double q_c = q_sum / n_double;
        if (!std::isfinite(q_c))
            throw std::range_error("mean temperature modal coordinate is nonfinite");

        const double s_0 = A;
        const double a_0 = std::fma(-A, T_bar, q_c);

        // perform robust huber regression
        const auto [a, s] = detail::huberRegression(
            T, q, a_0, s_0,
            settings.huber_settings
        );

        // record the intercept
        if (!std::isfinite(a) || !std::isfinite(s))
            throw std::range_error("regression coefficients are nonfinite");
        if (std::abs(s) <= settings.minimum_slope)
            throw std::domain_error("temperature intercept is not identifiable");

        const double T_0 = -a / s;
        if (!std::isfinite(T_0))
            throw std::range_error("temperature intercept is nonfinite");

        return T_0;
    }

    double thermalGradientDecomposition(
        const std::vector<std::span<const double>>& profiles,
        const std::span<const double> tor_temps,
        const std::span<const double> web_temps,
        const ModelBSettings& settings,
        const bool generate_report
    ) {
        // verify Method B settings
        if (!std::isfinite(settings.reference_gradient))
            throw std::invalid_argument("reference gradient must be finite");
        if (!std::isfinite(settings.minimum_normalized_determinant))
            throw std::invalid_argument("minimum normalized determinant must be finite");
        if (!std::isfinite(settings.minimum_slope))
            throw std::invalid_argument("minimum slope must be finite");

        // temperature sample count
        const size_t n = tor_temps.size();
        // temperature sample count, expressed as a double
        const auto n_double = static_cast<double>(n);

        // ensure that the amount of temperature samples are the same
        if (tor_temps.size() != web_temps.size())
            throw std::invalid_argument("temperature sample counts differ between tor and web");
        // ensure that the amount of longitudinal profiles equals the amount of temperatures
        if (profiles.size() != n)
            throw std::invalid_argument("profile count and temperature sample count differ");
        //ensure n is nonzero
        if (n < 3)
            throw std::invalid_argument("Model B requires at least three acquisitions");

        // longitudinal samples per profile
        const size_t m = profiles.front().size();

        // ensure every profile has the same size
        for (const std::span<const double>& p : profiles)
            if (p.size() != m)
                throw std::invalid_argument("profile sample counts must be equal");
        // ensure the profile size is nonzero
        if (m == 0)
            throw std::invalid_argument("profile sample count must be nonzero");

        // allocate working memory
        if (constexpr size_t max_pairs =
                std::numeric_limits<size_t>::max() / sizeof(double) / 2;
            m > max_pairs || n > max_pairs - m)
            throw std::length_error("working buffer size overflow");

        // workspace buffer size
        const size_t buffer_size = 2 * n + 2 * m;
        // workspace-backing buffer
        const auto buffer = std::make_unique_for_overwrite<double[]>(buffer_size);
        // total working memory
        const std::span<double> workspace{buffer.get(), buffer_size};

        // temperature buffer, calculated via the average of every temperature
        const std::span<double> T = workspace.first(n);
        // temperature difference buffer
        const std::span<double> G = workspace.subspan(n, n);
        // conditional temperature sensitivity buffer, initialized to 0
        const std::span<double> beta = workspace.subspan(2 * n, m);
        std::ranges::fill(beta.begin(), beta.end(), 0.0);
        // conditional gradient sensitivity buffer, initialized to 0
        const std::span<double> delta = workspace.last(m);
        std::ranges::fill(delta.begin(), delta.end(), 0.0);

        // calculate sum of T and G values
        double T_sum = 0.0;
        double G_sum = 0.0;
        // verification and calculation of temperature vectors in a single pass
        for (size_t i = 0; i < n; i++) {
            const double& tor_i = tor_temps[i];
            const double& web_i = web_temps[i];
            // ensure the ith tor or web temp is finite
            if (!std::isfinite(tor_i) || !std::isfinite(web_i))
                throw std::invalid_argument("temperature samples must be finite");
            // populate the temperature vector and add to the sum
            T_sum += T[i] = std::midpoint(tor_i, web_i);
            G_sum += G[i] = tor_i - web_i;
        }

        // calculate mean T and G value
        if (!std::isfinite(T_sum))
            throw std::range_error("temperature sum is nonfinite");
        if (!std::isfinite(G_sum))
            throw std::range_error("temperature difference sum is nonfinite");
        const double T_bar = T_sum / n_double;
        const double G_bar = G_sum / n_double;

        // centered theta and gamma sums
        double S_TT = 0.0;
        double S_GG = 0.0;
        double S_TG = 0.0;
        // first calculate centered temps, then accumulate the appropriate sums
        for (size_t i = 0; i < n; i++) {
            const double theta_i = T[i] - T_bar;
            const double gamma_i = G[i] - G_bar;
            S_TT = std::fma(theta_i, theta_i, S_TT);
            S_GG = std::fma(gamma_i, gamma_i, S_GG);
            S_TG = std::fma(theta_i, gamma_i, S_TG);

            const std::span<const double>& profile = profiles[i];
            for (size_t j = 0; j < m; j++) {
                const double z_ij = profile[j];
                // this is the first pass of height values, so also validate them
                if (!std::isfinite(z_ij))
                    throw std::invalid_argument("height samples must be finite");
                // utilize beta and gamma buffers as intermediate storage
                beta[j] = std::fma(theta_i, z_ij, beta[j]);
                delta[j] = std::fma(gamma_i, z_ij, delta[j]);
            }
        }
        // verify finiteness of sums
        if (!std::isfinite(S_TT))
            throw std::range_error("theta squared sum is nonfinite");
        if (!std::isfinite(S_GG))
            throw std::range_error("gamma squared sum is nonfinite");
        if (!std::isfinite(S_TG))
            throw std::range_error("theta gamma product sum is nonfinite");

        // calculate determinant
        const double D_scale = S_TT * S_GG;
        const double D = std::fma(-S_TG, S_TG, D_scale);
        if (!std::isfinite(D))
            throw std::range_error("determinant is nonfinite");
        if (D <= settings.minimum_normalized_determinant * D_scale)
            throw std::domain_error("temperature and gradient predictors are too strongly correlated");
        // pre-calculate the inverse of the determinant
        const double D_inv = 1.0 / D;
        if (!std::isfinite(D_inv))
            throw std::range_error("inverse of determinant is nonfinite");

        // final temperature pass, validating sums, dividing by appropriate scalars
        // and accumulating beta squared sum
        double beta_squared_sum = 0.0;
        for (size_t j = 0; j < m; j++) {
            // only need to copy one value
            const double S_Tz_j = beta[j];
            const double& S_Gz_j = delta[j];
            // validate the sums
            if (!std::isfinite(S_Tz_j))
                throw std::range_error("temperature height product sum is nonfinite");
            if (!std::isfinite(S_Gz_j))
                throw std::range_error("temperature difference height product sum is nonfinite");
            // populate beta and gamme values
            beta[j] = (S_GG * S_Tz_j - S_TG * S_Gz_j) * D_inv;
            delta[j] = (S_TT * S_Gz_j - S_TG * S_Tz_j) * D_inv;
            // validate the values
            if (!std::isfinite(beta[j]))
                throw std::range_error("conditional temperature sensitivity value nonfinite");
            if (!std::isfinite(delta[j]))
                throw std::range_error("conditional gradient sensitivity value nonfinite");
            // accumulate beta squared
            beta_squared_sum = std::fma(beta[j], beta[j], beta_squared_sum);
        }

        // validate beta squared sum
        if (!std::isfinite(beta_squared_sum))
            throw std::range_error("squared conditional temperature sensitivity sum is nonfinite");
        const double A = std::sqrt(beta_squared_sum);
        if (!std::isfinite(A))
            throw std::range_error("thermal sensitivity norm is nonfinite");
        if (A <= std::numeric_limits<double>::epsilon())
            throw std::domain_error("thermal mode is not identifiable");

        // normalized temperature mode, phi becomes an alias for beta
        const std::span<double>& phi = beta;
        // projected gradient sensitivity represents how much the modal
        // coordinate changes for each degree of TOR-web temp difference
        double C = 0.0;
        // calculate C and phi in a single pass
        for (size_t j = 0; j < m; j++) {
            phi[j] = beta[j] / A;
            C = std::fma(delta[j], phi[j], C);
        }
        // varify C_B sum
        if (!std::isfinite(C))
            throw std::range_error("projected gradient sensitivity is nonfinite");

        // projection of the adjusted geometry onto the thermal mode
        // q becomes an alias for the buffer originally backing G
        const std::span<double>& q = G;
        // sum of gradient-adjusted modal coordinates
        double q_sum = 0.0;
        for (size_t i = 0; i < n; i++) {
            const std::span<const double>& profile = profiles[i];
            // negate the difference to optimize for fma
            const double G_diff = settings.reference_gradient - G[i];
            // ith modal coordinate value
            double q_i = 0.0;
            // project the measured profile onto the thermal mode
            for (size_t j = 0; j < m; j++)
                q_i = std::fma(profile[j], phi[j], q_i);
            // adjust the modal coordinate to the reference gradient
            q_i = std::fma(C, G_diff, q_i);
            // verify the model coordinate
            if (!std::isfinite(q_i))
                throw std::range_error("adjusted modal coordinate is nonfinite");
            // save the result to the buffer and accumulate the sum
            q_sum += q[i] = q_i;
        }
        // verify the accumulated gradient-adjusted modal coordinates
        if (!std::isfinite(q_sum))
            throw std::range_error("modal coordinate sum is nonfinite");
        // mean gradient-adjusted modal coordinate
        const double q_bar = q_sum / n_double;

        // Huber initialization and regression
        const double s_0 = A;
        const double a_0 = std::fma(-A, T_bar, q_bar);
        const auto [a, s] = detail::huberRegression(
            T, q, a_0, s_0,
            settings.huber_settings
        );

        // verify regression results
        if (!std::isfinite(a) || !std::isfinite(s))
            throw std::range_error("regression coefficients are nonfinite");
        if (std::abs(s) <= settings.minimum_slope)
            throw std::domain_error("temperature intercept is not identifiable");

        // calculate and verify the temperature intercept
        const double T_0 = -a / s;
        if (!std::isfinite(T_0))
            throw std::range_error("temperature intercept is nonfinite");

        return T_0;
    }
}