#include <IRRegistration.h>
#include <IRRegistrationImpl.h>
#include <TiffOperations.h>

#include <eigen3/Eigen/Core>
#include <Eigen/Eigenvalues>

#include <open3d/Open3D.h>

#include <memory>
#include <numbers>
#include <vector>
#include <thread>


using namespace IRTools::ImageProcessing;

// types to improve readability and reduce verboseness
typedef std::shared_ptr<geo::PointCloud> PointCloudSP;
typedef Eigen::Matrix4d Mat4d;
typedef geo::KDTreeSearchParamHybrid KDSearchParam;

namespace {
    struct RegistrationLjs8PointCloud {
        detail::PointCloud cloud;
        uint32_t width;
        uint32_t height;
    };

    struct RegistrationVoxelLevels {
        std::vector<PointCloudSP> source_levels;
        std::vector<PointCloudSP> reference_levels;
    };

}

/**
 * @brief Checks every setting value
 *
 * @param[in] settings The settings to be checked and verified
 *
 * @exception RegistrationSettingsError Thrown when settings are invalid in any way,
 * which includes but is not limited to non-finite/NaN values, values outside a given range, missing values.
 * */
static void verifyRegistrationSettings(const RegistrationSettings& settings);

/**
 * @brief Generates voxel-downsampled source and reference point clouds
 *        with estimated normals for multi-scale registration.
 *
 * @details Generates a pair of downsampled point clouds for each
 *          configured registration level using its specified voxel size.
 *          Surface normals are estimated for each downsampled point cloud
 *          using a hybrid nearest-neighbor search, with a search radius
 *          proportional to the voxel size and a maximum of 30 neighbors.
 *
 *          Source and reference point cloud processing is performed
 *          concurrently using separate worker threads at each voxel
 *          level. Both threads are joined before proceeding to the next
 *          level, and their success flags are checked to ensure that
 *          processing completed successfully.
 *
 *          The generated point clouds are stored as shared pointers to
 *          avoid unnecessary copying of point cloud data. The ordering
 *          of the generated point clouds corresponds to the ordering of
 *          the configured registration levels.
 *
 * @param[in] source_pc Original source point cloud to be downsampled.
 * @param[in] reference_pc Original reference point cloud to be downsampled.
 * @param[in] settings Registration settings specifying the voxel size
 *                     at each registration level and the radius factor
 *                     used during normal estimation.
 *
 * @return RegistrationVoxelLevels containing corresponding vectors of
 *         downsampled source and reference point clouds with estimated
 *         surface normals.
 *
 * @throws RegistrationDownsamplingError If allocation of the voxel level
 *         vectors fails, or if voxel downsampling or normal estimation
 *         fails for either point cloud at any registration level.
 * @throws std::system_error If worker thread creation or joining fails,
 *         provided the exception can propagate safely.
 *
 * @pre All configured voxel sizes must be positive.
 * @pre The normal radius factor must be positive.
 *
 * @note The original source and reference point clouds are not modified.
 * @note The normal estimation search radius is calculated as the product
 *       of the current voxel size and settings.normal_radius_factor.
 * @note Registration levels are processed sequentially, while source
 *       and reference processing within each level occurs concurrently.
 */
[[nodiscard]] static RegistrationVoxelLevels generateVoxelLevels(const detail::PointCloud& source_pc, const detail::PointCloud& reference_pc, const RegistrationSettings& settings);

/**
 * @brief Utilizes Iterative Closest Point (ICP) to align two point clouds. Iterates from smaller, more downsampled point
 * clouds to larger, higher-resolution point clouds, improving the transformation estimate at each level.
 *
 * @param t Starting 4x4 transformation matrix.
 * @param src_levels Vector of downsampled source point clouds.
 * @param ref_levels Vector of downsampled reference point clouds.
 * @param settings Settings utilized during the transformation.
 *
 * @exception RegistrationICPError Thrown when the ICP result fails validation.
 * @exception RegistrationCheckICPFailure Thrown when a failure occurs when checking the ICP transformation result.
 *
 * @return An Eigen::Matrix4d representing the new estimated transform as a result of ICP.
 */
[[nodiscard]] static Mat4d refineTransformICP(const Mat4d& t, const std::vector<PointCloudSP>& src_levels, const std::vector<PointCloudSP>& ref_levels, const RegistrationSettings& settings);

/**
 * @brief Estimates a global rigid transformation using feature-based RANSAC.
 *
 * @details Downsamples both point clouds, estimates and orients their normals, computes
 * FPFH features, and uses RANSAC to estimate a transformation from the source
 * coordinate frame to the target coordinate frame.
 *
 * @param[in] source Source point cloud.
 * @param[in] target Target point cloud.
 * @param[in] settings Registration settings. This function uses
 * @c global_voxel_size, @c random_seed, @c ransac_iterations, and
 * @c ransac_confidence.
 *
 * @return The estimated 4 × 4 source-to-target transformation matrix.
 *
 * @throws RegistrationRANSACError If RANSAC finds fewer than three
 * correspondences.
 * @throws std::exception Exceptions raised by the Open3D operations used for
 * downsampling, normal estimation, feature computation, or registration may
 * propagate to the caller.
 *
 * @note The input clouds are not modified; processing uses downsampled copies.
 * @note Seeding Open3D's random generator may affect other operations using it.
 */
[[nodiscard]] static Mat4d globalTransformRANSAC(const PointCloudSP& source, const PointCloudSP& target, const RegistrationSettings& settings);

/**
 * @brief Verifies the transformation generated via ICP, throwing exceptions to indicate that the transformation does not meet the standards/thresholds specified in settings
 *
 * @param transform Transform generated during ICP that will be verified.
 * @param source Source point cloud used to generate the transform.
 * @param reference Reference point cloud used to generate the transform.
 * @param settings Settings that dictate the metrics/thresholds at which the transformation will be verified.
 *
 * @exception RegistrationICPError Thrown when the ICP result fails validation.
 * @exception RegistrationCheckICPFailure Thrown when a failure occurs when checking the ICP transformation result.
 */
static void checkIcpTransform(const Mat4d& transform, const PointCloudSP& source, const PointCloudSP& reference, const RegistrationSettings& settings);

/**
 * @brief Compute the median z-coordinate by rearranging a point cloud in place.
 *
 * @param[in,out] pc Cloud whose point order may change. Every populated normal,
 * color, and covariance array is permuted together with the points.
 *
 * @return The middle z-coordinate for an odd point count, or the midpoint of
 * the two middle z-coordinates for an even point count.
 *
 * @throws std::runtime_error If the cloud contains no points.
 * @throws std::invalid_argument If an attribute array is nonempty but has a
 * different length from points_, or if any point has a non-finite z-coordinate.
 *
 * @pre The caller has exclusive access to the cloud during this operation.
 *
 * @note Validation finishes before any reordering. External index mappings
 * and external attribute arrays are not updated by this function.
 * @note Uses O(1) auxiliary storage and no dynamic allocations on valid input.
 * Median-of-three, three-way quickselect handles the usual case; a depth-limited
 * in-place heapsort fallback bounds worst-case work to O(n log n). The cloud
 * is partitioned around the upper median, not necessarily fully sorted.
 */
[[nodiscard]] static double pointCloudMedian(open3d::geometry::PointCloud& pc);

/**
 * @brief Regrids a source height point cloud into a registered, regularly
 *        spaced height grid using the provided transformation matrix.
 *
 * @details Reconstructs the original source height grid and its validity
 *          bitmap from the source point cloud. Each destination grid
 *          coordinate is then inversely mapped into the source coordinate
 *          space using an iterative height estimation procedure that
 *          accounts for the contribution of the source height to the
 *          transformed XY coordinates.
 *
 *          The source point cloud's median height is used as the initial
 *          height estimate and as the fallback value during bilinear
 *          interpolation. Iteration continues until the estimated source
 *          coordinates converge within a specified pixel-space tolerance
 *          or the maximum number of iterations is reached.
 *
 *          A destination pixel is considered valid only if its estimated
 *          source coordinates are within the source grid, the interpolation
 *          has sufficient valid source pixel support, and the iterative
 *          estimation has converged. Valid sampled heights are transformed
 *          into the destination coordinate space and stored in the result.
 *
 *          Optionally, the corresponding physical source XY coordinates
 *          are retained for each valid destination pixel, allowing
 *          auxiliary data associated with the source grid to be regridded
 *          using the same coordinate mapping.
 *
 * @param[in,out] source Source height point cloud to be regridded. The
 *                       ordering of its points may be modified during
 *                       median height calculation.
 * @param[in] transform 4x4 transformation matrix mapping the source
 *                      coordinate space into the destination coordinate
 *                      space.
 * @param[in] grid_spec Grid specification defining the dimensions and
 *                      physical pixel spacing of both the reconstructed
 *                      source grid and the destination grid.
 * @param[in] save_regrid_coords Whether to allocate and retain the physical
 *                               source XY coordinates corresponding to
 *                               each valid destination pixel.
 *
 * @return RegistrationResult containing the registered height buffer,
 *         validity bitmap, grid dimensions, and optionally the source
 *         regridding coordinates.
 *
 * @throws RegistrationRegridError If allocation of the required buffers
 *         fails, a source coordinate lies outside the specified grid,
 *         duplicate source grid coordinates are encountered, or the XY
 *         component of the rotation matrix is singular or nearly singular.
 *
 * @pre The source point cloud must be non-empty.
 * @pre The grid dimensions and pixel spacings must be positive.
 * @pre The source points must correspond to unique coordinates within
 *      the specified source grid.
 *
 * @note Regridding coordinates are stored in physical units rather than
 *       fractional pixel indices.
 * @note Height values and regridding coordinates must only be used at
 *       indices marked as valid in the returned validity bitmap.
 * @note Failure to converge for an individual destination pixel does not
 *       result in an exception; the pixel is instead left invalid.
 *
 * @see pointCloudMedian
 * @see bilinearInterpolation
 */
[[nodiscard]] static detail::RegistrationResult regridData(detail::PointCloud& source, const Mat4d& transform, const detail::RegistrationGridSpec& grid_spec, bool save_regrid_coords);

detail::RegistrationResult detail::registerSingleCloud(
    PointCloud &source_pc,
    const PointCloud &reference_pc,
    const RegistrationGridSpec &grid_spec,
    const RegistrationSettings &settings,
    const bool save_regrid_coords
) {
    // first verify settings
    verifyRegistrationSettings(settings);

    // generate the downsampled levels
    const auto [source_levels, reference_levels] = generateVoxelLevels(source_pc, reference_pc, settings);

    // generate transformation matrix
    Mat4d transform;

    switch (settings.global_mode) {
        case RGM_OFF: // no RANSAC, exceptions just ripple up to the caller
            DEBUG_LOG("REG: running ICP with global mode: OFF");
            try {
                transform = refineTransformICP(Eigen::Matrix4d::Identity(), source_levels, reference_levels, settings);
            }
            catch (std::exception& e) {
                // report the error
                std::cerr << "ICP ERROR: " << e.what() << std::endl;

                // let the error ripple up
                throw e;
            }
            break;
        case RGM_ALWAYS: // RANSAC before ICP, exceptions just ripple up to the caller
            // perform RANSAC registration
            DEBUG_LOG("REG: running RANSAC with global mode: ALWAYS");
            transform = globalTransformRANSAC(source_levels.at(0), reference_levels.at(0), settings);

            // use RANSAC registration as starting point for ICP
            DEBUG_LOG("REG: running ICP with global mode: ALWAYS");
            transform = refineTransformICP(transform, source_levels, reference_levels, settings);

            break;
        case RGM_ON_FAILURE: // RANSAC only when ICP fails
            // try to perform ICP registration
            try {
                DEBUG_LOG("REG: running ICP with global mode: ON FAILURE");
                transform = refineTransformICP(Eigen::Matrix4d::Identity(), source_levels, reference_levels, settings);
            }
            catch (std::exception& e) {
                // report the errors
                std::cerr << "ICP ERROR: " << e.what() << std::endl;
                std::cout << "ICP failed: retrying with initial RANSAC transformation . . ." << std::endl;

                // perform RANSAC registration
                transform = globalTransformRANSAC(source_levels.at(0), reference_levels.at(0), settings);

                // use RANSAC registration as starting point for ICP
                transform = refineTransformICP(transform, source_levels, reference_levels, settings);
            }

            break;
        default:
            throw std::runtime_error("invalid global mode");
    }

    // regrid the data
    DEBUG_LOG("REG: starting regrid");
    return regridData(source_pc, transform, grid_spec, save_regrid_coords);
}

static void verifyRegistrationSettings(const RegistrationSettings& settings) {
    const auto& s = settings;

    // verify levels
    if (s.levels.empty())
        throw RegistrationSettingsError("no levels provided");
    for (size_t i = 0; i < s.levels.size(); i++) {
        const auto&[voxel_size, correspondence_distance, max_iterations] = s.levels.at(i);

        // verify voxel_size
        detail::verifyNegZeroFiniteNan(voxel_size, "voxel_size for level " + std::to_string(i));

        // verify correspondence_distance
        detail::verifyNegZeroFiniteNan(correspondence_distance, "correspondence_distance for level " + std::to_string(i));

        // verify max_iterations
        if (max_iterations == 0)
            throw RegistrationSettingsError("invalid zero max iterations for level " + std::to_string(i));
    }

    // verify relative_fitness
    if (s.relative_fitness < 0.0)
        throw RegistrationSettingsError("invalid relative_fitness value (must be non-negative)");
    IRTOOLS_IP_VERIFY_FINITE(s.relative_fitness, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(s.relative_fitness, RegistrationSettingsError);

    // verify relative_rmse
    if (s.relative_rmse < 0.0)
        throw RegistrationSettingsError("invalid relative_fitness value (must be non-negative)");
    IRTOOLS_IP_VERIFY_FINITE(s.relative_rmse, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(s.relative_rmse, RegistrationSettingsError);

    // verify normal_radius_factor
    detail::verifyNegZeroFiniteNan(s.normal_radius_factor, "normal_radius_factor");

    // verify robust_scale if it exists
    if (s.robust_scale != std::nullopt)
        detail::verifyNegZeroFiniteNan(s.robust_scale.value(), "robust_scale");

    // verify global_voxel_size
    detail::verifyNegZeroFiniteNan(s.global_voxel_size, "global_voxel_size");

    // verify ransac_confidence
    if (s.ransac_confidence <= 0.0 || s.ransac_confidence > 1.0)
        throw RegistrationSettingsError("ransac confidence must be greater than zero and at most 1");
    IRTOOLS_IP_VERIFY_FINITE(s.ransac_confidence, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(s.ransac_confidence, RegistrationSettingsError);

    // verify min_fitness
    if (s.min_fitness <= 0.0 || s.min_fitness >= 1.0)
        throw RegistrationSettingsError("invalid min_fitness value (must be strictly between 0 and 1)");
    IRTOOLS_IP_VERIFY_FINITE(s.min_fitness, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(s.min_fitness, RegistrationSettingsError);

    // verify max_plane_rmse
    detail::verifyNegZeroFiniteNan(s.max_plane_rmse, "max_plane_rmse");

    // verify max_center_shift
    detail::verifyNegZeroFiniteNan(s.max_center_shift, "max_center_shift");

    // verify max_rotation_deg
    detail::verifyNegZeroFiniteNan(s.max_rotation_deg, "max_rotation_deg");

    // verify min_constraint_ratio
    if (s.min_constraint_ratio <= 0.0 || s.min_constraint_ratio >= 1.0)
        throw RegistrationSettingsError("invalid min_constraint_ratio value (must be strictly between 0 and 1)");
    IRTOOLS_IP_VERIFY_FINITE(s.min_constraint_ratio, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(s.min_constraint_ratio, RegistrationSettingsError);

    // verify global mode
    if (s.global_mode < 0 || s.global_mode >= RGM_COUNT)
        throw RegistrationSettingsError("invalid global mode");

    // verify interpolation mode
    if (s.interpolation_mode < 0 || s.interpolation_mode >= RIM_COUNT)
        throw RegistrationSettingsError("invalid interpolation mode");
}

static RegistrationVoxelLevels generateVoxelLevels(const detail::PointCloud& source_pc, const detail::PointCloud& reference_pc, const RegistrationSettings& settings) {
    // must be a vector of shared_ptr, prevents unnecessary copying of point cloud data
    RegistrationVoxelLevels result;

    // process voxel levels for registration
    const size_t voxel_count = settings.levels.size();

    // reserve space for the point clouds, use resize to ensure the vector size is actually changed
    try {
        result.source_levels.resize(voxel_count);
        result.reference_levels.resize(voxel_count);
    }
    catch (const std::exception& e) {
        throw RegistrationDownsamplingError("DOWNSAMPLE ERROR: failed to allocate levels list: " + std::string(e.what()));
    }

    // function for a thread to execute, updates the ith element in either levels list
    const auto processLevel = [](std::vector<PointCloudSP>& dest, const size_t i, const float voxel, const float radius_factor, const detail::PointCloud& original_cloud,
        const uint32_t neighbors, const bool is_ref, bool& success) -> void {
        DEBUG_LOG("REG: estimating normals for " << (is_ref ? "reference" : "source") << " level " << i << " at voxel scale " << voxel);

        try {
            // calculate the downsampled point cloud
            const PointCloudSP downsampled = original_cloud.VoxelDownSample(voxel);

            // estimate the normals for the downsampled point cloud
            downsampled->EstimateNormals(KDSearchParam(voxel * radius_factor, static_cast<int>(neighbors)), true);

            // set the designated index in the list to be the updated point cloud
            dest.at(i) = downsampled;
        }
        // if anything fails, catch gracefully instead of causing an std::terminate call
        catch (...) {
            success = false;
            return;
        }

        // set success to true to indicate that the process completed
        success = true;
    };

    // for each voxel size, generate a point cloud and add it to the list, in order
    for (size_t i = 0; i < voxel_count; i++) {
        // maximum number of neighbors to sample for normal estimation
        constexpr uint32_t MAX_NN_NORMALS = 30;

        // the voxel size at this level
        const double voxel = settings.levels.at(i).voxel_size;

        bool source_success, reference_success;

        // spawn thread for processing the source point cloud at the current voxel level
        DEBUG_LOG("REG: spawning thread to process source level " << i << " with voxel scale " << voxel);
        std::jthread source_thread( // use jthread since they join on destruction
            processLevel,
            std::ref(result.source_levels),
            i,
            voxel,
            settings.normal_radius_factor,
            std::cref(source_pc),
            MAX_NN_NORMALS,
            false,
            std::ref(source_success)
        );
        // spawn thread for processing the reference point cloud at the current voxel level
        DEBUG_LOG("REG: spawning thread to process reference level " << i << " with voxel scale " << voxel);
        std::jthread reference_thread(
            processLevel,
            std::ref(result.reference_levels),
            i,
            voxel,
            settings.normal_radius_factor,
            std::cref(reference_pc),
            MAX_NN_NORMALS,
            true,
            std::ref(reference_success)
        );

        // join the worker threads
        if (source_thread.joinable())
            source_thread.join();
        if (reference_thread.joinable())
            reference_thread.join();
        DEBUG_LOG("REG: joined threads for level " << i);

        if (!source_success) {
            throw RegistrationDownsamplingError("DOWNSAMPLE: failed to downsample source for level " + std::to_string(i));
        }
        if (!reference_success) {
            throw RegistrationDownsamplingError("DOWNSAMPLE: failed to downsample reference for level " + std::to_string(i));
        }
    }

    return result;
}

static Mat4d refineTransformICP(const Mat4d& t, const std::vector<PointCloudSP>& src_levels, const std::vector<PointCloudSP>& ref_levels, const RegistrationSettings& settings) {
    // ensure that the two vectors are of equal length
    if (src_levels.size() != ref_levels.size()) {
        throw RegistrationICPError("invalid levels vectors");
    }

    // estimator to be utilized
    const auto estimator = settings.robust_scale != std::nullopt ?
        reg::TransformationEstimationPointToPlane(std::make_shared<reg::HuberLoss>(reg::HuberLoss(settings.robust_scale.value())))
        : reg::TransformationEstimationPointToPlane();
    DEBUG_LOG("ICP: estimator instantiated");

    // transform to be modified and refined
    Mat4d transform = t;

    // iterate over each level, refining the transformation with each iteration
    for (size_t i = 0; i < src_levels.size(); i++) {
        // correspondence distance
        const auto cd = settings.levels.at(i).correspondence_distance;

        // convergence criteria to be utilized
        const auto convergence_criteria = reg::ICPConvergenceCriteria(
            settings.relative_fitness,
            settings.relative_rmse,
            settings.levels.at(i).max_iterations
        );

        // source and target point cloud at this level
        const auto& source = *src_levels.at(i);
        const auto& reference = *ref_levels.at(i);

        // perform ICP to get transform
        DEBUG_LOG("ICP: running RegistrationICP for level " << i);
        const reg::RegistrationResult res = reg::RegistrationICP(
            source,
            reference,
            cd,
            transform,
            estimator,
            convergence_criteria
        );

        // update with the more refined transform
        transform = res.transformation_;
    }

    // check the ICP transform, will throw if the transform is ill-formed
    DEBUG_LOG("ICP: checking transform");
    checkIcpTransform(transform, src_levels.back(), ref_levels.back(), settings);

    // return the refined transform
    return transform;
}

static Mat4d globalTransformRANSAC(const PointCloudSP& source, const PointCloudSP& target, const RegistrationSettings& settings) {
    // type aliases to reduce verboseness
    typedef std::shared_ptr<reg::Feature> FeatureSP;

    // global voxel size for downsampling
    const float global_voxel_size = settings.global_voxel_size;

    // generate downsampled point clouds according to the global voxel size
    const PointCloudSP src_cloud = source->VoxelDownSample(global_voxel_size);
    const PointCloudSP tgt_cloud = target->VoxelDownSample(global_voxel_size);

    // estimate the normals for each point cloud
    constexpr uint32_t MAX_NN_NORMALS = 30;
    constexpr double VOXEL_SCALE_NORMALS = 2;

    DEBUG_LOG("RANSAC: calculating normals");
    src_cloud->EstimateNormals(KDSearchParam(VOXEL_SCALE_NORMALS * global_voxel_size, MAX_NN_NORMALS));
    tgt_cloud->EstimateNormals(KDSearchParam(VOXEL_SCALE_NORMALS * global_voxel_size, MAX_NN_NORMALS));

    // orient the normals to point at the positive z-axis
    src_cloud->OrientNormalsToAlignWithDirection(Eigen::Vector3d::UnitZ());
    tgt_cloud->OrientNormalsToAlignWithDirection(Eigen::Vector3d::UnitZ());

    // compute features according to each cloud
    DEBUG_LOG("RANSAC: calculating FPFH features");
    constexpr uint32_t MAX_NN_FEATURES = 100;
    constexpr double VOXEL_SCALE_FEATURES = 5;

    const FeatureSP src_feature = reg::ComputeFPFHFeature(*src_cloud, KDSearchParam(VOXEL_SCALE_FEATURES * global_voxel_size, MAX_NN_FEATURES));
    const FeatureSP tgt_feature = reg::ComputeFPFHFeature(*tgt_cloud, KDSearchParam(VOXEL_SCALE_FEATURES * global_voxel_size, MAX_NN_FEATURES));

    // seed open3d random
    open3d::utility::random::Seed(settings.random_seed);

    // perform RANSAC registration
    typedef reg::TransformationEstimationPointToPoint EstimationPTP;
    typedef std::vector<std::reference_wrapper<const reg::CorrespondenceChecker>> Checkers;
    typedef reg::CorrespondenceCheckerBasedOnEdgeLength CCEdgeLength;
    typedef reg::CorrespondenceCheckerBasedOnDistance CCDistance;
    typedef reg::RANSACConvergenceCriteria ConvergenceCriteria;

    constexpr double CORRESPONDENCE_SCALE_RANSAC = 1.5;
    constexpr bool MUTUAL_FILTER_RANSAC = true;
    constexpr int CORRESPONDENCE_SAMPLES_NUM = 3;
    constexpr double CC_EDGE_LENGTH_SIMILARITY_THRESHOLD = 0.9;
    constexpr double CC_DISTANCE_VOXEL_SCALE = 1.5;

    const CCEdgeLength edge_checker(CC_EDGE_LENGTH_SIMILARITY_THRESHOLD);
    const CCDistance distance_checker(CC_DISTANCE_VOXEL_SCALE * global_voxel_size);

    DEBUG_LOG("RANSAC: performing RANSAC registration");
    const reg::RegistrationResult res = reg::RegistrationRANSACBasedOnFeatureMatching(
        *src_cloud,
        *tgt_cloud,
        *src_feature,
        *tgt_feature,
        MUTUAL_FILTER_RANSAC,
        CORRESPONDENCE_SCALE_RANSAC * global_voxel_size,
        EstimationPTP(false),
        CORRESPONDENCE_SAMPLES_NUM,
        Checkers({
            std::cref(edge_checker),
            std::cref(distance_checker)
        }),
        ConvergenceCriteria(static_cast<int>(settings.ransac_iterations), settings.ransac_confidence)
    );

    if (res.correspondence_set_.size() < 3)
        throw RegistrationRANSACError("RANSAC: global registration found too few correspondences");

    // return the resulting transformation matrix
    return res.transformation_;
}

static void checkIcpTransform(const Mat4d& transform, const PointCloudSP& source, const PointCloudSP& reference, const RegistrationSettings& settings) {
    const auto& points = source->points_;

    // separate the transformation matrix into its rotation and translation components
    const Eigen::Matrix3d rotation = transform.topLeftCorner<3, 3>();
    const Eigen::Vector3d translation = transform.topRightCorner<3, 1>();

    // verify the integrity of the 4x4 transformation matrix
    const Eigen::RowVector4d expected_bottom_row(0.0, 0.0, 0.0, 1.0);

    if (constexpr double TOLERANCE = 1e-6; !transform.allFinite() ||
                                           !((transform.row(3).array() - expected_bottom_row.array()).abs().maxCoeff() <= TOLERANCE) ||
                                           !(rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), TOLERANCE) ||
                                           std::abs(rotation.determinant() - 1.0) > TOLERANCE)
    {
        throw RegistrationICPError("expected a finite rigid 4 x 4 transformation.");
    }

    // initialize the transformed coordinates vector
    std::vector<Eigen::Vector3d> moved;
    try {
        moved.reserve(points.size());
    }
    catch (const std::exception& e) {
        throw RegistrationCheckICPFailure("failed to construct transformed points list: " + std::string(e.what()));
    }

    // process at most 100,000 points from the point cloud
    constexpr size_t MAX_SAMPLE_COUNT = 100000;
    // amount of samples to be processed
    const size_t sample_count = (std::min)(points.size(), MAX_SAMPLE_COUNT);
    // constant step to get index within the points vector
    const double step = sample_count > 1
        ? (static_cast<double>(points.size()) - 1) / static_cast<double>(sample_count - 1)
        : 0;

    // translate and add each point to moved
    for (size_t i = 0; i < sample_count; i++) {
        // get points vector index
        const auto index = static_cast<size_t>(static_cast<double>(i) * step);

        // get reference to the corresponding point
        const Eigen::Vector3d& point = points.at(index);

        // perform the rotation and translation and add the resulting vector to the moved list/vector
        moved.emplace_back((rotation * point) + translation);
    }
    DEBUG_LOG("CHECK ICP: added each point to transformed coordinates vector");

    // get the minimum correspondence distance
    double min_correspondence_distance = settings.levels.at(0).correspondence_distance;
    for (size_t i = 1; i < settings.levels.size(); i++)
        if (const double cd = settings.levels.at(i).correspondence_distance; cd < min_correspondence_distance)
            min_correspondence_distance = cd;

    // initialize the indices and distances vectors
    struct ValidTransformedPoint {
        Eigen::Vector3d point;
        size_t tgt_index; // index wrt target point cloud of the closest point by Euclidean distance
        double distance; // actual Euclidean distance between the closest point in target and this point
    };

    // valid points within the provided correspondence distance
    std::vector<ValidTransformedPoint> valid_points;
    try {
        valid_points.reserve(moved.size());
    }
    catch (const std::runtime_error& e) {
        throw RegistrationCheckICPFailure("failed to construct valid points list: " + std::string(e.what()));
    }

    // squared sum of how far a transformed point lies along the reference surface's normal direction
    double residual2_sum = 0.0;

    // values used for metric calculations

    // center of the point cloud
    const Eigen::Vector3d center = (reference->GetMinBound() + reference->GetMaxBound()) / 2.0;
    // how much the transformation moves that center point
    const Eigen::Vector3d shift = rotation * center + translation - center;

    const Eigen::AngleAxisd angle_axis(rotation);
    // angle of the rotation, in degrees
    const double angle_degrees = angle_axis.angle() * 180.0 / std::numbers::pi;

    // the bounding box, representing the minimum and maximum xyz coordinates
    const Eigen::Vector3d dimensions = (reference->GetMaxBound() - reference->GetMinBound());
    // the diagonal length of the bounding box
    const double size = (std::max)(dimensions.norm(), std::numeric_limits<double>::epsilon());
    // represents how well the transformation constrains the six possible motions of a rigid transformation (i.e. translation on x, y, and z and rotation on x, y, and z)
    Eigen::Matrix<double, 6, 6> constraint_matrix = Eigen::Matrix<double, 6, 6>::Zero();


    // construct the KD-tree from the target point cloud
    geo::KDTreeFlann tree(*reference);

    // for each point in moved, find the single nearest neighbor, and add it to each list only if the distance is less than the min correspondence distance
    DEBUG_LOG("CHECK ICP: calculating nearest neighbors for each valid transformed coordinate");
    for (const Eigen::Vector3d& p : moved) {
        std::vector<int> nn_indices;
        std::vector<double> nn_distances_squared;

        const int found = tree.SearchKNN(
            p,
            1,
            nn_indices,
            nn_distances_squared
        );

        // if we find a point
        if (found > 0) {
            // the non-squared distance of the closest point
            const double nn_distance = std::sqrt(nn_distances_squared.at(0));

            // ensure that the point found is within our correspondence distance threshold
            if (nn_distance <= min_correspondence_distance) {
                // index of the closest reference point
                const size_t ref_index = nn_indices.at(0);
                // the normal of the reference point
                const Eigen::Vector3d& ref_normal = reference->normals_.at(ref_index);
                // the reference point
                const Eigen::Vector3d& ref_point = reference->points_.at(ref_index);

                ValidTransformedPoint vtp{};

                // populate the structure
                vtp.point = p;
                vtp.tgt_index = ref_index;
                vtp.distance = nn_distance; // add the Euclidean distance to the vector

                // calculate residual
                const double residual = (p - ref_point).dot(ref_normal);
                // add the square the of the residual to the sum
                residual2_sum += residual * residual;

                // accumulate constraint matrix
                const Eigen::Vector3d centered_normalized = (p - center) / size;
                const Eigen::Vector3d rotational = centered_normalized.cross(ref_normal);
                Eigen::Matrix<double, 6, 1> jacobian;
                jacobian.head<3>() = rotational;
                jacobian.tail<3>() = ref_normal;
                constraint_matrix.noalias() += jacobian * jacobian.transpose(); // accumulate J^T * J for each valid point

                // add it to the transformed points list
                valid_points.push_back(vtp);
            }
        }
    }

    // amount of points with a valid correspondence
    const size_t valid_point_count = valid_points.size();

    // flag to indicate that an error was generated
    bool should_throw = false;

    // string to indicate the errors generated
    std::string errors;

    // metrics to determine the success of ICP
    DEBUG_LOG("CHECK ICP: calcualting ICP checking metrics");
    constexpr uint32_t MIN_POINT_COUNT = 30;
    // proportion of samples that have a valid correspondence
    const double fitness = sample_count > 0
        ? static_cast<double>(valid_point_count) / static_cast<double>(sample_count)
        : 0;
    // normalized length of the shift
    const double center_shift_length = shift.norm();
    // point-to-plane root mean squared error
    double plane_rmse = sample_count > 0
        ? std::sqrt(residual2_sum / static_cast<double>(valid_point_count))
        : 0.0;
    // how well correspondences constrain the six degrees of freedom of the estimated rigid transformation
    double constrain_ratio;
    {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(
            constraint_matrix,
            Eigen::EigenvaluesOnly
        );

        // report failure if decomposition fails
        if (solver.info() != Eigen::Success) {
            throw RegistrationCheckICPFailure("eigenvalue decomposition failed");
        }

        const auto eigen_values = solver.eigenvalues();
        const double smallest = eigen_values[0];
        const double largest = eigen_values[5];
        constrain_ratio = (std::max)(0.0, smallest) / (std::max)(largest, 1e-30);
    }

    // check each metrix to ensure ICP effectiveness
    if (valid_point_count < MIN_POINT_COUNT) {
        const std::string MSG = "too few correspondences";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }
    if (plane_rmse > settings.max_plane_rmse) {
        const std::string MSG = "residual exceeds limit";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }
    if (constrain_ratio < settings.min_constraint_ratio) {
        const std::string MSG = "motion is weakly constrained";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }
    if (fitness < settings.min_fitness) {
        const std::string MSG = "correspondence coverage below limit";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }
    if (center_shift_length > settings.max_center_shift) {
        const std::string MSG = "translation exceeds limit";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }
    if (angle_degrees > settings.max_rotation_deg) {
        const std::string MSG = "rotation exceeds limit";
        should_throw = true;
        errors += errors.empty()
            ? MSG
            : ", " + MSG;
    }

    // if we encounter any ICP errors, throw with the appropriate message
    if (should_throw)
        throw RegistrationICPError(errors);
}

static double pointCloudMedian(open3d::geometry::PointCloud& pc) {
    auto& points = pc.points_;
    const std::size_t n = points.size();
    if (n == 0) {
        throw std::runtime_error("cannot find median of empty point cloud");
    }

    const auto validate = [n](const auto& values, const char* message) {
        if (!values.empty() && values.size() != n) {
            throw std::invalid_argument(message);
        }
    };
    validate(pc.normals_, "point cloud normals do not match point count");
    validate(pc.colors_, "point cloud colors do not match point count");
    validate(pc.covariances_, "point cloud covariances do not match point count");
    for (const auto& point : points) {
        if (!std::isfinite(point.z())) {
            throw std::invalid_argument("point cloud has a non-finite z-coordinate");
        }
    }

    const bool has_normals = !pc.normals_.empty();
    const bool has_colors = !pc.colors_.empty();
    const bool has_covariances = !pc.covariances_.empty();

    // Every point permutation goes through this function. Eigen's fixed-size
    // vector/matrix swaps exchange coefficients without allocating buffers.
    const auto swap_rows = [&](std::size_t a, std::size_t b) {
        if (a == b) return;
        points[a].swap(points[b]);
        if (has_normals) pc.normals_[a].swap(pc.normals_[b]);
        if (has_colors) pc.colors_[a].swap(pc.colors_[b]);
        if (has_covariances) pc.covariances_[a].swap(pc.covariances_[b]);
    };

    // Sort an active range only if quickselect repeatedly makes poor progress.
    // Iterative heapsort keeps the fallback in place with constant extra space.
    const auto heap_sort = [&](std::size_t begin, std::size_t end) {
        const std::size_t count = end - begin;
        const auto sift_down = [&](std::size_t root, std::size_t length) {
            while (root < length / 2) { // A left child exists; no index overflow.
                std::size_t child = 2 * root + 1;
                if (child + 1 < length &&
                    points[begin + child].z() < points[begin + child + 1].z()) {
                    ++child;
                }
                if (!(points[begin + root].z() < points[begin + child].z())) {
                    break;
                }
                swap_rows(begin + root, begin + child);
                root = child;
            }
        };

        for (std::size_t root = count / 2; root != 0; --root) {
            sift_down(root - 1, count);
        }
        for (std::size_t length = count; length > 1; --length) {
            swap_rows(begin, begin + length - 1);
            sift_down(0, length - 1);
        }
    };

    const std::size_t mid = n / 2;
    std::size_t first = 0;
    std::size_t last = n; // Exclusive end of the active range.
    int depth_left = 2 * std::bit_width(n);

    while (last - first > 1) {
        if (depth_left == 0) {
            heap_sort(first, last);
            break;
        }
        --depth_left;

        // Copy the pivot VALUE: holding a reference would let swaps change it.
        double a = points[first].z();
        double b = points[first + (last - first) / 2].z();
        double c = points[last - 1].z();
        if (b < a) std::swap(a, b);
        if (c < b) std::swap(b, c);
        if (b < a) std::swap(a, b);
        const double pivot = b;

        // Partition into [first, less) < pivot, [less, greater) == pivot,
        // and [greater, last) > pivot. The middle range handles duplicates.
        std::size_t less = first;
        std::size_t current = first;
        std::size_t greater = last;
        while (current < greater) {
            const double z = points[current].z();
            if (z < pivot) {
                swap_rows(current++, less++);
            } else if (pivot < z) {
                swap_rows(current, --greater);
            } else {
                ++current;
            }
        }

        if (mid < less) {
            last = less;
        } else if (mid >= greater) {
            first = greater;
        } else {
            break; // mid lies in the range equal to the pivot.
        }
    }

    const double upper = points[mid].z();
    if (n % 2 != 0) {
        return upper;
    }

    // The lower half is partitioned, but need not be sorted.
    double lower = points[0].z();
    for (std::size_t i = 1; i < mid; ++i) {
        if (lower < points[i].z()) lower = points[i].z();
    }
    return std::midpoint(lower, upper); // Avoid overflow in lower + upper.
}

static detail::RegistrationResult regridData(detail::PointCloud& source, const Mat4d& transform, const detail::RegistrationGridSpec& grid_spec, const bool save_regrid_coords) {
    // image dimensions and overall buffer size
    const uint32_t width = grid_spec.width;
    const uint32_t height = grid_spec.height;
    const uint32_t size = width * height;

    // result structure packaging dimensions, buffers, and flags
    detail::RegistrationResult result{};

    // populate result structure
    result.height = height;
    result.width = width;
    // try and allocate result buffers
    try {
        result.data = std::make_unique<double[]>(size);
        result.valid_map = AtomicBitmap(size);

        // allocate buffer for regrid coordinates only if save_regrid_coords is set
        result.regrid_coords = save_regrid_coords
            ? std::make_optional(std::make_unique<detail::RegistrationRegridCoordinate[]>(size))
            : std::nullopt;
    }
    catch (const std::exception& e) {
        throw RegistrationRegridError("REGRID: failed to allocate result data: " + std::string(e.what()));
    }

    // create source grid and bitmap
    std::unique_ptr<double[]> source_grid;
    AtomicBitmap source_bitmap;
    try {
        source_grid = std::make_unique<double[]>(size);
        source_bitmap = AtomicBitmap(size);
    }
    catch (const std::exception& e) {
        throw RegistrationRegridError("REGRID: failed to allocate result data: " + std::string(e.what()));
    }

    // reconstruct original grid and bitmap
    for (const Eigen::Vector3d& p : source.points_) {
        // get the x, y, z, and index into the grid
        const double x = p.x() / grid_spec.x_pixel_spacing;
        const double y = p.y() / grid_spec.y_pixel_spacing;
        const double& z = p.z();

        // ensure that the values are within the grid
        if (x < 0.0 ||
            y < 0.0 ||
            x >= static_cast<double>(width) ||
            y >= static_cast<double>(height))
        {
            const std::string msg = x >= static_cast<double>(width)
                ? (y >= static_cast<double>(height)
                    ? "REGRID: x and y coordinates out of grid"
                    : "REGRID: y coordinate out of grid")
                : "REGRID: x coordinate out of grid";
            throw RegistrationRegridError(msg);
        }

        // get the index in the grid
        const size_t x_grid = std::llround(x);
        const size_t y_grid = std::llround(y);
        const size_t i = y_grid * width + x_grid;

        // ensure that the point is unique
        if (source_bitmap.check(i)) {
            throw RegistrationRegridError("REGRID: duplicate coordinate in point cloud");
        }

        // save the z value into that position in the grid
        source_grid[i] = z;
        // set the bitmap value
        source_bitmap.set(i);
    }
    DEBUG_LOG("REGRID: reconstructed source grid and bitmap from original height data");

    // find the median in linear time
    const double median_z = pointCloudMedian(source);
    DEBUG_LOG("REGRID: calculated source point cloud median");

    // extract rotation and translation from transformation matrix
    const Eigen::Matrix3d rotation = transform.topLeftCorner<3, 3>();
    const Eigen::Vector2d translation_xy = transform.topRightCorner<2, 1>(); // keep only x and y portions of translation

    // compute the matrix A, b, and sensitivity
    const Eigen::Matrix2d A = rotation.topLeftCorner<2, 2>();
    // ensure that the matrix is invertible
    if (std::abs(A.determinant()) < 1e-8) {
        throw RegistrationRegridError("REGRID: rotation matrix is singular or nearly singular");
    }
    const Eigen::Vector2d b = rotation.topRightCorner<2, 1>();
    const Eigen::Matrix2d A_inv = A.inverse();
    const Eigen::Vector2d sensitivity = A_inv * b;

    // for each destination row and column, calculate the physical XY coordinates
    DEBUG_LOG("REGRID: starting regridding of grid size r: " << height << " x c: " << width);
    for (size_t r = 0; r < height; r++) {
        for (size_t c = 0; c < width; c++) {
            constexpr size_t MAX_ESTIMATION_ITERATIONS = 30;

            const double dx = grid_spec.x_pixel_spacing;
            const double dy = grid_spec.y_pixel_spacing;

            // calculate the physical x and y coordinates from grid indices
            const Eigen::Vector2d xy_physical = {
                static_cast<double>(c) * dx,
                static_cast<double>(r) * dy
            };

            // iteratively estimate the corresponding z value
            double z_estimate = median_z;
            bool converged = false;
            for (size_t i = 0; i < MAX_ESTIMATION_ITERATIONS; i++) {
                constexpr double CONVERGENCE_EPSILON = 1e-7;

                const Eigen::Vector2d uv_physical = A_inv * (xy_physical - translation_xy - b * z_estimate);
                const Eigen::Vector2d uv = {
                    uv_physical.x() / dx,
                    uv_physical.y() / dy
                };

                const auto z_next = bilinearInterpolation<double>(source_grid.get(), uv, grid_spec, median_z, &source_bitmap);

                const double z_delta = z_next - z_estimate;
                const double movement = (std::max)(
                    std::abs(sensitivity.x() * z_delta) / dx,
                    std::abs(sensitivity.y() * z_delta) / dy
                );

                converged = movement < CONVERGENCE_EPSILON;

                // update the current z estimation
                z_estimate = z_next;

                // break the loop if we converged
                if (converged) {
                    break;
                }
            }

            // final xy estimate based
            const Eigen::Vector2d uv_physical = A_inv * (xy_physical - translation_xy - b * z_estimate);
            const Eigen::Vector2d uv = {
                uv_physical.x() / dx,
                uv_physical.y() / dy
            };

            // check to ensure that the coordinates are inside the grid
            const double& x = uv.x();
            const double& y = uv.y();

            // ensure that the point is inside the pixel grid
            const bool inside =
                grid_spec.width > 0 &&
                grid_spec.height > 0 &&
                std::isfinite(x) &&
                std::isfinite(y) &&
                x >= 0.0 &&
                x <= static_cast<double>(grid_spec.width - 1) &&
                y >= 0.0 &&
                y <= static_cast<double>(grid_spec.height - 1);

            // proceed to checking only if the point is inside the grid
            if (inside) {
                // check to ensure that all four surrounding points are valid
                const auto xlo = static_cast<size_t>(std::floor(x));
                const size_t xhi = (std::min)(xlo + 1, static_cast<size_t>(grid_spec.width - 1));
                const auto ylo = static_cast<size_t>(std::floor(y));
                const size_t yhi = (std::min)(ylo + 1, static_cast<size_t>(grid_spec.height - 1));

                // indices into the source grid
                const size_t i00 = ylo * grid_spec.width + xlo;
                const size_t i01 = ylo * grid_spec.width + xhi;
                const size_t i10 = yhi * grid_spec.width + xlo;
                const size_t i11 = yhi * grid_spec.width + xhi;

                // ensure that every source pixel value is actually valid in the original grid
                const bool v00 = source_bitmap[i00];
                const bool v01 = source_bitmap[i01];
                const bool v10 = source_bitmap[i10];
                const bool v11 = source_bitmap[i11];

                const double alpha = x - static_cast<double>(xlo);
                const double beta = y - static_cast<double>(ylo);

                const double w00 = (1.0 - alpha) * (1.0 - beta);
                const double w01 = alpha * (1.0 - beta);
                const double w10 = (1.0 - alpha) * beta;
                const double w11 = alpha * beta;

                const double support =
                    w00 * static_cast<double>(v00) +
                    w01 * static_cast<double>(v01) +
                    w10 * static_cast<double>(v10) +
                    w11 * static_cast<double>(v11);

                const bool supported = support >= 1.0 - 1e-12;

                // final point is valid only if it is inside, supported, and has converged
                if (converged && supported) {
                    const auto z_sampled = bilinearInterpolation<double>(source_grid.get(), uv, grid_spec, median_z, &source_bitmap);

                    const double z_out =
                        rotation(2, 0) * uv_physical.x() +
                        rotation(2, 1) * uv_physical.y() +
                        rotation(2, 2) * z_sampled +
                        transform(2, 3);

                    const size_t index = r * grid_spec.width + c;

                    // save the z value to the grid
                    result.data[index] = z_out;

                    // set the bit in the bitmap
                    result.valid_map[index] = true;

                    // if we have to save the regridding coordinates, save them here
                    if (save_regrid_coords) {
                        result.regrid_coords.value()[index] = {
                            .x = uv_physical.x(),
                            .y = uv_physical.y()
                        };
                    }
                }
            }
        }
    }

    DEBUG_LOG("REGRID: regridding finished");
    return result;
}