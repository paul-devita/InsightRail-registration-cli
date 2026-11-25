
#include <IRRegistration.h>


#include <TiffOperations.h>

#include <eigen3/Eigen/Core>

#include <open3d/Open3D.h>

#include <string>

using namespace IRTools::ImageProcessing;

// types to improve readability and reduce verboseness
typedef geo::PointCloud PointCloud;
typedef std::shared_ptr<geo::PointCloud> PointCloudSP;
typedef Eigen::Matrix4d Mat4d;
typedef geo::KDTreeSearchParamHybrid KDSearchParam;

struct RegistrationLjs8PointCloud {
    PointCloud cloud;
    uint32_t width;
    uint32_t height;
};

static void verifyLjs8Settings(const RegistrationLJS8HeightSettings& ds) {
    // verify pixel_spacing
    detail::verifyNegZeroFiniteNan(ds.x_raw_pixel_spacing, "x_raw_pixel_spacing");
    detail::verifyNegZeroFiniteNan(ds.y_raw_pixel_spacing, "y_raw_pixel_spacing");

    // verify skipping
    if (ds.lx_skip == 0 || ds.ly_skip == 0 || ds.ux_skip == 0 || ds.uy_skip == 0)
        throw RegistrationSettingsError("LJS8 SETTINGS ERROR: invalid skipping");

    // verify height_zero
    IRTOOLS_IP_VERIFY_FINITE(ds.height_zero, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(ds.height_zero, RegistrationSettingsError);

    // verify height_scale
    if (Eigen::internal::isApprox(ds.height_scale, 0.0))
        throw RegistrationSettingsError("LJS8 SETTINGS ERROR: invalid height scale");
    IRTOOLS_IP_VERIFY_FINITE(ds.height_scale, RegistrationSettingsError);
    IRTOOLS_IP_VERIFY_NAN(ds.height_scale, RegistrationSettingsError);
}

/**
 * @brief Converts the data received from an LJS8 Laser to an Open3D point cloud of Eigen::Vector3d
 *
 * @param[in] fp String filepath pointing to the input tiff file.
 * @param[in] settings Settings utilized to select device type. Device settings are used to verify that the correct device input is being accessed.
 *
 * @exception RegistrationLJS8DataError Thrown when the input tiff cannot be read, when tiff dimensions are invalid, or when
 * the function fails to construct/allocate the resulting point cloud.
 *
 * @return A RegistrationLjs8PointCloud structure containing:
 * - 'cloud': Open3D point cloud populated with 3D point vectors
 * - 'width': Width of the grid, in pixels. Guaranteed to be non-zero.
 * - 'height': Height of the grid, in pixels. Guaranteed to be non-zero.
 */
[[nodiscard]] static RegistrationLjs8PointCloud ljs8HeightDataToPointCloud(const std::string& fp, const RegistrationLJS8HeightSettings& settings)
{
    RegistrationLjs8PointCloud result{};

    // get the raw tiff data
    std::unique_ptr<uint16_t[]> data;
    uint32_t width, height;
    try {
        IRTools::tiff::loadTiff16Bit(fp, data, width, height);
    }
    catch (const std::exception& e) {
        throw RegistrationLJS8DataError("error reading tiff data: " + std::string(e.what()));
    }

    // populate the height and width fields
    result.width = width;
    result.height = height;
    if (width == 0 || height == 0)
        throw RegistrationLJS8DataError("invalid tiff image dimensions");

    // allocate space for each point in the cloud
    PointCloud& pc = result.cloud;
    try {
        pc.points_.resize(width * height);
    }
    catch (const std::exception& e) {
        throw RegistrationLJS8DataError("error allocating point cloud data: " + std::string(e.what()));
    }

    // for each datapoint, convert to a mm height value and add it to the point cloud
    for (uint32_t c = 0; c < height; c++) {
        for (uint32_t r = 0; r < width; r++) {
            // get index
            const size_t i =  c * width + r;

            // get the floating-point value of the height in mm
            const uint16_t raw_data = data[i];

            if (raw_data != 0) {
                const double X_PIXEL_SPACING_MM = settings.x_raw_pixel_spacing; // pixel spacing in um
                const double Y_PIXEL_SPACING_MM = settings.y_raw_pixel_spacing; // pixel spacing in um

                const double x_spacing = X_PIXEL_SPACING_MM * settings.lx_skip * settings.ux_skip; // unit length of image pixels along x-axis
                const double y_spacing = Y_PIXEL_SPACING_MM * settings.ly_skip * settings.uy_skip; // unit length of image pixels along y-axis

                const double x = r * x_spacing; // get um value for x coordinate, accounting for laser and user skipping
                const double y = c * y_spacing; // get um value for y coordinate, accounting for laser and user skipping
                const double z = (static_cast<double>(raw_data) - settings.height_zero) * settings.height_scale; // get um height from raw laser values

                // assemble then into a Vector3d
                const Eigen::Vector3d p = { x, y, z };

                // insert it into the list of points
                pc.points_.at(i) = p;
            }
        }
    }

    result.cloud = pc;

    // return the point cloud
    return result;
}

RegistrationLJS8HeightResult detail::registerLJS8Height(const std::string &source_path, const std::string &reference_path, const RegistrationLJS8HeightSettings &device_settings, const RegistrationSettings &settings) {
    // verify the device settings
    verifyLjs8Settings(device_settings);

    // save each point cloud
    auto [source_cloud, source_width, source_height] = ljs8HeightDataToPointCloud(source_path, device_settings);
    auto [reference_cloud, reference_width, reference_height] = ljs8HeightDataToPointCloud(reference_path, device_settings);

    // ensure that they have the same dimensions
    if (source_width != reference_width || source_height != reference_height) {
        throw RegistrationInputError("source and reference grids have different dimensions");
    }

    // specification for the grid
    const RegistrationGridSpec grid_spec{
        .height = static_cast<uint32_t>(source_height),
        .width = static_cast<uint32_t>(source_width),
        .x_pixel_spacing = static_cast<double>(device_settings.lx_skip) * static_cast<double>(device_settings.ux_skip) * device_settings.x_raw_pixel_spacing,
        .y_pixel_spacing = static_cast<double>(device_settings.ly_skip) * static_cast<double>(device_settings.uy_skip) * device_settings.y_raw_pixel_spacing
    };

    // ensure that the pixel spacing is valid
    if (grid_spec.x_pixel_spacing < 0 || grid_spec.y_pixel_spacing < 0) {
        throw RegistrationInputError("invalid negative pixel spacing");
    }
    if (Eigen::internal::isApprox(grid_spec.x_pixel_spacing, 0.0) || Eigen::internal::isApprox(grid_spec.y_pixel_spacing, 0.0)) {
        throw RegistrationInputError("invalid zero pixel spacing");
    }

    // update the settings pixel spacing to match
    RegistrationSettings active_settings = settings;
    active_settings.x_pixel_size = grid_spec.x_pixel_spacing;
    active_settings.y_pixel_size = grid_spec.y_pixel_spacing;

    // ensure there is a minimum number of points in either cloud
    if (source_cloud.points_.size() < settings.min_point_count || reference_cloud.points_.size() < settings.min_point_count) {
        throw RegistrationInputError("point cloud size does not meet minimum count");
    }

    // perform registration using source and reference point clouds
    const RegistrationResult registered = registerSingleCloud(source_cloud, reference_cloud, grid_spec, active_settings);

    // overall size of the resulting buffers
    const size_t size = source_width * source_height;

    // result to be returned
    RegistrationLJS8HeightResult result{
        .data = std::make_unique_for_overwrite<uint16_t[]>(size),
        .valid_map = registered.valid_map,
        .width = source_width,
        .height = source_height
    };

    // for each registered pixel, convert to uint16_t and update the valid_map
    for (size_t i = 0; i < size; i++) {
        // if the pixel is valid, save the unscaled data
        if (registered.valid_map[i]) {
            // calculate the unscaled height value
            const auto val = static_cast<uint16_t>(std::round(
               registered.data[i] / device_settings.height_scale + device_settings.height_zero
            ));

            // save the unscaled height value to the output buffer
            result.data[i] = val;
        }
    }

    // return the result
    return result;
}
