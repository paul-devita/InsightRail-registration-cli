
#include <IRRegistration.h>
#include <TiffOperations.h>

#include <eigen3/Eigen/Core>

#include <open3d/Open3D.h>

#include <tiffio.h>

#include <string>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace IRTools::ImageProcessing;

// types to improve readability and reduce verboseness
typedef geo::PointCloud PointCloud;
typedef Eigen::Matrix4d Mat4d;

static void verifyLjs8HeightSettings(const RegistrationLJS8HeightSettings& ds) {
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
[[nodiscard]] static detail::RegistrationLjs8PointCloud ljs8HeightDataToPointCloud(const std::string& fp, const RegistrationLJS8HeightSettings& settings)
{
    detail::RegistrationLjs8PointCloud result{};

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

RegistrationLJS8HeightResult detail::registerLJS8Height(
    const std::string &source_path,
    const std::string &reference_path,
    const RegistrationLJS8HeightSettings &device_settings,
    const RegistrationSettings &settings,
    const std::string& luminance_path
) {
    // verify the device settings
    verifyLjs8HeightSettings(device_settings);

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
    const bool save_regrid_coords = !luminance_path.empty();

    const RegistrationResult registered = registerSingleCloud(source_cloud, reference_cloud, grid_spec, active_settings, save_regrid_coords);

    // overall size of the resulting buffers
    const size_t size = registered.width * registered.height;

    // result to be returned
    RegistrationLJS8HeightResult result{
        .data = std::make_unique_for_overwrite<uint16_t[]>(size),
        .valid_map = registered.valid_map,
        .width = registered.width,
        .height = registered.height,
        .luminance_data = !luminance_path.empty()
            ? std::make_optional(std::make_unique_for_overwrite<uint8_t[]>(size))
            : std::nullopt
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

    // if the luminance path is non-empty, open the file and use the transform to transform the data
    if (!luminance_path.empty()) {
        // ensure that the luminance data was set properly
        if (registered.regrid_coords == std::nullopt) {
            throw std::runtime_error("No regrid coordinates for non-empty luminance path");
        }

        // load the luminance data
        uint32_t l_width, l_height;
        std::unique_ptr<uint8_t[]> buffer;
        const int success = tiff::loadTiff8Bit(luminance_path, buffer, l_width, l_height);

        // ensure the tiff read succeeded
        if (0 != success) {
            throw RegistrationInputError("failed to load luminance");
        }

        // ensure the luminance dimensions match the height dimensions
        if (l_width != result.width || l_height != result.height) {
            throw RegistrationInputError("luminance width and/or height do not match");
        }

        // regrid the luminance data
        detail::regridImage<uint8_t>(
            buffer.get(),
            result.luminance_data->get(),
            grid_spec,
            result.valid_map,
            registered.regrid_coords.value().get(),
            device_settings.invalid_value
        );
    }

    // return the result
    return result;
}

// Inspect the first image directory, which is the image passed to registration.
// Defaulted reads also handle unsigned files that omit the SampleFormat tag.
static bool isUnsignedHeightTiff(const std::filesystem::path& path) {
    const std::unique_ptr<TIFF, decltype(&TIFFClose)> tif(
        TIFFOpen(path.string().c_str(), "r"), &TIFFClose);
    if (!tif) {
        throw std::runtime_error("Cannot open TIFF: " + path.string());
    }

    std::uint16_t bits{}, samples{}, format{};
    if (!TIFFGetFieldDefaulted(tif.get(), TIFFTAG_BITSPERSAMPLE, &bits) ||
        !TIFFGetFieldDefaulted(tif.get(), TIFFTAG_SAMPLESPERPIXEL, &samples) ||
        !TIFFGetFieldDefaulted(tif.get(), TIFFTAG_SAMPLEFORMAT, &format)) {
        throw std::runtime_error("Cannot read TIFF sample layout: " + path.string());
    }
    return bits == 16 && samples == 1 && format == SAMPLEFORMAT_UINT;
}

/**
 * @brief Registers each unsigned, single-channel 16-bit TIFF in a folder against
 *        the supplied reference and saves each result under its original filename.
 *
 * @param[in] reference_path Path to the unsigned 16-bit reference TIFF.
 * @param[in] folder_path Input directory. Only its immediate files are examined.
 * @param[in] device_settings LJS8 calibration and the raw value for invalid pixels.
 * @param[in] settings Registration settings forwarded for every source image.
 * @param[in] output_path Destination directory. An empty string selects a sibling
 *            of the input directory named REGISTERED_<input directory name>.
 *
 * @details Takes a sorted snapshot of regular .tif and .tiff files (case-insensitive).
 *          TIFFs with other sample layouts are skipped. A matching reference in
 *          the input folder is processed like any other source. Existing output
 *          filenames are rejected. Earlier completed outputs survive a later error.
 * @pre The caller has exclusive write access to the destination during the batch.
 * @throws std::filesystem::filesystem_error If a filesystem operation fails.
 * @throws std::runtime_error For an invalid input or destination, an unreadable
 *         TIFF, an inconsistent registration result, or a TIFF writer error.
 *         Exceptions from single-image registration propagate to the caller.
 */
void detail::registerLJS8HeightFolder(
    const std::string& reference_path,
    const std::string& folder_path,
    const RegistrationLJS8HeightSettings& device_settings,
    const RegistrationSettings& settings,
    const std::string& output_path)
{
    namespace fs = std::filesystem;

    if (!fs::is_directory(folder_path)) {
        throw std::runtime_error("Invalid input directory: " + folder_path);
    }
    if (!fs::is_regular_file(reference_path) || !isUnsignedHeightTiff(reference_path)) {
        throw std::runtime_error("Expected a single-channel unsigned 16-bit reference: " +
                                 reference_path);
    }

    const fs::path input = fs::canonical(folder_path);
    if (output_path.empty() && input == input.root_path()) {
        throw std::runtime_error("Supply an output directory for a root input directory");
    }
    const fs::path output = output_path.empty()
        ? input.parent_path() / ("REGISTERED_" + input.filename().string())
        : fs::path(output_path);

    // Snapshot before creating any output. Sorting gives repeatable batch order.
    std::vector<fs::path> sources;
    for (const auto& entry : fs::directory_iterator(input)) {
        if (hasTiffExtension(entry.path()) && entry.is_regular_file()) {
            sources.push_back(entry.path());
        }
    }
    std::ranges::sort(sources);
    fs::create_directories(output);
    if (fs::equivalent(input, output)) {
        throw std::runtime_error("Output directory resolves to the input directory");
    }

    for (const auto& source : sources) {
        if (!isUnsignedHeightTiff(source)) {
            continue;
        }
        const fs::path destination = output / source.filename();
        // symlink_status also detects dangling links before the writer opens them.
        if (fs::exists(fs::symlink_status(destination))) {
            throw std::runtime_error("Output already exists: " + destination.string());
        }

        // todo: find matching luminance image in luminance directory

        auto result = detail::registerLJS8Height(source.string(), reference_path, device_settings, settings);

        // The writer takes int dimensions. Multiply in 64 bits before converting
        // the count to a native array index (including on 32-bit builds).
        const auto count = std::uint64_t{result.width} * result.height;
        if (!result.data || count == 0 || !std::in_range<int>(result.width) ||
            !std::in_range<int>(result.height) || count != result.valid_map.size()) {
            throw std::runtime_error("Invalid registered buffer or dimensions: " +
                                     source.string());
        }

        // Assign the sentinel in place. No invalid height is read, and the
        // writer sees a fully initialized raster without a second allocation.
        for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i) {
            if (!result.valid_map.check(i)) {
                result.data[i] = device_settings.invalid_value;
            }
        }

        // saveTiff16Bit expects lines (height) before width.
        const int status = IRTools::tiff::saveTiff16Bit(
            destination.string(), result.data.get(),
            static_cast<int>(result.height), static_cast<int>(result.width));
        if (status != 0) {
            fs::remove(destination); // Remove any partial file produced by the writer.
            throw std::runtime_error("saveTiff16Bit failed (" + std::to_string(status) +
                                     "): " + destination.string());
        }
    }
}