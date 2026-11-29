#pragma once

#include <IRRegistrationTypes.h>
#include <IRRegistrationExceptions.h>

#include <Eigen/Core>

#include <string>
#include <filesystem>

#define IRTOOLS_IP_VERIFY_FINITE(v, e) do { if (!std::isfinite(v)) throw e("invalid value: "#v" is non-finite"); } while(false)
#define IRTOOLS_IP_VERIFY_NAN(v, e) do { if (std::isnan(v)) throw e("invalid value: "#v" is nan"); } while(false)

namespace IRTools::ImageProcessing::detail {

    constexpr size_t IR_IMAGE_ID_SIZE = 4;

    typedef geo::PointCloud PointCloud;


    struct RegistrationRegridCoordinate {
        double x;
        double y;
    };

    struct RegistrationResult {
        std::unique_ptr<double[]> data;
        AtomicBitmap valid_map;
        uint32_t height{};
        uint32_t width{};
        std::optional<std::unique_ptr<RegistrationRegridCoordinate[]>> regrid_coords;
    };

    struct RegistrationGridSpec {
        uint32_t height;
        uint32_t width;
        double x_pixel_spacing;
        double y_pixel_spacing;
    };

    struct RegistrationLjs8PointCloud {
        PointCloud cloud;
        uint32_t width;
        uint32_t height;
    };


    RegistrationLJS8HeightResult registerLJS8Height(
        const std::string& source_path,
        const std::string& reference_path,
        const RegistrationLJS8HeightSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& luminance_path=""
    );
    void registerLJS8HeightFolder(
        const std::string& reference_path,
        const std::string& folder_path,
        const RegistrationLJS8HeightSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& output_folder,
        const std::string& luminance_folder,
        const std::string& luminance_output_folder
    );

    RegistrationLJS8LuminanceResult registerLJS8Luminance(
        const std::string& source_path,
        const std::string& reference_path,
        const RegistrationLJS8LuminanceSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& height_path =""
    );
    void registerLJS8LuminanceFolder(
        const std::string& reference_path,
        const std::string& folder_path,
        const RegistrationLJS8LuminanceSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& output_folder,
        const std::string& height_folder,
        const std::string& height_output_folder
    );


    RegistrationResult registerSingleCloud(
        PointCloud& source_pc,
        const PointCloud& reference_pc,
        const RegistrationGridSpec& grid_spec,
        const RegistrationSettings& settings,
        bool save_regrid_coords=false
    );


    template <typename T>
        requires std::is_arithmetic_v<T>
    T bilinearInterpolation(const T* const source, const Eigen::Vector2d& p, const RegistrationGridSpec& grid_spec, const T fill, const AtomicBitmap* const valid_map=nullptr) {
        const double& x = p.x();
        const double& y = p.y();

        // reject outside of image boundary
        if (x < 0 || x >= grid_spec.width || y < 0 || y >= grid_spec.height) {
            return fill;
        }

        const double alpha = x - std::floor(x);
        const double beta = y - std::floor(y);

        // calculate the bilinear weights
        const double w00 = (1.0 - alpha) * (1.0 - beta);
        const double w01 = alpha * (1.0 - beta);
        const double w10 = (1.0 - alpha) * beta;
        const double w11 = alpha * beta;

        const auto xlo = static_cast<size_t>(std::floor(x));
        const size_t xhi = (std::min)(xlo + 1, static_cast<size_t>(grid_spec.width - 1));
        const auto ylo = static_cast<size_t>(std::floor(y));
        const size_t yhi = (std::min)(ylo + 1, static_cast<size_t>(grid_spec.height - 1));

        // get indices
        const size_t i00 = ylo * grid_spec.width + xlo;
        const size_t i01 = ylo * grid_spec.width + xhi;
        const size_t i10 = yhi * grid_spec.width + xlo;
        const size_t i11 = yhi * grid_spec.width + xhi;

        // get valid values
        const bool has_valid_map = valid_map != nullptr;

        const bool v00 = has_valid_map ? valid_map->check(i00) : true;
        const bool v01 = has_valid_map ? valid_map->check(i01) : true;
        const bool v10 = has_valid_map ? valid_map->check(i10) : true;
        const bool v11 = has_valid_map ? valid_map->check(i11) : true;

        // get z values
        const T z00 = v00 ? source[i00] : fill;
        const T z01 = v01 ? source[i01] : fill;
        const T z10 = v10 ? source[i10] : fill;
        const T z11 = v11 ? source[i11] : fill;

        // calculate interpolated z value
        const T z_interpolated = static_cast<T>(w00 * z00 + w01 * z01 + w10 * z10 + w11 * z11);

        // return interpolated z value
        return z_interpolated;
    }

    template <typename T>
        requires std::is_arithmetic_v<T>
    void regridImage(
        const T* const source,
        T* const destination,
        const RegistrationGridSpec grid_spec,
        const AtomicBitmap& valid_map,
        const RegistrationRegridCoordinate* const coordinates,
        const T invalid_value
    ) {
        const size_t size = grid_spec.width * grid_spec.height;

        for (size_t i = 0; i < size; ++i) {
            // get reference to the uv coordinate
            const Eigen::Vector2d coord = {
                coordinates[i].x,
                coordinates[i].y
            };

            // check if the coordinate is valid
            if (!valid_map.check(i)) {
                destination[i] = invalid_value;
                continue;
            }

            // save the interpolated coordinate
            destination[i] = static_cast<T>(
                bilinearInterpolation<T>(
                    source,
                    coord,
                    grid_spec,
                    static_cast<T>(0),
                    &valid_map
                )
            );
        }
    }

    inline void verifyNegZeroFiniteNan(const double val, const std::string& name) {
        if (val < 0.0)
            throw RegistrationSettingsError("invalid value: invalid negative " + name);
        if (Eigen::internal::isApprox(val, 0.0))
            throw RegistrationSettingsError("invalid value: invalid zero " + name);
        if (!std::isfinite(val))
            throw RegistrationSettingsError("invalid value: " + name + " is non-finite");
        if (std::isnan(val))
            throw RegistrationSettingsError("invalid value: " + name + " is nan");
    };

    inline bool hasTiffExtension(const std::filesystem::path& path) {
        std::string ext = path.extension().string();
        for (char& c : ext) {
            if (c >= 'A' && c <= 'Z') {
                c = static_cast<char>(c - 'A' + 'a');
            }
        }
        return ext == ".tif" || ext == ".tiff";
    }
}