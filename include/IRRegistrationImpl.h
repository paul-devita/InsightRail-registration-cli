#pragma once

#include <string>

#include <IRRegistrationTypes.h>
#include <IRRegistrationExceptions.h>

#define IRTOOLS_IP_VERIFY_FINITE(v, e) do { if (!std::isfinite(v)) throw e("invalid value: "#v" is non-finite"); } while(false)
#define IRTOOLS_IP_VERIFY_NAN(v, e) do { if (std::isnan(v)) throw e("invalid value: "#v" is nan"); } while(false)

namespace IRTools::ImageProcessing::detail {

    typedef geo::PointCloud PointCloud;


    struct RegistrationResult {
        std::unique_ptr<double[]> data;
        AtomicBitmap valid_map;
        uint32_t height{};
        uint32_t width{};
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
        const RegistrationSettings& settings
    );

    RegistrationLJS8LuminanceResult registerLJS8Luminance(
        const std::string& source_path,
        const std::string& reference_path,
        const RegistrationLJS8LuminanceSettings& device_settings,
        const RegistrationSettings& settings
    );


    RegistrationResult registerSingleCloud(
        PointCloud& source_pc,
        PointCloud& reference_pc,
        const RegistrationGridSpec& grid_spec,
        RegistrationSettings& settings
    );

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
}