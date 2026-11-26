#pragma once

#include <open3d/Open3D.h>

#include <variant>
#include <vector>
#include <cinttypes>

#include "IRAtomicBitmap.h"

namespace IRTools::ImageProcessing {
    namespace reg = open3d::pipelines::registration;
    namespace geo = open3d::geometry;

    enum class RegistrationType {
        LJS8_HEIGHT,
        LJS8_LUMINANCE
    };

    enum RegistrationGlobalMode {
        RGM_OFF, // no global registration (RANSAC) is used
        RGM_ALWAYS, // RANSAC is used before ICP
        RGM_ON_FAILURE, // RANSAC is only used when ICP fails
        RGM_COUNT
    };

    enum RegistrationInterpolationMode {
        RIM_LINEAR,
        RIM_NEAREST,
        RIM_COUNT
    };

    enum RegistrationDeviceType {
        DT_LJS8_LASER
    };

    struct RegistrationLJS8HeightSettings {
        double x_raw_pixel_spacing; // size of non-skipped pixel spacing in um
        double y_raw_pixel_spacing; // in other words, the highest image resolution possible
        uint8_t lx_skip;
        uint8_t ly_skip;
        uint8_t ux_skip;
        uint8_t uy_skip;
        double height_zero;
        double height_scale;
        const uint16_t invalid_value = 0;
    };

    struct RegistrationLJS8LuminanceSettings {
        double x_raw_pixel_spacing; // size of non-skipped pixel spacing in um
        double y_raw_pixel_spacing; // in other words, the highest image resolution possible
        uint8_t lx_skip;
        uint8_t ly_skip;
        uint8_t ux_skip;
        uint8_t uy_skip;
        const uint8_t invalid_value = 0;
    };

    struct RegistrationLevelSettings {
        double voxel_size; // voxel sizes in um
        double correspondence_distance; // correspondence distance in um
        uint16_t max_iterations;
    };

    struct RegistrationSettings {
        double x_pixel_size; // overwritten by device settings
        double y_pixel_size; // overwritten by device settings
        std::vector<RegistrationLevelSettings> levels; // leave empty for no downsampling/levels
        float relative_fitness;
        float relative_rmse;
        float normal_radius_factor;
        std::optional<double> robust_scale;
        float global_voxel_size;
        uint32_t ransac_iterations;
        float ransac_confidence;
        int random_seed;
        float min_fitness;
        float max_plane_rmse;
        float max_center_shift;
        float max_rotation_deg;
        float min_constraint_ratio;
        RegistrationGlobalMode global_mode;
        RegistrationInterpolationMode interpolation_mode;
        uint32_t min_point_count;
    };

    struct RegistrationLJS8HeightResult {
        std::unique_ptr<uint16_t[]> data;
        AtomicBitmap valid_map;
        uint32_t width;
        uint32_t height;
        std::optional<std::unique_ptr<uint8_t[]>> luminance_data;
    };

    struct RegistrationLJS8LuminanceResult {
        std::unique_ptr<uint8_t[]> data;
        uint32_t width;
        uint32_t height;
        std::optional<std::unique_ptr<uint16_t[]>> height_data;
        std::optional<AtomicBitmap> valid_map;
    };

}
