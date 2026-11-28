// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.
#pragma once

#include <IRRegistrationTypes.h>
#include <IRRegistrationImpl.h>
#include <IRRegistrationExceptions.h>

#include <string>
#include <utility>

#ifdef IRTOOLS_IP_ENABLE_DEBUG_LOG
    #include <iostream>
    #include <syncstream>

    #define DEBUG_LOG(...) \
        do { \
            std::osyncstream(std::cout) \
                << "[DEBUG] " << __VA_ARGS__ << '\n'; \
        } while (false)
#else
    #define DEBUG_LOG(...) ((void)0)
#endif


namespace IRTools::ImageProcessing
{
    template <RegistrationType Type>
        requires (Type == RegistrationType::LJS8_HEIGHT)
    RegistrationLJS8HeightResult registerImage(
        const std::string& source_path,
        const std::string& reference_path,
        const RegistrationLJS8HeightSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& luminance_path=""
    ) {
        return detail::registerLJS8Height(
            source_path,
            reference_path,
            device_settings,
            settings,
            luminance_path
        );
    }
    template <RegistrationType Type>
        requires (Type == RegistrationType::LJS8_HEIGHT)
    void registerFolder(
        const std::string& reference_path,
        const std::string& folder_path,
        const RegistrationLJS8HeightSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& output_folder="",
        const std::string& luminance_folder ="",
        const std::string& luminance_output_folder =""
    ) {
        detail::registerLJS8HeightFolder(
            reference_path,
            folder_path,
            device_settings,
            settings,
            output_folder,
            luminance_folder,
            luminance_output_folder
        );
    }

    template <RegistrationType Type>
        requires (Type == RegistrationType::LJS8_LUMINANCE)
    RegistrationLJS8LuminanceResult registerImage(
        const std::string& source_path,
        const std::string& reference_path,
        const RegistrationLJS8LuminanceSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& height_path=""
    ) {
        return detail::registerLJS8Luminance(
            source_path,
            reference_path,
            device_settings,
            settings,
            height_path
        );
    }
    template <RegistrationType Type>
        requires (Type == RegistrationType::LJS8_LUMINANCE)
    void registerFolder(
        const std::string& reference_path,
        const std::string& folder_path,
        const RegistrationLJS8LuminanceSettings& device_settings,
        const RegistrationSettings& settings,
        const std::string& output_folder="",
        const std::string& height_folder ="",
        const std::string& height_output_folder =""
    ) {
        detail::registerLJS8LuminanceFolder(
            reference_path,
            folder_path,
            device_settings,
            settings,
            output_folder,
            height_folder,
            height_output_folder
        );
    }
}