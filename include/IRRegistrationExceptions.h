#pragma once

#include <stdexcept>

namespace IRTools::ImageProcessing {

    class RegistrationSettingsError : public std::runtime_error { public: explicit RegistrationSettingsError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationLJS8DataError : public std::runtime_error { public: explicit RegistrationLJS8DataError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationDownsamplingError : public std::runtime_error { public: explicit RegistrationDownsamplingError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationInputError : public std::runtime_error { public: explicit RegistrationInputError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationICPError : public std::runtime_error { public: explicit RegistrationICPError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationCheckICPFailure : public std::runtime_error { public: explicit RegistrationCheckICPFailure(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationRANSACError : public std::runtime_error { public: explicit RegistrationRANSACError(const std::string& msg) : std::runtime_error(msg) {} };

    class RegistrationRegridError : public std::runtime_error { public: explicit RegistrationRegridError(const std::string& msg) : std::runtime_error(msg) {} };

}