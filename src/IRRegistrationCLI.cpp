
#include <IRImageProcessingDefaults.h>
#include <TiffOperations.h>
#include <IRRegistration.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>


using Tokens = std::vector<std::string>;

class CommandError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// Split a line on whitespace. Backslashes in Windows paths are ordinary characters.
/// Each token owns its text, so the caller may reuse the getline buffer immediately.
inline Tokens generateTokens(std::string_view line) {
    constexpr std::string_view whitespace = " \t\r\n\f\v";
    Tokens tokens;
    auto begin = line.find_first_not_of(whitespace);
    while (begin != line.npos) {
        const auto end = line.find_first_of(whitespace, begin);
        tokens.emplace_back(line.substr(begin, end - begin));
        begin = line.find_first_not_of(whitespace, end);
    }
    return tokens;
}

enum class Mode { Registration, Height, Luminance };
enum class Scope { Single, Folder };
enum class LevelField { VoxelSize, CorrespondenceDistance, MaxIterations };

struct Help {};
struct Exit {};
struct Reset { Mode mode; };

struct AddLevel { IRTools::ImageProcessing::RegistrationLevelSettings level; };
struct DeleteLevel { std::size_t index; };
struct ReplaceLevel { std::size_t index; IRTools::ImageProcessing::RegistrationLevelSettings level; };
struct EditLevel {
    std::size_t index;
    LevelField field;
    std::variant<double, std::uint16_t> value;
};

struct Auxiliary {
    std::string source;
    std::string output;
};
struct Register {
    Scope scope;
    Mode mode;
    std::string source;
    std::string reference;
    std::string output;
    std::optional<Auxiliary> auxiliary;
};

// A parsed scalar command owns its typed value and the member to update.
// No pointer or reference to the live settings is captured while parsing.
template<class S>
struct SetScalar {
    std::function<void(S&)> assign;
};

using SetRegistration = SetScalar<IRTools::ImageProcessing::RegistrationSettings>;
using SetHeight = SetScalar<IRTools::ImageProcessing::RegistrationLJS8HeightSettings>;
using SetLuminance = SetScalar<IRTools::ImageProcessing::RegistrationLJS8LuminanceSettings>;

struct Display { Mode mode; };
struct Import { Mode mode; std::string path; };
struct Export { Mode mode; std::string path; };

using Command = std::variant<Help, Exit, SetRegistration, SetHeight, SetLuminance,
                             AddLevel, DeleteLevel, ReplaceLevel, EditLevel,
                             Reset, Display, Import, Export, Register>;

namespace detail {

template<class T>
T number(std::string_view text, std::string_view field) {
    const auto original = text;
    // from_chars supports a leading minus for signed types, but no leading plus.
    if (text.starts_with('+')) {
        text.remove_prefix(1);
        if (text.starts_with('-')) {
            throw CommandError("Invalid " + std::string(field) + ": " + std::string(original));
        }
    }
    T value{};
    if (!text.empty()) {
        const auto end = text.data() + text.size();
        const auto [ptr, ec] = std::from_chars(text.data(), end, value);
        if (ec == std::errc{} && ptr == end) {
            if constexpr (!std::is_floating_point_v<T>) {
                return value;
            } else if (std::isfinite(value)) {
                return value;
            }
        }
    }
    throw CommandError("Invalid or out-of-range " + std::string(field) + ": " + std::string(original));
}

inline Mode parseMode(std::string_view text) {
    if (text == "registration") return Mode::Registration;
    if (text == "height") return Mode::Height;
    if (text == "luminance") return Mode::Luminance;
    throw CommandError("Unknown mode: " + std::string(text));
}

inline std::string_view trim(std::string_view part) {
    const auto first = part.find_first_not_of(" \t");
    if (first == part.npos) return {};
    return part.substr(first, part.find_last_not_of(" \t") - first + 1);
}

// Only a CSV argument may span tokens. Preserve intervening spaces so "1 2"
// still fails numeric validation instead of being joined into "12".
inline IRTools::ImageProcessing::RegistrationLevelSettings parseLevel(const Tokens& tokens, std::size_t start) {
    std::string joined = tokens.at(start);
    for (auto i = start + 1; i < tokens.size(); ++i) {
        joined += ' ';
        joined += tokens[i];
    }
    const std::string_view text = joined;
    const auto first = text.find(',');
    const auto second = first == text.npos ? text.npos : text.find(',', first + 1);
    if (second == text.npos || text.find(',', second + 1) != text.npos) {
        throw CommandError("Expected voxel_size,correspondence_distance,max_iterations");
    }
    return {
        number<double>(trim(text.substr(0, first)), "voxel_size"),
        number<double>(trim(text.substr(first + 1, second - first - 1)), "correspondence_distance"),
        number<std::uint16_t>(trim(text.substr(second + 1)), "max_iterations")
    };
}

// The parser also accepts externally built token lists, so validate paths here.
inline const std::string& pathToken(const std::string& path) {
    if (path.empty() || path.find_first_of(" \t\r\n\f\v") != path.npos ||
        path.front() == '"' || path.front() == '\'' || path.back() == '"' || path.back() == '\'') {
        throw CommandError("Expected an unquoted path containing no spaces: " + path);
    }
    return path;
}

inline Register parseRegister(const Tokens& t) {
    if (t.size() != 6 && t.size() != 8) {
        throw CommandError("Usage: register single|folder height|luminance source reference output [aux_source aux_output]");
    }
    Scope scope;
    if (t[1] == "single") scope = Scope::Single;
    else if (t[1] == "folder") scope = Scope::Folder;
    else throw CommandError("Unknown registration scope: " + t[1]);

    const auto mode = parseMode(t[2]);
    if (mode == Mode::Registration) throw CommandError("Expected height or luminance");
    Register result{scope, mode, pathToken(t[3]), pathToken(t[4]), pathToken(t[5]), std::nullopt};
    if (t.size() == 8) result.auxiliary = Auxiliary{pathToken(t[6]), pathToken(t[7])};
    return result;
}

inline void sortLevels(std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    // Equal voxel sizes retain their relative order.
    std::ranges::stable_sort(levels, [](const auto& a, const auto& b) {
        return a.voxel_size > b.voxel_size;
    });
}

inline void checkIndex(std::size_t index, const std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    if (index >= levels.size()) {
        throw CommandError("Level index " + std::to_string(index) +
                           " is out of range (level count " + std::to_string(levels.size()) + ")");
    }
}

// A single list of writable fields for each settings type keeps parsing, JSON,
// and reset in agreement. Read-only invalid_value and vector levels are separate.

template<class S, class F>
void fields(F&& f) {
    if constexpr (std::is_same_v<S, IRTools::ImageProcessing::RegistrationSettings>) {
        f("x_pixel_size", &S::x_pixel_size);
        f("y_pixel_size", &S::y_pixel_size);
        f("relative_fitness", &S::relative_fitness);
        f("relative_rmse", &S::relative_rmse);
        f("normal_radius_factor", &S::normal_radius_factor);
        f("robust_scale", &S::robust_scale);
        f("global_voxel_size", &S::global_voxel_size);
        f("ransac_iterations", &S::ransac_iterations);
        f("ransac_confidence", &S::ransac_confidence);
        f("random_seed", &S::random_seed);
        f("min_fitness", &S::min_fitness);
        f("max_plane_rmse", &S::max_plane_rmse);
        f("max_center_shift", &S::max_center_shift);
        f("max_rotation_deg", &S::max_rotation_deg);
        f("min_constraint_ratio", &S::min_constraint_ratio);
        f("global_mode", &S::global_mode);
        f("interpolation_mode", &S::interpolation_mode);
        f("min_point_count", &S::min_point_count);
    } else {
        f("x_raw_pixel_spacing", &S::x_raw_pixel_spacing);
        f("y_raw_pixel_spacing", &S::y_raw_pixel_spacing);
        f("lx_skip", &S::lx_skip);
        f("ly_skip", &S::ly_skip);
        f("ux_skip", &S::ux_skip);
        f("uy_skip", &S::uy_skip);
        if constexpr (std::is_same_v<S, IRTools::ImageProcessing::RegistrationLJS8HeightSettings>) {
            f("height_zero", &S::height_zero);
            f("height_scale", &S::height_scale);
        }
    }
}

// Only operational enum values appear here. These tables serve both the CLI
// and JSON, so an exported spelling is always accepted on import.
template<class E> struct EnumChoice { std::string_view name; E value; };
inline constexpr EnumChoice<IRTools::ImageProcessing::RegistrationGlobalMode> globalModes[] = {
    {"RGM_OFF", IRTools::ImageProcessing::RGM_OFF}, {"RGM_ALWAYS", IRTools::ImageProcessing::RGM_ALWAYS}, {"RGM_ON_FAILURE", IRTools::ImageProcessing::RGM_ON_FAILURE}
};
inline constexpr EnumChoice<IRTools::ImageProcessing::RegistrationInterpolationMode> interpolationModes[] = {
    {"RIM_LINEAR", IRTools::ImageProcessing::RIM_LINEAR}, {"RIM_NEAREST", IRTools::ImageProcessing::RIM_NEAREST}
};

template<class E>
constexpr const auto& choices() {
    if constexpr (std::is_same_v<E, IRTools::ImageProcessing::RegistrationGlobalMode>) return globalModes;
    else return interpolationModes;
}

template<class T>
T parseValue(std::string_view token, std::string_view field) {
    if constexpr (std::is_enum_v<T>) {
        for (const auto& choice : choices<T>()) {
            if (choice.name == token) return choice.value;
        }
        throw CommandError("Unknown " + std::string(field) + ": " + std::string(token));
    } else if constexpr (std::is_same_v<T, std::optional<double>>) {
        if (token == "null") return std::nullopt;
        return number<double>(token, field);
    } else {
        return number<T>(token, field);
    }
}

template<class S>
SetScalar<S> parseSetting(std::string_view key, std::string_view token) {
    SetScalar<S> result;
    fields<S>([&](std::string_view name, auto member) {
        if (name != key) return;
        using T = std::remove_cvref_t<decltype(std::declval<S&>().*member)>;
        const T value = parseValue<T>(token, name);
        result.assign = [member, value](S& target) { target.*member = value; };
    });
    if (!result.assign) {
        throw CommandError("Unknown or read-only setting: " + std::string(key));
    }
    return result;
}

inline Command parseLevelCommand(const Tokens& tokens) {
    if (tokens.size() < 5) throw CommandError("Expected a levels action and its arguments");
    const auto& action = tokens[3];
    if (action == "add") return AddLevel{parseLevel(tokens, 4)};
    if (action == "delete" && tokens.size() == 5) {
        return DeleteLevel{number<std::size_t>(tokens[4], "level_index")};
    }
    if (action != "set" || tokens.size() < 6) {
        throw CommandError("Invalid levels command. Type help for usage.");
    }

    const auto index = number<std::size_t>(tokens[4], "level_index");
    const auto& field = tokens[5];
    if (field == "voxel_size" || field == "correspondence_distance" || field == "max_iterations") {
        if (tokens.size() != 7) throw CommandError("Expected one value for " + field);
        if (field == "max_iterations") {
            return EditLevel{index, LevelField::MaxIterations, number<std::uint16_t>(tokens[6], field)};
        }
        const auto which = field == "voxel_size" ? LevelField::VoxelSize : LevelField::CorrespondenceDistance;
        return EditLevel{index, which, number<double>(tokens[6], field)};
    }
    return ReplaceLevel{index, parseLevel(tokens, 5)};
}

} // namespace detail

/**
 * @brief Parses an entire command without changing the live settings.
 * @throws CommandError for an unknown command, field, enum, invalid number, or
 *         wrong argument count. Level index bounds depend on the current vector
 *         and are checked by runCommand immediately before applying the edit.
 */
inline Command parseCommand(const Tokens& tokens) {
    if (tokens.empty()) throw CommandError("Empty command");
    const auto& verb = tokens.front();
    if (verb == "register") return detail::parseRegister(tokens);
    if (verb == "help" && tokens.size() == 1) return Help{};
    if (verb == "exit" && tokens.size() == 1) return Exit{};
    if (verb != "settings" || tokens.size() < 3) {
        throw CommandError("Invalid command. Type help for usage.");
    }

    const auto mode = detail::parseMode(tokens[1]);
    const auto& action = tokens[2];
    if (action == "reset" && tokens.size() == 3) return Reset{mode};
    if (action == "display" && tokens.size() == 3) return Display{mode};
    if (action == "import" && tokens.size() == 4) return Import{mode, detail::pathToken(tokens[3])};
    if (action == "export" && tokens.size() == 4) return Export{mode, detail::pathToken(tokens[3])};
    if (action == "levels" && mode == Mode::Registration) return detail::parseLevelCommand(tokens);
    if (action == "set" && tokens.size() == 5) {
        const auto& id = tokens[3];
        const auto& value = tokens[4];
        switch (mode) {
        case Mode::Registration: return detail::parseSetting<IRTools::ImageProcessing::RegistrationSettings>(id, value);
        case Mode::Height: return detail::parseSetting<IRTools::ImageProcessing::RegistrationLJS8HeightSettings>(id, value);
        case Mode::Luminance: return detail::parseSetting<IRTools::ImageProcessing::RegistrationLJS8LuminanceSettings>(id, value);
        }
    }
    throw CommandError("Invalid settings command. Type help for usage.");
}

namespace detail {

// The device structs contain a const invalid_value. Copy their writable fields
// individually so resets and imports work with the original type declarations.
template<class S>
void commit(S& destination, S value) {
    if constexpr (std::is_same_v<S, IRTools::ImageProcessing::RegistrationSettings>) {
        sortLevels(value.levels);
        destination = std::move(value);
    } else {
        if (destination.invalid_value != value.invalid_value) {
            throw CommandError("invalid_value differs from the device's read-only value");
        }
        fields<S>([&](std::string_view, auto member) { destination.*member = value.*member; });
    }
}

using Json = nlohmann::json;

template<class T>
Json encode(const T& value) {
    if constexpr (std::is_enum_v<T>) {
        for (const auto& choice : choices<T>()) {
            if (choice.value == value) return std::string(choice.name);
        }
        throw CommandError("Settings contain an invalid enum value");
    } else if constexpr (std::is_same_v<T, std::optional<double>>) {
        return value ? encode(*value) : Json(nullptr);
    } else {
        if constexpr (std::is_floating_point_v<T>) {
            if (!std::isfinite(value)) throw CommandError("Cannot export a non-finite setting");
        }
        return value;
    }
}

template<class T>
T decode(const Json& value, std::string_view field) {
    if constexpr (std::is_enum_v<T>) {
        if (value.is_string()) return parseValue<T>(value.get_ref<const std::string&>(), field);
    } else if constexpr (std::is_same_v<T, std::optional<double>>) {
        if (value.is_null()) return std::nullopt;
        return decode<double>(value, field);
    } else {
        // Use the same checked conversions as the CLI. A direct get<uint8_t>()
        // can narrow before we get a chance to detect overflow.
        if (std::is_integral_v<T> ? value.is_number_integer() : value.is_number()) {
            return number<T>(value.dump(), field);
        }
    }
    throw CommandError("Wrong JSON type for " + std::string(field));
}

template<class S>
Json document(const char* root, const S& settings) {
    Json body = Json::object();
    fields<S>([&](const char* name, auto member) { body[name] = encode(settings.*member); });
    if constexpr (std::is_same_v<S, IRTools::ImageProcessing::RegistrationSettings>) {
        auto& levels = body["levels"] = Json::array();
        for (const auto& level : settings.levels) {
            levels.push_back({{"voxel_size", encode(level.voxel_size)},
                              {"correspondence_distance", encode(level.correspondence_distance)},
                              {"max_iterations", level.max_iterations}});
        }
    } else {
        body["invalid_value"] = settings.invalid_value;
    }
    return Json{{root, std::move(body)}};
}

inline Json readDocument(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw CommandError("Cannot open settings file: " + path.string());
    return Json::parse(file); // Parse the entire document, including trailing input.
}

template<class S>
void importSettings(const std::string& path, const char* root, S& live) {
    try {
        const Json doc = readDocument(path);
        if (!doc.is_object() || doc.size() != 1 || !doc.contains(root) || !doc.at(root).is_object()) {
            throw CommandError("Expected one JSON object named '" + std::string(root) + "'");
        }

        const Json& body = doc.at(root);
        S next = live; // No changes reach the running application until all fields validate.
        std::size_t expected = 1; // "levels" or "invalid_value" plus all the scalar members.
        fields<S>([&](const char* name, auto member) {
            using T = std::remove_cvref_t<decltype(next.*member)>;
            next.*member = decode<T>(body.at(name), name);
            ++expected;
        });

        if constexpr (std::is_same_v<S, IRTools::ImageProcessing::RegistrationSettings>) {
            const auto& rows = body.at("levels");
            if (!rows.is_array()) throw CommandError("levels must be an array");
            next.levels.clear();
            next.levels.reserve(rows.size());
            for (const auto& row : rows) {
                if (!row.is_object() || row.size() != 3) {
                    throw CommandError("Each level must contain exactly three fields");
                }
                next.levels.push_back({
                    decode<double>(row.at("voxel_size"), "voxel_size"),
                    decode<double>(row.at("correspondence_distance"), "correspondence_distance"),
                    decode<std::uint16_t>(row.at("max_iterations"), "max_iterations")
                });
            }
        } else {
            using T = std::remove_cv_t<decltype(next.invalid_value)>;
            if (decode<T>(body.at("invalid_value"), "invalid_value") != live.invalid_value) {
                throw CommandError("invalid_value differs from the device's read-only value");
            }
        }
        if (body.size() != expected) throw CommandError("Unexpected settings field");
        commit(live, std::move(next));
    } catch (const Json::exception& e) {
        throw CommandError("Invalid settings file '" + path + "': " + e.what());
    }
}

// A failed write leaves any previous export intact. A private staging directory
// in the same parent gives concurrent exports distinct temporary files.
inline void writeDocument(const std::filesystem::path& path, const Json& doc) {
    namespace fs = std::filesystem;
    fs::path staging;
    for (std::size_t i = 0; ; ++i) {
        staging = path;
        staging += ".export-" + std::to_string(i);
        if (fs::create_directory(staging)) break;
    }
    const fs::path temp = staging / "settings.json";
    std::error_code ignored;
    try {
        std::ofstream file(temp, std::ios::binary);
        file << doc.dump(2) << '\n';
        file.close();
        if (!file) throw CommandError("Failed to write settings file: " + path.string());
        fs::rename(temp, path);
    } catch (...) {
        fs::remove(temp, ignored);
        fs::remove(staging, ignored);
        throw;
    }
    fs::remove(staging, ignored);
}

inline void apply(const AddLevel& c, std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    levels.push_back(c.level);
    sortLevels(levels);
}

inline void apply(const DeleteLevel& c, std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    checkIndex(c.index, levels);
    levels.erase(levels.begin() + static_cast<std::ptrdiff_t>(c.index));
}

inline void apply(const ReplaceLevel& c, std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    checkIndex(c.index, levels);
    levels[c.index] = c.level;
    sortLevels(levels);
}

inline void apply(const EditLevel& c, std::vector<IRTools::ImageProcessing::RegistrationLevelSettings>& levels) {
    checkIndex(c.index, levels);
    auto& level = levels[c.index];
    switch (c.field) {
    case LevelField::VoxelSize:
        level.voxel_size = std::get<double>(c.value);
        sortLevels(levels);
        break;
    case LevelField::CorrespondenceDistance:
        level.correspondence_distance = std::get<double>(c.value);
        break;
    case LevelField::MaxIterations:
        level.max_iterations = std::get<std::uint16_t>(c.value);
        break;
    }
}

// All paths (including both optional auxiliary paths) are available in request.
// Replace each marked branch with your entry point when its signature is ready.
inline void runRegistration(const Register& request,
                            [[maybe_unused]] const IRTools::ImageProcessing::RegistrationSettings& settings,
                            [[maybe_unused]] const IRTools::ImageProcessing::RegistrationLJS8HeightSettings& height_settings,
                            [[maybe_unused]] const IRTools::ImageProcessing::RegistrationLJS8LuminanceSettings& luminance_settings) {
    // request.auxiliary, when present, always describes the opposite modality.
    if (request.scope == Scope::Single) {
        if (request.mode == Mode::Height) {
            // gather arguments for registration
            const std::string& source_path = request.source;
            const std::string& reference_path = request.reference;
            const auto& device_settings = height_settings;
            const std::string& luminance_path = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().source;

            // perform registration
            const auto& registration_result = IRTools::ImageProcessing::registerImage<IRTools::ImageProcessing::RegistrationType::LJS8_HEIGHT>(
                source_path,
                reference_path,
                device_settings,
                settings,
                luminance_path
            );

            // save the main output of registration
            const std::string& main_save_path = request.output;
            IRTools::tiff::saveTiff16Bit(
                main_save_path,
                registration_result.data.get(),
                registration_result.height,
                registration_result.width
            );

            // if the auxiliary input is valid, save it as well
            if (request.auxiliary != std::nullopt) {
                const std::string& aux_save_path = request.auxiliary.value().output;
                IRTools::tiff::saveTiff8Bit(
                    aux_save_path,
                    registration_result.luminance_data->get(),
                    registration_result.height,
                    registration_result.width
                );
            }
        }
        // Mode::Luminance
        else {
            // gather arguments for registration
            const std::string& source_path = request.source;
            const std::string& reference_path = request.reference;
            const auto& device_settings = luminance_settings;
            const std::string& luminance_path = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().source;

            // perform registration
            const auto& registration_result = IRTools::ImageProcessing::registerImage<IRTools::ImageProcessing::RegistrationType::LJS8_LUMINANCE>(
                source_path,
                reference_path,
                device_settings,
                settings,
                luminance_path
            );

            // save the main output of registration
            const std::string& main_save_path = request.output;
            // 8-bit tiff for luminance
            IRTools::tiff::saveTiff8Bit(
                main_save_path,
                registration_result.data.get(),
                registration_result.height,
                registration_result.width
            );

            // if the auxiliary input is valid, save it as well
            if (request.auxiliary != std::nullopt) {
                const std::string& aux_save_path = request.auxiliary.value().output;
                // 16-bit tiff for height
                IRTools::tiff::saveTiff16Bit(
                    aux_save_path,
                    registration_result.height_data->get(),
                    registration_result.height,
                    registration_result.width
                );
            }
        }
    }
    // register folder functionality
    else {
        if (request.mode == Mode::Height) {
            const std::string& reference_path = request.reference;
            const std::string& folder_path = request.source;
            const auto& device_settings = height_settings;
            const std::string& output_folder = request.output;
            const std::string& luminance_folder = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().source;
            const std::string& luminance_output_folder = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().output;

            IRTools::ImageProcessing::registerFolder<IRTools::ImageProcessing::RegistrationType::LJS8_HEIGHT>(
                reference_path,
                folder_path,
                device_settings,
                settings,
                output_folder,
                luminance_folder,
                luminance_output_folder
            );
        }
        // Mode::Luminance
        else {
            const std::string& reference_path = request.reference;
            const std::string& folder_path = request.source;
            const auto& device_settings = luminance_settings;
            const std::string& output_folder = request.output;
            const std::string& height_folder = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().source;
            const std::string& height_output_folder = request.auxiliary == std::nullopt
                ? ""
                : request.auxiliary.value().output;

            IRTools::ImageProcessing::registerFolder<IRTools::ImageProcessing::RegistrationType::LJS8_LUMINANCE>(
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
}

inline constexpr std::string_view helpText = R"(exit
help
settings <mode> set <id> <value>
settings <mode> reset
settings <mode> display
settings <mode> export <json_path>
settings <mode> import <json_path>
settings registration levels add <voxel_size>,<correspondence_distance>,<max_iterations>
settings registration levels set <index> <voxel_size>,<correspondence_distance>,<max_iterations>
settings registration levels set <index> <voxel_size|correspondence_distance|max_iterations> <value>
settings registration levels delete <index>
register single <height|luminance> <source> <reference> <output_file> [<aux_source> <aux_output>]
register folder <height|luminance> <source_dir> <reference> <output_dir> [<aux_dir> <aux_output_dir>]

Settings modes: registration, height, luminance. Use display to see field names and values.
Level indices start at 0 in descending voxel_size order. Editing voxel_size may change an index.
global_mode: RGM_OFF, RGM_ALWAYS, RGM_ON_FAILURE. interpolation_mode: RIM_LINEAR, RIM_NEAREST.
Use null to clear robust_scale. The device invalid_value is read-only.
Paths are single unquoted tokens. Auxiliary paths must be supplied together.
)";

template<class... F> struct Visitor : F... { using F::operator()...; };
template<class... F> Visitor(F...) -> Visitor<F...>;

} // namespace detail

/**
 * @brief Executes one parsed command against the caller's live settings objects.
 * @return False for exit. True for a successfully completed command that keeps the CLI running.
 * @throws CommandError for invalid data, an out-of-range index, or a registration stub.
 * @throws std::filesystem::filesystem_error if an export filesystem operation fails.
 */
inline bool runCommand(const Command& command, IRTools::ImageProcessing::RegistrationSettings& settings,
                       IRTools::ImageProcessing::RegistrationLJS8HeightSettings& height_settings,
                       IRTools::ImageProcessing::RegistrationLJS8LuminanceSettings& luminance_settings,
                       std::ostream& out = std::cout) {
    // The same selection drives reset, display and JSON I/O.
    const auto withMode = [&](Mode mode, auto operation) {
        switch (mode) {
        case Mode::Registration: operation("registration", settings, RegistrationDefaultSettings); break;
        case Mode::Height: operation("height", height_settings, RegistrationHeightDefaultSettings); break;
        case Mode::Luminance: operation("luminance", luminance_settings, RegistrationLuminanceDefaultSettings); break;
        }
    };

    bool keepRunning = true;
    std::visit(detail::Visitor{
        [&](Exit) { keepRunning = false; },
        [&](Help) { out << detail::helpText; },
        [&](const SetRegistration& c) { c.assign(settings); },
        [&](const SetHeight& c) { c.assign(height_settings); },
        [&](const SetLuminance& c) { c.assign(luminance_settings); },
        [&](const AddLevel& c) { detail::apply(c, settings.levels); },
        [&](const DeleteLevel& c) { detail::apply(c, settings.levels); },
        [&](const ReplaceLevel& c) { detail::apply(c, settings.levels); },
        [&](const EditLevel& c) { detail::apply(c, settings.levels); },
        [&](Reset c) {
            withMode(c.mode, [](const char*, auto& live, const auto& defaults) {
                detail::commit(live, defaults);
            });
        },
        [&](Display c) {
            withMode(c.mode, [&](const char* key, const auto& live, const auto&) {
                out << detail::document(key, live).dump(2) << '\n';
            });
        },
        [&](const Export& c) {
            withMode(c.mode, [&](const char* key, const auto& live, const auto&) {
                detail::writeDocument(c.path, detail::document(key, live));
            });
        },
        [&](const Import& c) {
            withMode(c.mode, [&](const char* key, auto& live, const auto&) {
                detail::importSettings(c.path, key, live);
            });
        },
        [&](const Register& c) {
            detail::runRegistration(c, settings, height_settings, luminance_settings);
        }
    }, command);
    return keepRunning;
}

/*
void testSingle(const std::string &reference) {
    struct HeightData {
        uint32_t width;
        uint32_t height;
        std::unique_ptr<uint16_t[]> data;
        std::unique_ptr<double[]> scaled_data;
        std::vector<bool> valid_bitmap;
    } reference_data{};

    // open the source file
    IRTools::tiff::loadTiff16Bit(reference, reference_data.data, reference_data.width, reference_data.height);

    // allocate required bitmap elements
    reference_data.valid_bitmap.resize(reference_data.width * reference_data.height);

    // get height scale and height zero
    const double height_scale = 2.4;
    const double height_zero = 32678;

    // populate source bitmap and scaled data
    for (size_t i = 0; i < reference_data.width * reference_data.height; i++)
        // if the data value is non-zero, set it as valid within the bitmap
        if (reference_data.data[i] != 0)
            reference_data.valid_bitmap.at(i) = true;

    struct ShiftAmount {
        size_t sx;
        size_t sy;
    };

    // test params
    constexpr size_t SHIFTS_NUM = 4;
    constexpr std::array<ShiftAmount, SHIFTS_NUM> shifts = {
        ShiftAmount{.sx = 0, .sy = 0},
        ShiftAmount{.sx = 0, .sy = 10},
        ShiftAmount{.sx = 10, .sy = 0},
        ShiftAmount{.sx = 10, .sy = 10}
    };

    // print test params
    std::cout << "TEST: testing input \'" << reference << "\' on shift amounts: [";
    for (size_t i = 0; i < SHIFTS_NUM; i++) {
        if (i > 0) std::cout << " ";
        std::cout << "(" << shifts[i].sx << "," << shifts[i].sy << ")";
        if (i < SHIFTS_NUM - 1) std::cout << ", ";
    }
    std::cout << "]" << std::endl;

    // metrics for test
    double sum_rmse_scaled = 0.0;
    double min_rmse_scaled = std::numeric_limits<double>::infinity();
    double max_rmse_scaled = -std::numeric_limits<double>::infinity();
    double sum_rmse_unscaled = 0.0;
    double min_rmse_unscaled = std::numeric_limits<double>::infinity();
    double max_rmse_unscaled = -std::numeric_limits<double>::infinity();
    uint32_t mismatched_points = 0;

    // buffer for shifted data
    bool is_clean = true;
    const size_t size = reference_data.width * reference_data.height;
    std::unique_ptr<uint16_t[]> shifted = std::make_unique<uint16_t[]>(size);

    // run each test
    for (const auto& shift : shifts) {
        // clear the shifted buffer if it is dirty
        if (is_clean)
            is_clean = false;
        else
            memset(shifted.get(), 0, size * sizeof(uint16_t));

        const size_t dx = shift.sx;
        const size_t dy = shift.sy;

        // populate the shifted buffer according to the shift
        for (size_t y = 0; y < reference_data.height; y++) {
            for (size_t x = 0; x < reference_data.width; x++) {
                const size_t xdest = x + dx;
                const size_t ydest = y + dy;

                // if the shifted data is in bounds, save it to the shifted buffer
                if (xdest < reference_data.width && ydest < reference_data.height) {
                    const size_t dest_index = ydest * reference_data.width + xdest;
                    const size_t src_index = y * reference_data.width + x;

                    shifted[dest_index] = reference_data.data[src_index];
                }
            }
        }

        // save the shifted heightmap to disk
        const std::string shifted_path = "shifted_temp.tiff";
        IRTools::tiff::saveTiff16Bit(shifted_path, shifted.get(), reference_data.height, reference_data.width);

        // run registration using the shift as the source
        const auto result = IRTools::ImageProcessing::registerImage<IRTools::ImageProcessing::RegistrationType::LJS8_HEIGHT>(shifted_path, reference, {}, settings);

        // ensure that the image dimensions match up
        if (bool width_mismatch = result.width != reference_data.width, height_mismatch = result.height != reference_data.height;
            width_mismatch || height_mismatch) {
            std::cout << "TEST ERROR: " <<
                (width_mismatch
                ? (height_mismatch
                    ? "result width and height do not match with source image width and height"
                    : "result height does not match with source image height")
                : "result width does not match with source image width")
            << std::endl;
            return;
        }

        // sums of rmse for scaled and unscaled values
        double se_scaled = 0.0;
        double se_unscaled = 0.0;
        uint32_t n = 0;
        uint32_t matched = 0;

        // buffer to save for testing
        std::unique_ptr<uint16_t[]> buff = std::make_unique<uint16_t[]>(size);

        // check each valid data point, taking note of any data points whose validness doesn't match
        for (size_t i = 0; i < size; i++) {
            const bool source_valid = reference_data.valid_bitmap.at(i);
            const bool shifted_valid = result.valid_map.check(i);

            if (shifted_valid) {
                const double shifted_scaled = result.data[i];
                const auto shifted_unscaled = static_cast<uint16_t>(std::round(shifted_scaled / height_scale + height_zero));

                buff[i] = shifted_unscaled;
            }

            if (source_valid == shifted_valid)
                matched++;
            else
                mismatched_points++;

            if (source_valid && shifted_valid) {
                n++;

                const uint16_t source_unscaled = reference_data.data[i];
                const double source_scaled = (static_cast<double>(source_unscaled) - static_cast<double>(height_zero)) * height_scale;

                const double shifted_scaled = result.data[i];
                const auto shifted_unscaled = static_cast<uint16_t>(std::round(shifted_scaled / height_scale + height_zero));

                const double diff_unscaled = shifted_unscaled - source_unscaled;
                const double diff_scaled = shifted_scaled - source_scaled;

                se_unscaled += diff_unscaled * diff_unscaled;
                se_scaled += diff_scaled * diff_scaled;
            }
        }

        double rmse_scaled = std::sqrt(se_scaled / static_cast<double>(n));
        double rmse_unscaled = std::sqrt(se_unscaled / static_cast<double>(n));

        // update min rmse
        if (rmse_scaled < min_rmse_scaled) min_rmse_scaled = rmse_scaled;
        if (rmse_unscaled < min_rmse_unscaled) min_rmse_unscaled = rmse_unscaled;

        // update max rmse
        if (rmse_scaled > max_rmse_scaled) max_rmse_scaled = rmse_scaled;
        if (rmse_unscaled > max_rmse_unscaled) max_rmse_unscaled = rmse_unscaled;

        // update rmse sum
        sum_rmse_scaled += rmse_scaled;
        sum_rmse_unscaled += rmse_unscaled;

        IRTools::tiff::saveTiff16Bit("height_out_temp.tiff", buff.get(), reference_data.height, reference_data.width);

        DEBUG_LOG("TEST: done with test for shift (" << shift.sx << "," << shift.sy << "), got " << n << " matched points and scaled RMSE " << rmse_scaled << " and unscaled RMSE " << rmse_unscaled);
    }

    // print results
    std::cout << std::fixed << std::setprecision(6);

    std::cout << "\n========== REGISTRATION RMSE STATISTICS ==========\n";

    std::cout << std::left << std::setw(15) << "Metric"
              << std::right << std::setw(18) << "Scaled"
              << std::setw(18) << "Unscaled" << '\n';

    std::cout << std::string(51, '-') << '\n';

        std::cout << std::left << std::setw(15) << "Average RMSE"
                  << std::right << std::setw(18) << sum_rmse_scaled / SHIFTS_NUM
                  << std::setw(18) << sum_rmse_unscaled / SHIFTS_NUM << '\n';

        std::cout << std::left << std::setw(15) << "Minimum RMSE"
                  << std::right << std::setw(18) << min_rmse_scaled
                  << std::setw(18) << min_rmse_unscaled << '\n';

        std::cout << std::left << std::setw(15) << "Maximum RMSE"
                  << std::right << std::setw(18) << max_rmse_scaled
                  << std::setw(18) << max_rmse_unscaled << '\n';

    std::cout << "==================================================\n";
}*/

int main() {
    IRTools::ImageProcessing::RegistrationSettings settings = RegistrationDefaultSettings;
    IRTools::ImageProcessing::RegistrationLJS8HeightSettings height_settings = RegistrationHeightDefaultSettings;
    IRTools::ImageProcessing::RegistrationLJS8LuminanceSettings luminance_settings = RegistrationLuminanceDefaultSettings;

    std::cout << "Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved." << std::endl;
    std::cout << "ImageProcessing>>";

    std::string line;
    while (std::getline(std::cin, line)) {
        try {
            const auto tokens = generateTokens(line);
            if (tokens.empty()) continue;

            const auto command = parseCommand(tokens);
            if (!runCommand(command, settings, height_settings, luminance_settings)) {
                break;  // exit
            }
        } catch (const std::exception& e) {
            std::cout << "Error: " << e.what() << '\n';
        }

        std::cout << "ImageProcessing>>";
    }

    return 0;
}