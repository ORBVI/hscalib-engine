#include "calibration_options.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <set>
#include <sstream>

namespace {

constexpr std::array<const char*, 4> kRoles{{"front", "right", "rear", "left"}};

bool Fail(const std::string& value, std::string* reason) {
    if (reason != nullptr) *reason = value;
    return false;
}

bool ParseInt(const std::string& value, int* output) {
    if (output == nullptr || value.empty()) return false;
    std::size_t parsed = 0;
    try {
        const long long result = std::stoll(value, &parsed, 10);
        if (parsed != value.size() || result < std::numeric_limits<int>::min() ||
            result > std::numeric_limits<int>::max()) {
            return false;
        }
        *output = static_cast<int>(result);
        return true;
    } catch (...) {
        return false;
    }
}

bool ParseDouble(const std::string& value, double* output) {
    if (output == nullptr || value.empty()) return false;
    std::size_t parsed = 0;
    try {
        const double result = std::stod(value, &parsed);
        if (parsed != value.size() || !std::isfinite(result)) return false;
        *output = result;
        return true;
    } catch (...) {
        return false;
    }
}

std::string Lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    return value;
}

bool SupportedImage(const std::filesystem::path& path) {
    const std::string extension = Lowercase(path.extension().string());
    return extension == ".pgm" || extension == ".png" ||
           extension == ".jpg" || extension == ".jpeg";
}

std::filesystem::path RoleDirectory(const std::filesystem::path& dataset,
                                    const std::string& role) {
    const auto capture_path = dataset / "frames" / role;
    if (std::filesystem::is_directory(capture_path)) return capture_path;
    return dataset / role;
}

bool NumericKey(const std::string& key, unsigned long long* output) {
    if (key.empty() || output == nullptr) return false;
    std::size_t parsed = 0;
    try {
        const unsigned long long value = std::stoull(key, &parsed, 10);
        if (parsed != key.size()) return false;
        *output = value;
        return true;
    } catch (...) {
        return false;
    }
}

bool KeyLess(const std::string& left, const std::string& right) {
    unsigned long long left_number = 0;
    unsigned long long right_number = 0;
    const bool left_numeric = NumericKey(left, &left_number);
    const bool right_numeric = NumericKey(right, &right_number);
    if (left_numeric && right_numeric) return left_number < right_number;
    if (left_numeric != right_numeric) return left_numeric;
    return left < right;
}

}  // namespace

bool ParseCalibrationOptions(const std::vector<std::string>& arguments,
                             CalibrationOptions* options,
                             std::string* reason) {
    if (options == nullptr) return Fail("options_output_null", reason);
    CalibrationOptions parsed;
    for (std::size_t index = 1; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        const auto read_value = [&]() -> const std::string* {
            if (index + 1 >= arguments.size()) return nullptr;
            return &arguments[++index];
        };
        if (argument == "--dataset") {
            const auto* value = read_value();
            if (value == nullptr) return Fail("dataset_path_required", reason);
            parsed.dataset_path = *value;
        } else if (argument == "--output") {
            const auto* value = read_value();
            if (value == nullptr) return Fail("output_path_required", reason);
            parsed.output_path = *value;
        } else if (argument == "--report") {
            const auto* value = read_value();
            if (value == nullptr) return Fail("report_path_required", reason);
            parsed.report_path = *value;
        } else if (argument == "--target-cols") {
            const auto* value = read_value();
            if (value == nullptr || !ParseInt(*value, &parsed.target_columns))
                return Fail("target_columns_invalid", reason);
        } else if (argument == "--target-rows") {
            const auto* value = read_value();
            if (value == nullptr || !ParseInt(*value, &parsed.target_rows))
                return Fail("target_rows_invalid", reason);
        } else if (argument == "--square-size-mm") {
            const auto* value = read_value();
            if (value == nullptr || !ParseDouble(*value, &parsed.square_size_mm))
                return Fail("square_size_mm_invalid", reason);
        } else if (argument == "--max-images") {
            const auto* value = read_value();
            if (value == nullptr || !ParseInt(*value, &parsed.max_images))
                return Fail("max_images_invalid", reason);
        } else if (argument == "--headless") {
            parsed.headless = true;
        } else if (argument == "--help" || argument == "-h") {
            return Fail("help_requested", reason);
        } else if (!argument.empty() && argument.front() != '-' &&
                   parsed.dataset_path.empty()) {
            // Compatibility with the historical positional dataset argument.
            parsed.dataset_path = argument;
        } else {
            return Fail("unknown_argument:" + argument, reason);
        }
    }

    if (parsed.dataset_path.empty()) return Fail("dataset_path_required", reason);
    if (parsed.target_columns < 3) return Fail("target_columns_invalid", reason);
    if (parsed.target_rows < 3) return Fail("target_rows_invalid", reason);
    if (parsed.square_size_mm <= 0.0)
        return Fail("square_size_mm_invalid", reason);
    if (parsed.max_images < 0) return Fail("max_images_invalid", reason);
    if (parsed.output_path.empty())
        parsed.output_path = parsed.dataset_path / "results" / "tscm_physical.yaml";
    if (parsed.report_path.empty())
        parsed.report_path = parsed.dataset_path / "results" / "tscm_report.json";
    *options = parsed;
    if (reason != nullptr) reason->clear();
    return true;
}

bool DiscoverSynchronizedImageSets(
    const CalibrationOptions& options,
    std::vector<SynchronizedImageSet>* image_sets,
    std::string* reason) {
    if (image_sets == nullptr) return Fail("image_sets_output_null", reason);
    std::array<std::map<std::string, std::filesystem::path>, 4> by_role;
    for (std::size_t role_index = 0; role_index < kRoles.size(); ++role_index) {
        const auto directory = RoleDirectory(options.dataset_path, options.role_directories[role_index]);
        if (!std::filesystem::is_directory(directory))
            return Fail(std::string("role_directory_missing:") + kRoles[role_index], reason);
        for (const auto& entry : std::filesystem::directory_iterator(directory)) {
            if (!entry.is_regular_file() || !SupportedImage(entry.path())) continue;
            const std::string key = entry.path().stem().string();
            if (!by_role[role_index].emplace(key, entry.path()).second)
                return Fail(std::string("duplicate_image_key:") + kRoles[role_index] + ":" + key,
                            reason);
        }
    }

    std::vector<std::string> common_keys;
    for (const auto& item : by_role[0]) {
        bool common = true;
        for (std::size_t role_index = 1; role_index < by_role.size(); ++role_index) {
            common = common && by_role[role_index].count(item.first) == 1U;
        }
        if (common) common_keys.push_back(item.first);
    }
    std::sort(common_keys.begin(), common_keys.end(), KeyLess);
    if (common_keys.empty()) return Fail("no_synchronized_images", reason);

    std::vector<std::string> selected_keys;
    if (options.max_images == 0 ||
        common_keys.size() <= static_cast<std::size_t>(options.max_images)) {
        selected_keys = common_keys;
    } else if (options.max_images == 1) {
        selected_keys.push_back(common_keys.front());
    } else {
        selected_keys.reserve(static_cast<std::size_t>(options.max_images));
        for (int index = 0; index < options.max_images; ++index) {
            const double position =
                static_cast<double>(index) * (common_keys.size() - 1U) /
                static_cast<double>(options.max_images - 1);
            selected_keys.push_back(common_keys[static_cast<std::size_t>(std::llround(position))]);
        }
    }

    image_sets->clear();
    image_sets->reserve(selected_keys.size());
    for (const std::string& key : selected_keys) {
        SynchronizedImageSet image_set;
        image_set.key = key;
        for (std::size_t role_index = 0; role_index < by_role.size(); ++role_index)
            image_set.paths[role_index] = by_role[role_index].at(key);
        image_sets->push_back(std::move(image_set));
    }
    if (reason != nullptr) reason->clear();
    return true;
}

std::string CalibrationUsage() {
    return "Usage: TSCM_Calib --dataset PATH [--output FILE] [--report FILE] "
           "[--target-cols N] [--target-rows N] [--square-size-mm MM] "
           "[--max-images N] [--headless]";
}
