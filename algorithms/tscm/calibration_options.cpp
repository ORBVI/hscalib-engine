#include "calibration_options.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>

namespace {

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

std::vector<std::string> Split(const std::string& value, char separator) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (true) {
        const std::size_t end = value.find(separator, start);
        parts.push_back(value.substr(start, end == std::string::npos ? std::string::npos : end - start));
        if (end == std::string::npos) return parts;
        start = end + 1;
    }
}

bool ValidName(const std::string& name) {
    return !name.empty() && name != "." && name != ".." &&
           name.find_first_of("/\\,:") == std::string::npos;
}

std::size_t IndexOf(const std::vector<std::string>& names, const std::string& name) {
    for (std::size_t i = 0; i < names.size(); ++i)
        if (names[i] == name) return i;
    return names.size();
}

}  // namespace

bool ValidateCameraLayout(const std::vector<std::string>& cameras,
                          const std::vector<std::pair<std::size_t, std::size_t>>& pairs,
                          std::size_t reference, std::string* reason) {
    if (cameras.empty() || cameras.size() > kMaxCameras) return Fail("cameras_invalid", reason);
    std::set<std::string> names;
    for (const auto& name : cameras)
        if (!ValidName(name) || !names.insert(name).second) return Fail("cameras_invalid", reason);
    if (reference >= cameras.size()) return Fail("reference_invalid", reason);
    std::set<std::pair<std::size_t, std::size_t>> seen;
    for (const auto& pair : pairs) {
        if (pair.first >= cameras.size() || pair.second >= cameras.size() || pair.first == pair.second ||
            !seen.insert(std::minmax(pair.first, pair.second)).second)
            return Fail("pairs_invalid", reason);
    }
    // Every camera must be reachable from the reference through the pairs.
    std::vector<bool> reached(cameras.size(), false);
    reached[reference] = true;
    for (bool progress = true; progress;) {
        progress = false;
        for (const auto& pair : pairs) {
            if (reached[pair.first] != reached[pair.second]) {
                reached[pair.first] = reached[pair.second] = true;
                progress = true;
            }
        }
    }
    for (bool r : reached)
        if (!r) return Fail("pairs_do_not_connect_cameras", reason);
    if (reason != nullptr) reason->clear();
    return true;
}

bool ParseCalibrationOptions(const std::vector<std::string>& arguments,
                             CalibrationOptions* options,
                             std::string* reason) {
    if (options == nullptr) return Fail("options_output_null", reason);
    CalibrationOptions parsed;
    std::string pair_text, reference_name;
    bool pairs_given = false;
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
        } else if (argument == "--cameras") {
            const auto* value = read_value();
            if (value == nullptr) return Fail("cameras_invalid", reason);
            parsed.cameras = Split(*value, ',');
        } else if (argument == "--pairs") {
            const auto* value = read_value();
            if (value == nullptr) return Fail("pairs_invalid", reason);
            pair_text = *value;
            pairs_given = true;
        } else if (argument == "--reference") {
            const auto* value = read_value();
            if (value == nullptr || value->empty()) return Fail("reference_invalid", reason);
            reference_name = *value;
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
    if (parsed.cameras.empty()) return Fail("cameras_required", reason);
    if (parsed.cameras.size() > kMaxCameras) return Fail("cameras_invalid", reason);
    if (parsed.cameras.size() > 1 && !pairs_given) return Fail("pairs_required", reason);
    if (pairs_given && !pair_text.empty()) {
        for (const auto& item : Split(pair_text, ',')) {
            const auto ends = Split(item, ':');
            if (ends.size() != 2) return Fail("pairs_invalid", reason);
            const std::size_t a = IndexOf(parsed.cameras, ends[0]), b = IndexOf(parsed.cameras, ends[1]);
            if (a == parsed.cameras.size() || b == parsed.cameras.size()) return Fail("pairs_invalid", reason);
            parsed.pairs.emplace_back(a, b);
        }
    }
    if (!reference_name.empty()) {
        parsed.reference = IndexOf(parsed.cameras, reference_name);
        if (parsed.reference == parsed.cameras.size()) return Fail("reference_invalid", reason);
    }
    if (!ValidateCameraLayout(parsed.cameras, parsed.pairs, parsed.reference, reason)) return false;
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
    if (options.cameras.empty() || options.cameras.size() > kMaxCameras)
        return Fail("cameras_invalid", reason);
    std::vector<std::map<std::string, std::filesystem::path>> by_role(options.cameras.size());
    for (std::size_t role_index = 0; role_index < options.cameras.size(); ++role_index) {
        const auto directory = RoleDirectory(options.dataset_path, options.cameras[role_index]);
        if (!std::filesystem::is_directory(directory))
            return Fail(std::string("role_directory_missing:") + options.cameras[role_index], reason);
        for (const auto& entry : std::filesystem::directory_iterator(directory)) {
            if (!entry.is_regular_file() || !SupportedImage(entry.path())) continue;
            const std::string key = entry.path().stem().string();
            if (!by_role[role_index].emplace(key, entry.path()).second)
                return Fail(std::string("duplicate_image_key:") + options.cameras[role_index] + ":" + key,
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
        image_set.paths.resize(by_role.size());
        for (std::size_t role_index = 0; role_index < by_role.size(); ++role_index)
            image_set.paths[role_index] = by_role[role_index].at(key);
        image_sets->push_back(std::move(image_set));
    }
    if (reason != nullptr) reason->clear();
    return true;
}

std::string CalibrationUsage() {
    return "Usage: TSCM_Calib --dataset PATH --cameras NAME[,NAME...] --pairs A:B[,A:B...] "
           "[--reference NAME] [--output FILE] [--report FILE] "
           "[--target-cols N] [--target-rows N] [--square-size-mm MM] "
           "[--max-images N] [--headless]\n"
           "  --cameras    image directories (frames/<NAME>/ or <NAME>/), one per camera, in output order\n"
           "  --pairs      cameras that see the board in common frames; they must connect all cameras\n"
           "               (required with more than one camera)\n"
           "  --reference  camera that defines the rig frame (default: the first camera)";
}
