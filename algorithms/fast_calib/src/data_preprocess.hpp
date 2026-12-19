/* 
Developer: Chunran Zheng <zhengcr@connect.hku.hk>

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef DATA_PREPROCESS_HPP
#define DATA_PREPROCESS_HPP

#include <Eigen/Core>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>
#include <string>
#include "common_lib.h"
#include "fast_calib_platform.h"

using namespace std;

enum class LiDARType : int {
    Unknown = 0,
    Solid   = 1,   // 固态（如 Livox）
    Mech    = 2    // 机械式多线
};

class DataPreprocess
{
public:
    // 改成带线号的点云
    pcl::PointCloud<Common::Point>::Ptr cloud_input_;
    cv::Mat img_input_;
    LiDARType lidar_type_{LiDARType::Unknown};
    LiDARType lidarType() const { return lidar_type_; }

    DataPreprocess(Params &params)
        : cloud_input_(new pcl::PointCloud<Common::Point>)
    {
        string image_path = params.image_path;

        // 读图像
        img_input_ = cv::imread(image_path, cv::IMREAD_UNCHANGED);
        if (img_input_.empty())
        {
            std::string msg = "Loading the image " + image_path + " failed";
            ROS_ERROR_STREAM(msg.c_str());
            return;
        }

        if (!params.lidar_export_dir.empty())
        {
            loadHscalibExport(params.lidar_export_dir);
            return;
        }
        ROS_ERROR_STREAM("lidar_export_dir is required");
    }

private:
    // Reads the SDK station-B export (schema hscalib-b-export-v1): export.json
    // lists raw Livox CustomMsg payloads. Frames are stably ordered by
    // timestamp and every field maps exactly like the upstream Livox bag reader
    // that this replaces.
    void loadHscalibExport(const std::string& directory)
    {
        namespace fs = std::filesystem;
        const fs::path root = fs::weakly_canonical(fs::absolute(directory));
        std::ifstream manifest_stream(root / "export.json", std::ios::binary);
        if (!manifest_stream) throw std::runtime_error("Cannot read " + (root / "export.json").string());
        std::string manifest_text((std::istreambuf_iterator<char>(manifest_stream)), std::istreambuf_iterator<char>());
        // SDK exports write timestamp_ns / point_count as strings or as bare JSON integers.  OpenCV
        // reads large bare integers as double (nanosecond timestamps lose precision), so quote them
        // before parsing; unsignedField() then reads the exact decimal text.
        static const std::regex bare_integer(R"re(("(?:timestamp_ns|point_count)"\s*:\s*)(-?[0-9]+)(?=\s*[,}\]]))re");
        manifest_text = std::regex_replace(manifest_text, bare_integer, "$1\"$2\"");
        cv::FileStorage manifest(manifest_text, cv::FileStorage::READ | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_JSON);
        if (!manifest.isOpened()) throw std::runtime_error("Cannot read " + (root / "export.json").string());
        const cv::FileNode top = manifest.root();
        if (!top["schema_version"].isString() ||
            static_cast<std::string>(top["schema_version"]) != "hscalib-b-export-v1" ||
            !top["complete"].isInt() || static_cast<int>(top["complete"]) != 1)
            throw std::runtime_error("incomplete SDK B export");
        auto unsignedField = [](const cv::FileNode& node, const char* name) {
            if (!node.isString() && !node.isInt())
                throw std::runtime_error(std::string("SDK B export field is not an integer: ") + name);
            const std::string text = node.isString() ? static_cast<std::string>(node)
                                                     : std::to_string(static_cast<int>(node));
            std::size_t used = 0;
            const unsigned long long value = std::stoull(text, &used);
            if (used != text.size() || text.empty() || text[0] == '-')
                throw std::runtime_error(std::string("SDK B export field is not an integer: ") + name);
            return static_cast<std::uint64_t>(value);
        };
        struct Frame { std::uint64_t timestamp_ns; fs::path path; };
        std::vector<Frame> frames;
        const cv::FileNode clouds = top["clouds"];
        if (!clouds.isSeq()) throw std::runtime_error("SDK B export has no cloud list");
        for (const auto& item : clouds)
        {
            if (!item["path"].isString()) throw std::runtime_error("SDK B export cloud has no path");
            const fs::path path = fs::weakly_canonical(root / static_cast<std::string>(item["path"]));
            const auto relative = path.lexically_relative(root);
            if (relative.empty() || *relative.begin() == "..")
                throw std::runtime_error("cloud path outside dataset");
            frames.push_back({unsignedField(item["timestamp_ns"], "timestamp_ns"), path});
        }
        std::stable_sort(frames.begin(), frames.end(),
                         [](const Frame& a, const Frame& b) { return a.timestamp_ns < b.timestamp_ns; });

        constexpr std::size_t kHeaderBytes = 16, kPointBytes = 19;
        std::uint32_t scan_id = 0;
        std::size_t total = 0;
        for (const auto& frame : frames)
        {
            std::ifstream stream(frame.path, std::ios::binary);
            if (!stream) throw std::runtime_error("Cannot read " + frame.path.string());
            const std::vector<unsigned char> payload((std::istreambuf_iterator<char>(stream)),
                                                     std::istreambuf_iterator<char>());
            if (payload.size() < kHeaderBytes) throw std::runtime_error("truncated Livox header");
            std::uint32_t count = 0;
            std::memcpy(&count, payload.data() + 8, sizeof(count));  // after uint64 timebase
            if (payload.size() != kHeaderBytes + static_cast<std::size_t>(count) * kPointBytes)
                throw std::runtime_error("Livox point count does not match payload");
            const std::uint32_t current_scan_id = scan_id++;
            lidar_type_ = LiDARType::Solid;
            cloud_input_->reserve(cloud_input_->size() + count);
            for (std::uint32_t i = 0; i < count; ++i)
            {
                // uint32 offset_time, float32 x/y/z, uint8 reflectivity/tag/line (little endian)
                const unsigned char* raw = payload.data() + kHeaderBytes + i * kPointBytes;
                Common::Point p;
                std::memcpy(&p.x, raw + 4, sizeof(float));
                std::memcpy(&p.y, raw + 8, sizeof(float));
                std::memcpy(&p.z, raw + 12, sizeof(float));
                p.intensity = static_cast<float>(raw[16]);
                p.ring = static_cast<std::uint16_t>(raw[18]);
                p.scan_id = current_scan_id;
                cloud_input_->push_back(p);
            }
            total += count;
        }
        if (total == 0 || total != unsignedField(top["point_count"], "point_count"))
            throw std::runtime_error("B point count mismatch");
        ROS_INFO("Loaded %zu points from %zu SDK B export frames.", cloud_input_->size(), frames.size());
    }
};

typedef std::shared_ptr<DataPreprocess> DataPreprocessPtr;

#endif // DATA_PREPROCESS_HPP
