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
#ifdef FAST_CALIB_WITH_ROS
#include "CustomMsg.h"
#include <pcl_conversions/pcl_conversions.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#endif
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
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
        string bag_path   = params.bag_path;
        string image_path = params.image_path;
        string lidar_topic = params.lidar_topic;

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
#ifndef FAST_CALIB_WITH_ROS
        (void)bag_path;
        (void)lidar_topic;
        ROS_ERROR_STREAM("lidar_export_dir is required; rosbag input needs the ROS build");
#else
        // 先检查包是否存在
        std::fstream file_;
        file_.open(bag_path, ios::in);
        if (!file_)
        {
            std::string msg = "Loading the rosbag " + bag_path + " failed";
            ROS_ERROR_STREAM(msg.c_str());
            return;
        }
        ROS_INFO("Loading the rosbag %s", bag_path.c_str());

        rosbag::Bag bag;
        try {
            bag.open(bag_path, rosbag::bagmode::Read);
        } catch (rosbag::BagException &e) {
            ROS_ERROR_STREAM("LOADING BAG FAILED: " << e.what());
            return;
        }

        std::vector<string> lidar_topic_vec = {lidar_topic};
        rosbag::View view(bag, rosbag::TopicQuery(lidar_topic_vec));
        std::uint32_t scan_id = 0;

        // 累计读取
        for (const rosbag::MessageInstance &m : view)
        {
            // 1) Livox 自定义消息（含 line 字段）
            if (auto livox_custom_msg = m.instantiate<livox_ros_driver::CustomMsg>())
            {
                const std::uint32_t current_scan_id = scan_id++;
                lidar_type_ = LiDARType::Solid;
                cloud_input_->reserve(cloud_input_->size() + livox_custom_msg->point_num);
                for (uint32_t i = 0; i < livox_custom_msg->point_num; ++i)
                {
                    Common::Point p;
                    p.x = livox_custom_msg->points[i].x;
                    p.y = livox_custom_msg->points[i].y;
                    p.z = livox_custom_msg->points[i].z;
                    p.intensity = static_cast<float>(livox_custom_msg->points[i].reflectivity);
                    // Livox 的 CustomPoint 有 line 字段（uint8 / uint16 视版本而定）
                    p.ring = static_cast<std::uint16_t>(livox_custom_msg->points[i].line);
                    p.scan_id = current_scan_id;
                    cloud_input_->push_back(p);
                }
                continue;
            }

            // 2) 机械雷达 / 通用 PointCloud2
            if (auto pcl_msg = m.instantiate<sensor_msgs::PointCloud2>())
            {
                const std::uint32_t current_scan_id = scan_id++;
                // 优先判断是否有 ring 字段
                bool has_ring = false;
                bool has_intensity = false;
                bool has_reflectivity = false;
                for (const auto &f : pcl_msg->fields)
                {
                    // if (f.name == "ring") { has_ring = true; break; }
                    if (f.name == "ring") has_ring = true;
                    if (f.name == "intensity") has_intensity = true;
                    if (f.name == "reflectivity") has_reflectivity = true;
                }

                // 使用 iterator 安全读取
                sensor_msgs::PointCloud2ConstIterator<float> it_x(*pcl_msg, "x");
                sensor_msgs::PointCloud2ConstIterator<float> it_y(*pcl_msg, "y");
                sensor_msgs::PointCloud2ConstIterator<float> it_z(*pcl_msg, "z");

                // ring 可能不存在：不存在时用 0xFFFF 表示未知
                std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<std::uint16_t>> it_ring_ptr;
                std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> it_intensity_ptr;
                if (has_ring)
                {
                    it_ring_ptr.reset(new sensor_msgs::PointCloud2ConstIterator<std::uint16_t>(*pcl_msg, "ring"));
                    lidar_type_ = LiDARType::Mech;
                }
                else
                {
                    lidar_type_ = LiDARType::Solid;
                }
                if (has_intensity)
                {
                    it_intensity_ptr.reset(new sensor_msgs::PointCloud2ConstIterator<float>(*pcl_msg, "intensity"));
                }
                else if (has_reflectivity)
                {
                    it_intensity_ptr.reset(new sensor_msgs::PointCloud2ConstIterator<float>(*pcl_msg, "reflectivity"));
                }

                const size_t n = static_cast<size_t>(pcl_msg->width) * pcl_msg->height;
                cloud_input_->reserve(cloud_input_->size() + n);

                // cout << "Loading PointCloud2 with " << n << " points. Has ring: " << has_ring << endl;

                for (size_t i = 0; i < n; ++i, ++it_x, ++it_y, ++it_z)
                {
                    Common::Point p;
                    p.x = *it_x;
                    p.y = *it_y;
                    p.z = *it_z;

                    if (has_ring)
                    {
                        // 解引用 ring 迭代器并前进
                        p.ring = **it_ring_ptr;
                        ++(*it_ring_ptr);
                        // if (i % 32 == 0) cout << "ring: " << p.ring << endl;
                        // if (i % 32 == 1) cout << "ring: " << p.ring << endl;
                    }
                    else
                    {
                        p.ring = 0xFFFF; // 未知线号
                    }
                    if (it_intensity_ptr)
                    {
                        p.intensity = **it_intensity_ptr;
                        ++(*it_intensity_ptr);
                    }
                    else
                    {
                        p.intensity = 0.0f;
                    }
                    p.scan_id = current_scan_id;

                    cloud_input_->push_back(p);
                }
                continue;
            }

            // 其他类型忽略
        }

        ROS_INFO("Loaded %zu points from the rosbag.", cloud_input_->size());
#endif
    }

private:
    // Reads the SDK station-B export (schema hscalib-b-export-v1): export.json
    // lists raw Livox CustomMsg payloads. Frames are stably ordered by
    // timestamp, as rosbag::View returned them when this data went through a
    // bag, and every field maps exactly like the livox_ros_driver path above.
    void loadHscalibExport(const std::string& directory)
    {
        namespace fs = std::filesystem;
        const fs::path root = fs::weakly_canonical(fs::absolute(directory));
        cv::FileStorage manifest((root / "export.json").string(),
                                 cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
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
