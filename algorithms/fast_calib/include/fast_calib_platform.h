// Platform layer shared by the ROS node and the ROS-free command line tool.
//
// With FAST_CALIB_WITH_ROS the original ROS headers are used unchanged.  Without
// it, ROS_* logging goes to stderr and JsonParamSource provides the subset of
// ros::NodeHandle::param/getParam that the frontend uses, so parameter names,
// defaults and type rules stay identical between both builds.
#pragma once

#ifdef FAST_CALIB_WITH_ROS
#include <ros/ros.h>
#else
#include <opencv2/core/persistence.hpp>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#define FAST_CALIB_LOG_PRINTF(level, ...) \
  do { std::fprintf(stderr, "[%s] ", level); std::fprintf(stderr, __VA_ARGS__); std::fputc('\n', stderr); } while (0)
#define FAST_CALIB_LOG_STREAM(level, args) \
  do { std::ostringstream fast_calib_log_stream_; fast_calib_log_stream_ << args; \
       std::cerr << "[" << level << "] " << fast_calib_log_stream_.str() << std::endl; } while (0)
#define ROS_INFO(...) FAST_CALIB_LOG_PRINTF(" INFO", __VA_ARGS__)
#define ROS_WARN(...) FAST_CALIB_LOG_PRINTF(" WARN", __VA_ARGS__)
#define ROS_ERROR(...) FAST_CALIB_LOG_PRINTF("ERROR", __VA_ARGS__)
#define ROS_INFO_STREAM(args) FAST_CALIB_LOG_STREAM(" INFO", args)
#define ROS_WARN_STREAM(args) FAST_CALIB_LOG_STREAM(" WARN", args)
#define ROS_ERROR_STREAM(args) FAST_CALIB_LOG_STREAM("ERROR", args)

// Reads a flat JSON/YAML parameter file. Keys containing '/' address nested
// objects, matching ROS private-namespace lookups such as "cameras/cam0/topic".
// Type rules follow XmlRpc: int params accept only integers, double params
// accept integers or reals, bool params accept true/false (or 0/1 for YAML).
class JsonParamSource {
 public:
  explicit JsonParamSource(const std::string& path)
      : storage_(path, cv::FileStorage::READ | cv::FileStorage::FORMAT_AUTO) {
    if (!storage_.isOpened()) throw std::invalid_argument("Cannot read parameter file: " + path);
    if (!storage_.root().isMap()) throw std::invalid_argument("Parameter file must contain an object: " + path);
  }

  bool getParam(const std::string& key, int& out) const {
    const cv::FileNode node = find(key);
    if (!node.isInt()) return false;
    out = static_cast<int>(node);
    return true;
  }
  bool getParam(const std::string& key, double& out) const {
    const cv::FileNode node = find(key);
    if (!node.isInt() && !node.isReal()) return false;
    out = static_cast<double>(node);
    return true;
  }
  bool getParam(const std::string& key, bool& out) const {
    const cv::FileNode node = find(key);
    if (!node.isInt()) return false;  // OpenCV stores JSON true/false as 1/0
    const int value = static_cast<int>(node);
    if (value != 0 && value != 1) return false;
    out = value == 1;
    return true;
  }
  bool getParam(const std::string& key, std::string& out) const {
    const cv::FileNode node = find(key);
    if (!node.isString()) return false;
    out = static_cast<std::string>(node);
    return true;
  }
  bool getParam(const std::string& key, std::vector<int>& out) const {
    const cv::FileNode node = find(key);
    if (!node.isSeq()) return false;
    std::vector<int> values;
    for (const auto& item : node) {
      if (!item.isInt()) return false;
      values.push_back(static_cast<int>(item));
    }
    out = values;
    return true;
  }
  template <class T>
  bool param(const std::string& key, T& out, const T& fallback) const {
    if (getParam(key, out)) return true;
    out = fallback;
    return false;
  }

 private:
  cv::FileNode find(const std::string& key) const {
    cv::FileNode node = storage_.root();
    std::size_t begin = 0;
    while (true) {
      const std::size_t end = key.find('/', begin);
      const std::string part = key.substr(begin, end == std::string::npos ? std::string::npos : end - begin);
      if (!node.isMap()) return cv::FileNode();
      node = node[part];
      if (node.empty() || end == std::string::npos) return node;
      begin = end + 1;
    }
  }

  cv::FileStorage storage_;
};
#endif
