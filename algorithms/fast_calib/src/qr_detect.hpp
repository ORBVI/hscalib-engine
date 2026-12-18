/*
Developer: Chunran Zheng <zhengcr@connect.hku.hk>
This file is subject to the terms and conditions outlined in LICENSE.
*/
#ifndef QR_DETECT_HPP
#define QR_DETECT_HPP

#include <memory>
#include <opencv2/aruco.hpp>
#include "common_lib.h"
#include "orbvi/board_pose.h"

class QRDetect {
 private:
  orbvi::BoardModel board_;
  orbvi::BoardPoseOptions options_;
  int camera_index_;

 public:
#ifdef FAST_CALIB_WITH_ROS
  ros::Publisher qr_pub_;
#endif
  cv::Mat imageCopy_;
  orbvi::TSCamera camera_model_;
  orbvi::BoardObservation observation_;
  orbvi::BoardPoseResult pose_result_;
  std::string failure_reason_;

  explicit QRDetect(const Params& params)
      : board_(params.boardModel()), camera_index_(params.camera_index),
        camera_model_(params.camera_model) {
    options_.max_reprojection_rms_px = params.max_board_reproj_rms_px;
    options_.cauchy_scale_px = params.board_cauchy_scale_px;
    options_.min_markers = params.min_detected_markers;
  }
#ifdef FAST_CALIB_WITH_ROS
  QRDetect(ros::NodeHandle& nh, const Params& params) : QRDetect(params) {
    qr_pub_ = nh.advertise<sensor_msgs::PointCloud2>("qr_cloud", 1);
  }
#endif

  void detect_qr(const cv::Mat& image, pcl::PointCloud<pcl::PointXYZ>::Ptr centers_cloud) {
    centers_cloud->clear();
    if (image.channels() == 1) cv::cvtColor(image, imageCopy_, cv::COLOR_GRAY2BGR);
    else if (image.channels() == 4) cv::cvtColor(image, imageCopy_, cv::COLOR_BGRA2BGR);
    else image.copyTo(imageCopy_);
    observation_ = orbvi::BoardObservation();
    pose_result_ = orbvi::BoardPoseResult();
    failure_reason_.clear();
    try {
      observation_ = orbvi::BoardPose::detect(image, camera_index_, board_);
      std::vector<std::vector<cv::Point2f>> corners;
      for (std::size_t marker = 0; marker < observation_.ids.size(); ++marker) {
        std::vector<cv::Point2f> marker_corners;
        for (int corner = 0; corner < 4; ++corner) {
          const auto& pixel = observation_.pixels[4 * marker + corner];
          marker_corners.emplace_back(pixel.x(), pixel.y());
        }
        corners.push_back(marker_corners);
      }
      if (!corners.empty()) cv::aruco::drawDetectedMarkers(imageCopy_, corners, observation_.ids);
      pose_result_ = orbvi::BoardPose::estimate(camera_model_, observation_, options_);
      if (!pose_result_.success) {
        failure_reason_ = pose_result_.failure_reason;
        ROS_WARN_STREAM("[Camera] Rejected frame: " << failure_reason_
                        << "; markers=" << observation_.ids.size()
                        << ", joint RMS=" << pose_result_.rms_px
                        << " px, limit=" << options_.max_reprojection_rms_px << " px");
        return;
      }
      // Decoded marker IDs define board slots, including an upside-down board.
      // Keep this order for the LiDAR permutation search and scene manifest.
      const auto centers = board_.centers();
      for (std::size_t slot = 0; slot < centers.size(); ++slot) {
        const Eigen::Vector3d point = pose_result_.T_camera_board * centers[slot];
        pcl::PointXYZ center;
        center.x = point.x(); center.y = point.y(); center.z = point.z();
        centers_cloud->push_back(center);
        Eigen::Vector2d pixel;
        if (camera_model_.project(point, pixel)) {
          const cv::Point position(cvRound(pixel.x()), cvRound(pixel.y()));
          cv::circle(imageCopy_, position, 5, cv::Scalar(0, 255, 0), -1);
          cv::putText(imageCopy_, std::to_string(slot), position + cv::Point(8, -8),
                      cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
        }
      }
      std::ostringstream caption;
      caption << "cam" << camera_index_ << " RMS=" << std::fixed << std::setprecision(2)
              << pose_result_.rms_px << " px, limit=" << options_.max_reprojection_rms_px;
      cv::putText(imageCopy_, caption.str(), cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX,
                  0.6, cv::Scalar(0, 255, 0), 2);
      ROS_INFO_STREAM("[Camera] Accepted " << observation_.ids.size() << " markers; RMS="
                      << pose_result_.rms_px << " px, maximum=" << pose_result_.max_error_px << " px");
    } catch (const std::exception& error) {
      centers_cloud->clear();
      pose_result_.success = false;
      failure_reason_ = error.what();
      pose_result_.failure_reason = failure_reason_;
      ROS_WARN_STREAM("[Camera] Rejected frame: " << failure_reason_);
    }
  }
};
using QRDetectPtr = std::shared_ptr<QRDetect>;
#endif
