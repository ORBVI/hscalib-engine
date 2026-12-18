// ROS entry point for the same fixed-rig backend used by the standalone CLI.
#include <ros/ros.h>
#include <algorithm>
#include "orbvi/calibration_io.h"

int main(int argc,char** argv) {
  ros::init(argc,argv,"rig_fast_calib");
  ros::NodeHandle nh;
  std::string input_path,output_root,serial,directory;
  nh.param("input_manifest_path",input_path,std::string());
  nh.param("output_path",output_root,std::string("/tmp/fast_calib_output"));
  nh.param("device_serial",serial,std::string());
  orbvi::CalibrationInput input;
  orbvi::RigCalibrationResult result;
  std::vector<orbvi::QualityMetric> metrics;
  auto code=orbvi::ExitCode::Output;
  try {
    directory=orbvi::createRunDirectory(output_root,serial);
    code=orbvi::ExitCode::Input;
    if(input_path.empty()) throw std::invalid_argument("input_manifest_path is required; merge per-run scene.json files with tools/merge_scene_inputs.py");
    input=orbvi::readCalibrationInput(input_path);
    auto rig=orbvi::CameraRig::load(input.camera_config_path,input.max_incidence_deg);
    for(const auto& scene:input.scenes) {
      code=orbvi::ExitCode::LidarQuality;
      if(scene.lidar_centers.size()!=4) throw std::invalid_argument(scene.name+": requires four annulus centers");
      for(const auto& obs:scene.observations) {
        code=orbvi::ExitCode::CameraQuality;
        auto pose=orbvi::BoardPose::estimate(rig.at(obs.camera_index).model,obs,input.options.board_pose_options);
        metrics.push_back({scene.name+"/cam"+std::to_string(obs.camera_index)+"/initial_reprojection_rms_px",
          std::isfinite(pose.rms_px)?pose.rms_px:0,input.options.board_pose_options.max_reprojection_rms_px,pose.success,pose.failure_reason});
        if(!pose.success) throw std::runtime_error(scene.name+": "+pose.failure_reason);
      }
    }
    code=orbvi::ExitCode::Solver;
    result=orbvi::RigCalibration::solve(rig,input.board,input.scenes,input.options);
    if(!result.success) throw std::runtime_error(result.failure_reason);
    auto quality=orbvi::assessCalibration(result,input.thresholds);
    metrics.insert(metrics.end(),quality.begin(),quality.end());
    auto business_code=std::all_of(metrics.begin(),metrics.end(),[](const auto& m){return m.passed;})
      ?orbvi::ExitCode::Success:orbvi::ExitCode::Quality;
    code=orbvi::ExitCode::Output;
    orbvi::writeCalibrationReport(directory,input,result,metrics,business_code,
      business_code==orbvi::ExitCode::Success?"":"calibration did not pass all quality gates");
    ROS_INFO_STREAM("Joint calibration report: "<<directory<<"/report.json");
    return static_cast<int>(business_code);
  } catch(const std::exception& e) {
    ROS_ERROR_STREAM(e.what());
    if(!directory.empty()) {
      try { orbvi::writeCalibrationReport(directory,input,result,metrics,code,e.what()); }
      catch(const std::exception& io) { ROS_ERROR_STREAM(io.what());return static_cast<int>(orbvi::ExitCode::Output); }
    }
    return static_cast<int>(code);
  }
}
