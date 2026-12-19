#include "orbvi/calibration_io.h"
#include <algorithm>
#include <iostream>

int main(int argc,char** argv) {
  std::string manifest,root="output",serial,directory;
  orbvi::CalibrationInput input;
  orbvi::RigCalibrationResult result;
  std::vector<orbvi::QualityMetric> metrics;
  auto code=orbvi::ExitCode::Input;
  try {
    for(int i=1;i<argc;++i) {
      std::string arg=argv[i];
      if(arg=="--help"||arg=="-h") { std::cout<<"Usage: rig_calib --input manifest.json [--output output] [--serial device]\n";return 0; }
      if(i+1>=argc) throw std::invalid_argument("missing value for "+arg);
      if(arg=="--input") manifest=argv[++i];
      else if(arg=="--output") root=argv[++i];
      else if(arg=="--serial") serial=argv[++i];
      else throw std::invalid_argument("unknown option: "+arg);
    }
    code=orbvi::ExitCode::Output;
    directory=orbvi::createRunDirectory(root,serial);
    std::cout<<"Output: "<<directory<<std::endl;
    code=orbvi::ExitCode::Input;
    if(manifest.empty()) throw std::invalid_argument("--input is required");
    input=orbvi::readCalibrationInput(manifest);
    auto rig=orbvi::CameraRig::load(input.camera_config_path,input.max_incidence_deg);
    for(const auto& scene:input.scenes) {
      code=orbvi::ExitCode::LidarQuality;
      if(scene.lidar_centers.size()!=4) throw std::invalid_argument(scene.name+": requires four LiDAR centers");
      for(const auto& obs:scene.observations) {
        code=orbvi::ExitCode::CameraQuality;
        auto pose=orbvi::BoardPose::estimate(rig.at(obs.camera_index).model,obs,input.options.board_pose_options);
        bool pass=pose.success;
        metrics.push_back({scene.name+"/cam"+std::to_string(obs.camera_index)+"/camera_initial_rms_px",std::isfinite(pose.rms_px)?pose.rms_px:0,
          input.options.board_pose_options.max_reprojection_rms_px,pass,pose.failure_reason});
        if(!pass) throw std::runtime_error(scene.name+"/cam"+std::to_string(obs.camera_index)+": "+pose.failure_reason);
      }
    }
    code=orbvi::ExitCode::Solver;
    result=orbvi::RigCalibration::solve(rig,input.board,input.scenes,input.options);
    if(!result.success) throw std::runtime_error(result.failure_reason);
    // Quality limits only when the caller gave them; otherwise the metrics are reported as they
    // are and the caller judges the result.
    auto quality=orbvi::assessCalibration(result,input.has_thresholds?&input.thresholds:nullptr);
    metrics.insert(metrics.end(),quality.begin(),quality.end());
    bool pass=std::all_of(metrics.begin(),metrics.end(),[](const auto& m){return !m.gated||m.passed;});
    code=pass?orbvi::ExitCode::Success:orbvi::ExitCode::Quality;
    auto reason=pass?"":"calibration did not pass all quality gates";
    auto business_code=code;
    code=orbvi::ExitCode::Output;
    orbvi::writeCalibrationReport(directory,input,result,metrics,business_code,reason);
    const char* verdict=!input.has_thresholds?"SOLVED (no quality gate requested)":pass?"PASS":"FAIL";
    std::cout<<"T_cam0_lidar:\n"<<result.T_cam0_lidar.matrix()<<"\n"<<verdict<<": "<<directory<<"/report.json\n";
    return static_cast<int>(business_code);
  } catch(const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    if(!directory.empty()) {
      try { orbvi::writeCalibrationReport(directory,input,result,metrics,code,e.what()); }
      catch(const std::exception& io) { std::cerr<<io.what()<<std::endl;return static_cast<int>(orbvi::ExitCode::Output); }
    }
    return static_cast<int>(code);
  }
}
