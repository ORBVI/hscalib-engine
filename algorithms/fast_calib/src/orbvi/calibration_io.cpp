#include "orbvi/calibration_io.h"
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>

namespace orbvi {
namespace {
namespace fs = std::filesystem;
double scalar(const cv::FileNode& n) {
  if(!n.isInt()&&!n.isReal()) throw std::invalid_argument("coordinate must be numeric");
  double x=static_cast<double>(n);
  if(!std::isfinite(x)) throw std::invalid_argument("coordinate must be finite");
  return x;
}
int markerId(const cv::FileNode& n) {
  double x=scalar(n);
  if(x!=std::floor(x)||x<0||x>=250) throw std::invalid_argument("marker ID must be an integer in DICT_6X6_250");
  return static_cast<int>(x);
}
double number(const cv::FileNode& n, const char* key, double fallback) {
  if (n[key].empty()) return fallback;
  if (!n[key].isReal() && !n[key].isInt()) throw std::invalid_argument(std::string(key)+" must be numeric");
  double x = static_cast<double>(n[key]);
  if (!std::isfinite(x)) throw std::invalid_argument(std::string(key)+" must be finite");
  return x;
}
int integer(const cv::FileNode& n, const char* key, int fallback) {
  double x = number(n, key, fallback);
  if (x != std::floor(x) || std::abs(x)>1e8) throw std::invalid_argument(std::string(key)+" must be an integer");
  return static_cast<int>(x);
}
std::vector<Eigen::Vector3d> points3(const cv::FileNode& n) {
  if (!n.isSeq()) throw std::invalid_argument("expected an array of 3D points");
  std::vector<Eigen::Vector3d> points;
  for (const auto& row : n) {
    if (!row.isSeq() || row.size()!=3) throw std::invalid_argument("expected three coordinates");
    Eigen::Vector3d p; int i=0;
    for (const auto& v : row) p[i++]=scalar(v);
    if (!p.allFinite()) throw std::invalid_argument("non-finite 3D point");
    points.push_back(p);
  }
  return points;
}
Eigen::Isometry3d rigid4(const cv::FileNode& n, const char* name) {
  if (!n.isSeq() || n.size() != 4) throw std::invalid_argument(std::string(name)+" must be a 4x4 matrix");
  Eigen::Matrix4d m; int r=0;
  for (const auto& row : n) {
    if (!row.isSeq() || row.size()!=4) throw std::invalid_argument(std::string(name)+" must be a 4x4 matrix");
    int c=0; for (const auto& v : row) m(r,c++)=scalar(v);
    ++r;
  }
  Eigen::Isometry3d transform(m);
  transform.matrix() = m;
  if (!isRigidTransform(transform)) throw std::invalid_argument(std::string(name)+" must be a rigid transform");
  return transform;
}
void array3(cv::FileStorage& out, const Eigen::Vector3d& v) {
  out << "[" << v.x() << v.y() << v.z() << "]";
}
template<class Matrix> void matrix(cv::FileStorage& out, const Matrix& m) {
  out << "[";
  for(int r=0;r<m.rows();++r) { out << "["; for(int c=0;c<m.cols();++c) out << m(r,c); out << "]"; }
  out << "]";
}
void points(cv::FileStorage& out, const std::vector<Eigen::Vector3d>& p) {
  out << "["; for(const auto& v:p) array3(out,v); out << "]";
}
void stats(cv::FileStorage& out, const ResidualStatistics& s) {
  out << "{" << "count" << static_cast<int>(s.count) << "mean" << s.mean << "rms" << s.rms << "max" << s.max << "}";
}
void positive(double x, const char* name) { if (!(x>0) || !std::isfinite(x)) throw std::invalid_argument(std::string(name)+" must be positive"); }
void writeBoard(cv::FileStorage& out,const BoardModel& b) {
  out << "board" << "{" << "marker_size" << b.marker_size << "marker_half_width" << b.marker_half_width
      << "marker_half_height" << b.marker_half_height << "center_width" << b.center_width
      << "center_height" << b.center_height << "marker_ids" << "[";
  for(int id:b.marker_ids) out << id;
  out << "]" << "}";
}
void writeSettings(cv::FileStorage& out,const CalibrationInput& input) {
  const auto& o=input.options; const auto& q=input.thresholds;
  if(o.has_T_imu_lidar) { out << "T_imu_lidar"; matrix(out,o.T_imu_lidar.matrix()); }
  out << "solver" << "{" << "sigma_pixel_px" << o.sigma_pixel_px << "sigma_center_m" << o.sigma_center_m
      << "sigma_plane_m" << o.sigma_plane_m << "cauchy_scale" << o.cauchy_scale
      << "max_iterations" << o.max_iterations << "num_threads" << o.num_threads
      << "max_plane_points_per_scene" << static_cast<int>(o.max_plane_points_per_scene)
      << "compute_leave_one_out" << static_cast<int>(o.compute_leave_one_out)
      << "max_board_reproj_rms_px" << o.board_pose_options.max_reprojection_rms_px
      << "board_cauchy_scale_px" << o.board_pose_options.cauchy_scale_px
      << "min_detected_markers" << o.board_pose_options.min_markers << "}";
  if(!input.has_thresholds) return;
  out << "thresholds" << "{" << "max_rotation_sigma_deg" << q.max_rotation_sigma_deg
      << "max_translation_sigma_m" << q.max_translation_sigma_m
      << "max_reprojection_rms_px" << q.max_reprojection_rms_px
      << "max_center_rms_m" << q.max_center_rms_m << "max_plane_rms_m" << q.max_plane_rms_m
      << "max_leave_one_out_rotation_deg" << q.max_leave_one_out_rotation_deg
      << "max_leave_one_out_translation_m" << q.max_leave_one_out_translation_m
      << "min_scenes" << q.min_scenes << "}";
}
void writeCameras(const std::string& directory, const RigCalibrationResult& result) {
  std::vector<fs::path> pending, published;
  try {
   for(const auto& kv:result.T_camera_lidar) {
    fs::path destination=fs::path(directory)/("cam"+std::to_string(kv.first)+"_livo2.yaml.tmp");
    pending.push_back(destination);
    std::ofstream out(destination);
    if(!out) throw std::runtime_error("cannot write FAST-LIVO2 output");
    out.precision(17); out << "# T_cam_lidar; translation in metres\nRcl: [";
    for(int r=0;r<3;++r) for(int c=0;c<3;++c) out << ((r||c)?", ":"") << kv.second.linear()(r,c);
    out << "]\nPcl: [" << kv.second.translation().x() << ", " << kv.second.translation().y() << ", " << kv.second.translation().z() << "]\n";
    if(!out) throw std::runtime_error("failed writing FAST-LIVO2 output");
    out.close(); if(!out) throw std::runtime_error("failed closing FAST-LIVO2 output");
   }
   for(const auto& path:pending) {
    fs::path final=path; final.replace_extension();
    fs::rename(path,final); published.push_back(final);
   }
  } catch(...) {
    std::error_code ignored;
    for(const auto& path:pending) fs::remove(path,ignored);
    for(const auto& path:published) fs::remove(path,ignored);
    throw;
  }
}
} // namespace

CalibrationInput readCalibrationInput(const std::string& path) {
  cv::FileStorage file(path,cv::FileStorage::READ);
  if(!file.isOpened()) throw std::invalid_argument("cannot open calibration manifest: "+path);
  CalibrationInput input;
  file["camera_config_path"] >> input.camera_config_path;
  if(input.camera_config_path.empty()) throw std::invalid_argument("camera_config_path is required");
  fs::path base=fs::absolute(path).parent_path();
  if(fs::path(input.camera_config_path).is_relative()) input.camera_config_path=(base/input.camera_config_path).string();
  input.max_incidence_deg=number(file.root(),"max_incidence_deg",100);
  if(input.max_incidence_deg<=0||input.max_incidence_deg>180) throw std::invalid_argument("max_incidence_deg must be in (0, 180]");
  auto b=file["board"];
  input.board.marker_size=number(b,"marker_size",.20);
  input.board.marker_half_width=number(b,"marker_half_width",.55);
  input.board.marker_half_height=number(b,"marker_half_height",.35);
  input.board.center_width=number(b,"center_width",.5);
  input.board.center_height=number(b,"center_height",.4);
  if(!b["marker_ids"].empty()) {
    auto ids=b["marker_ids"]; if(!ids.isSeq()||ids.size()!=4) throw std::invalid_argument("marker_ids requires four IDs");
    int i=0; for(const auto& id:ids) input.board.marker_ids[i++]=markerId(id);
  }
  if(std::set<int>(input.board.marker_ids.begin(),input.board.marker_ids.end()).size()!=4)
    throw std::invalid_argument("board marker IDs must be unique");
  for(double value:{input.board.marker_size,input.board.marker_half_width,input.board.marker_half_height,input.board.center_width,input.board.center_height}) positive(value,"board dimension");
  auto s=file["solver"];
  auto& o=input.options;
  o.sigma_pixel_px=number(s,"sigma_pixel_px",1); o.sigma_center_m=number(s,"sigma_center_m",.005);
  o.sigma_plane_m=number(s,"sigma_plane_m",.02); o.cauchy_scale=number(s,"cauchy_scale",2);
  o.max_iterations=integer(s,"max_iterations",200); o.num_threads=integer(s,"num_threads",1);
  int max_points=integer(s,"max_plane_points_per_scene",300);
  if(max_points<1) throw std::invalid_argument("max_plane_points_per_scene must be positive");
  o.max_plane_points_per_scene=static_cast<std::size_t>(max_points);
  o.compute_leave_one_out=integer(s,"compute_leave_one_out",1)!=0;
  o.board_pose_options.max_reprojection_rms_px=number(s,"max_board_reproj_rms_px",1);
  o.board_pose_options.cauchy_scale_px=number(s,"board_cauchy_scale_px",1);
  o.board_pose_options.min_markers=integer(s,"min_detected_markers",3);
  o.board_pose_options.compute_single_marker=false;
  for(double value:{o.sigma_pixel_px,o.sigma_center_m,o.sigma_plane_m,o.cauchy_scale,o.board_pose_options.max_reprojection_rms_px,o.board_pose_options.cauchy_scale_px}) positive(value,"solver scale");
  if(o.max_iterations<1||o.num_threads<1||o.board_pose_options.min_markers<1||o.board_pose_options.min_markers>4)
    throw std::invalid_argument("invalid solver iteration, thread or marker count");
  if(!file["T_imu_lidar"].empty()) {
    o.T_imu_lidar=rigid4(file["T_imu_lidar"],"T_imu_lidar");
    o.has_T_imu_lidar=true;
  }
  auto t=file["thresholds"]; auto& q=input.thresholds;
  input.has_thresholds=!t.empty();
  if(input.has_thresholds && !t.isMap()) throw std::invalid_argument("thresholds must be an object");
  q.max_rotation_sigma_deg=number(t,"max_rotation_sigma_deg",q.max_rotation_sigma_deg);
  q.max_translation_sigma_m=number(t,"max_translation_sigma_m",q.max_translation_sigma_m);
  q.max_reprojection_rms_px=number(t,"max_reprojection_rms_px",q.max_reprojection_rms_px);
  q.max_center_rms_m=number(t,"max_center_rms_m",q.max_center_rms_m);
  q.max_plane_rms_m=number(t,"max_plane_rms_m",q.max_plane_rms_m);
  q.max_leave_one_out_rotation_deg=number(t,"max_leave_one_out_rotation_deg",q.max_leave_one_out_rotation_deg);
  q.max_leave_one_out_translation_m=number(t,"max_leave_one_out_translation_m",q.max_leave_one_out_translation_m);
  q.min_scenes=integer(t,"min_scenes",3);
  for(double value:{q.max_rotation_sigma_deg,q.max_translation_sigma_m,q.max_reprojection_rms_px,q.max_center_rms_m,
      q.max_plane_rms_m,q.max_leave_one_out_rotation_deg,q.max_leave_one_out_translation_m}) positive(value,"threshold");
  if(q.min_scenes<3) throw std::invalid_argument("min_scenes must be at least three");
  auto scenes=file["scenes"]; if(!scenes.isSeq()||scenes.empty()) throw std::invalid_argument("scenes must be a nonempty array");
  std::set<std::string> names;
  for(const auto& sn:scenes) {
    RigScene scene; sn["name"] >> scene.name;
    if(scene.name.empty() || !names.insert(scene.name).second) throw std::invalid_argument("scene names must be nonempty and unique");
    scene.lidar_centers=points3(sn["lidar_centers"]);
    scene.lidar_centers_are_ordered=integer(sn,"lidar_centers_are_ordered",0)!=0;
    if(!sn["lidar_plane_points"].empty()) scene.lidar_plane_points=points3(sn["lidar_plane_points"]);
    auto observations=sn["observations"];
    if(!observations.isSeq()||observations.empty()) throw std::invalid_argument("each scene needs observations");
    std::set<int> cameras;
    for(const auto& on:observations) {
      int index=integer(on,"camera_index",-1);
      if(index<0||!cameras.insert(index).second) throw std::invalid_argument("duplicate/invalid scene camera_index");
      BoardObservation obs; obs.camera_index=index;
      if(!on["image"].empty()) {
        std::string image; on["image"] >> image;
        fs::path image_path=image; if(image_path.is_relative()) image_path=base/image_path;
        cv::Mat img=cv::imread(image_path.string(),cv::IMREAD_GRAYSCALE);
        if(img.empty()) throw std::invalid_argument("cannot read image: "+image_path.string());
        obs=BoardPose::detect(img,index,input.board);
      } else {
        if(!on["ids"].isSeq()||!on["pixels"].isSeq()) throw std::invalid_argument("observation requires image or ids/pixels");
        for(const auto& id:on["ids"]) obs.ids.push_back(markerId(id));
        if(std::set<int>(obs.ids.begin(),obs.ids.end()).size()!=obs.ids.size())
          throw std::invalid_argument("observation marker IDs must be unique");
        for(int id:obs.ids) for(const auto& point:input.board.cornersForId(id)) obs.board_points.push_back(point);
        for(const auto& row:on["pixels"]) {
          if(!row.isSeq()||row.size()!=2) throw std::invalid_argument("pixels require pairs");
          auto it=row.begin(); double u=scalar(*it); ++it; double v=scalar(*it);
          if(!std::isfinite(u)||!std::isfinite(v)) throw std::invalid_argument("non-finite pixel");
          obs.pixels.emplace_back(u,v);
        }
        if(obs.board_points.size()!=obs.pixels.size()) throw std::invalid_argument("pixel/marker count mismatch");
      }
      scene.observations.push_back(std::move(obs));
    }
    input.scenes.push_back(std::move(scene));
  }
  return input;
}

std::string createRunDirectory(const std::string& root,const std::string& serial) {
  if(root.empty()) throw std::invalid_argument("output root must not be empty");
  if(!serial.empty()&&!std::all_of(serial.begin(),serial.end(),[](unsigned char c){return std::isalnum(c)||c=='_'||c=='-';}))
    throw std::invalid_argument("serial must contain only letters, digits, underscore or hyphen");
  fs::create_directories(root);
  auto now=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  for(int attempt=0;attempt<100;++attempt) {
    auto dir=fs::path(root)/((serial.empty()?"run":serial)+"_"+std::to_string(now)+"_"+std::to_string(attempt));
    if(fs::create_directory(dir)) return fs::absolute(dir).string();
  }
  throw std::runtime_error("cannot allocate unique output directory");
}
std::vector<QualityMetric> assessCalibration(const RigCalibrationResult& r,const QualityThresholds* limits) {
  std::vector<QualityMetric> metrics;
  const bool gated=limits!=nullptr;
  const QualityThresholds q=gated?*limits:QualityThresholds();
  const double none=std::numeric_limits<double>::quiet_NaN();
  auto add=[&](std::string name,double value,double threshold,bool available=true){
    if(!gated) {
      metrics.push_back({name,available?value:0,none,false,available?"":"measurement unavailable",false});
      return;
    }
    bool pass=available&&std::isfinite(value)&&value<=threshold;
    metrics.push_back({name,available?value:0,threshold,pass,pass?"":(available?"threshold exceeded or non-finite value":"required measurement unavailable")});
  };
  add("solver_success",r.success?0:1,0);
  const bool enough_scenes=r.scenes.size()>=static_cast<std::size_t>(q.min_scenes);
  metrics.push_back({"minimum_scenes",static_cast<double>(r.scenes.size()),gated?static_cast<double>(q.min_scenes):none,
    gated&&enough_scenes,!gated||enough_scenes?"":"insufficient independent scenes",gated});
  add("rotation_sigma_deg",r.rotation_sigma_deg.maxCoeff(),q.max_rotation_sigma_deg,r.covariance_valid);
  add("translation_sigma_m",r.translation_sigma_m.maxCoeff(),q.max_translation_sigma_m,r.covariance_valid);
  for(const auto& s:r.scenes) {
    add(s.name+"/camera_observations",s.reprojection_px.empty()?1:0,0);
    for(const auto& c:s.reprojection_px) add(s.name+"/cam"+std::to_string(c.first)+"/reprojection_rms_px",c.second.rms,q.max_reprojection_rms_px,c.second.count>0);
    add(s.name+"/center_rms_m",s.center_m.rms,q.max_center_rms_m,s.center_m.count==4);
    if(s.plane_input_count) add(s.name+"/plane_rms_m",s.plane_m.rms,q.max_plane_rms_m,s.plane_m.count>0);
  }
  add("leave_one_out_rotation_deg",r.leave_one_out_max_rotation_deg,q.max_leave_one_out_rotation_deg,r.leave_one_out_valid);
  add("leave_one_out_translation_m",r.leave_one_out_max_translation_m,q.max_leave_one_out_translation_m,r.leave_one_out_valid);
  return metrics;
}

void writeCalibrationReport(const std::string& dir,const CalibrationInput& input,const RigCalibrationResult& r,
    const std::vector<QualityMetric>& metrics,ExitCode code,const std::string& reason,bool export_extrinsics) {
  if(code==ExitCode::Success && (!r.success || metrics.empty() ||
      !std::all_of(metrics.begin(),metrics.end(),[](const QualityMetric& m){
        return !m.gated || (m.passed&&std::isfinite(m.value)&&std::isfinite(m.threshold));})))
    throw std::invalid_argument("a successful report requires a usable solve and passing quality metrics");
  // A joint-solve report carries a verdict only when the caller asked for a quality gate. Other
  // gated metrics (extraction checks, the initial board pose) are preconditions of the solve.
  const bool verdict=!export_extrinsics || input.has_thresholds;
  cv::FileStorage out(dir+"/report.json",cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
  if(!out.isOpened()) throw std::runtime_error("cannot write report.json");
  out << "schema_version" << 1;
  if(verdict) out << "passed" << (code==ExitCode::Success?1:0);
  out << "quality_gate" << (verdict?"applied":"not_requested") << "exit_code" << static_cast<int>(code)
      << "stage" << (export_extrinsics?"joint_calibration":"scene_extraction")
      << "opencv_version" << cv::getVersionString()
      << "failure_reason" << reason << "camera_config_path" << input.camera_config_path
      << "units" << "metres, pixels, degrees; covariance rotation in radians" << "solver_summary" << r.solver_summary;
  writeBoard(out,input.board);
  writeSettings(out,input);
  out << "metrics" << "[";
  for(const auto& m:metrics) {
    bool finite=std::isfinite(m.value)&&std::isfinite(m.threshold);
    out << "{" << "name" << m.name << "value" << (std::isfinite(m.value)?m.value:0)
        << "value_valid" << static_cast<int>(std::isfinite(m.value));
    if(m.gated) {
      out << "threshold" << (std::isfinite(m.threshold)?m.threshold:0)
          << "comparison" << (m.name=="minimum_scenes"?">=":"<=")
          << "passed" << static_cast<int>(m.passed&&finite);
    }
    out << "gated" << static_cast<int>(m.gated) << "reason" << m.reason << "}";
  }
  out << "]";
  if(r.success) {
    out << "T_cam0_lidar"; matrix(out,r.T_cam0_lidar.matrix());
    out << "covariance_valid" << static_cast<int>(r.covariance_valid);
    if(r.covariance_valid) {
      out << "covariance"; matrix(out,r.covariance);
      out << "rotation_sigma_deg"; array3(out,r.rotation_sigma_deg);
      out << "translation_sigma_m"; array3(out,r.translation_sigma_m);
    }
    out << "leave_one_out_valid" << static_cast<int>(r.leave_one_out_valid);
    if(r.imu_valid) {
      // The caller's LiDAR-to-IMU transform (T_imu_lidar, written with the settings) applied.
      out << "T_cam0_imu"; matrix(out,r.T_cam0_imu.matrix());
    }
    out << "cameras" << "[";
    for(const auto& c:r.T_camera_lidar) {
      out << "{" << "camera_index" << c.first << "T_cam_lidar"; matrix(out,c.second.matrix());
      out << "Rcl" << "["; for(int row=0;row<3;++row) for(int col=0;col<3;++col) out<<c.second.linear()(row,col); out<<"]";
      out << "Pcl"; array3(out,c.second.translation());
      auto st=r.camera_reprojection_px.find(c.first);
      if(st!=r.camera_reprojection_px.end()) { out<<"reprojection_px"; stats(out,st->second); }
      out << "}";
    }
    out << "]" << "scenes" << "[";
    for(const auto& s:r.scenes) {
      out << "{" << "name" << s.name << "T_cam0_board"; matrix(out,s.T_cam0_board.matrix());
      out << "lidar_center_order" << "["; for(int i:s.lidar_center_order) out<<i; out<<"]";
      out << "center_m"; stats(out,s.center_m); out << "plane_m"; stats(out,s.plane_m);
      out << "cameras" << "["; for(const auto& c:s.reprojection_px) { out<<"{"<<"camera_index"<<c.first<<"reprojection_px";stats(out,c.second);out<<"}"; }
      out << "]" << "}";
    }
    out << "]" << "leave_one_out" << "[";
    for(const auto& v:r.leave_one_out) out<<"{"<<"omitted_scene"<<v.omitted_scene<<"success"<<static_cast<int>(v.success)
      <<"failure_reason"<<v.failure_reason<<"rotation_change_deg"<<v.rotation_change_deg<<"translation_change_m"<<v.translation_change_m<<"}";
    out << "]";
  }
  out.release();
  // Only accepted calibrations become consumable FAST-LIVO2 files.
  if(code==ExitCode::Success && export_extrinsics) {
    try { writeCameras(dir,r); }
    catch(const std::exception& error) {
      // A direct SDK caller must not observe a passing report after an output
      // transaction failed, even when it handles the exception itself.
      writeCalibrationReport(dir,input,r,metrics,ExitCode::Output,error.what(),export_extrinsics);
      throw;
    }
  }
}

void writeSceneInput(const std::string& path,const CalibrationInput& input) {
  cv::FileStorage out(path,cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
  if(!out.isOpened()) throw std::runtime_error("cannot write scene manifest");
  out << "camera_config_path" << input.camera_config_path << "max_incidence_deg" << input.max_incidence_deg;
  writeBoard(out,input.board);
  writeSettings(out,input);
  out << "scenes" << "[";
  for(const auto& s:input.scenes) {
    out << "{" << "name" << s.name << "lidar_centers_are_ordered" << static_cast<int>(s.lidar_centers_are_ordered)
        << "lidar_centers"; points(out,s.lidar_centers);
    out << "lidar_plane_points"; points(out,s.lidar_plane_points);
    out << "observations" << "[";
    for(const auto& obs:s.observations) {
      out << "{" << "camera_index" << obs.camera_index << "ids" << "["; for(int id:obs.ids) out<<id; out<<"]";
      out << "pixels" << "["; for(const auto& p:obs.pixels) out<<"["<<p.x()<<p.y()<<"]";
      out << "]" << "}";
    }
    out << "]" << "}";
  }
  out << "]"; out.release();
}
} // namespace orbvi
