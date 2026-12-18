// Projection evidence uses the SAME TS implementation as the FAST solver.
#include "orbvi/calibration_io.h"
#include "orbvi/camera_rig.h"
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <iostream>
#include <map>
#include <algorithm>

namespace fs=std::filesystem;
void matrix(cv::FileStorage& out,const Eigen::Isometry3d& value) {
  out<<"[";for(int r=0;r<4;++r) {out<<"[";for(int c=0;c<4;++c)out<<value.matrix()(r,c);out<<"]";}out<<"]";
}
void point(cv::FileStorage& out,const Eigen::Vector3d& value) {out<<"["<<value.x()<<value.y()<<value.z()<<"]";}
Eigen::Isometry3d transform(const cv::FileNode& node) {
  Eigen::Isometry3d result=Eigen::Isometry3d::Identity();
  if(node.isSeq()) {int row=0;for(const auto& line:node) {int col=0;for(const auto& value:line)result.matrix()(row,col++)=double(value);++row;}}
  else {cv::Mat matrix;node>>matrix;matrix.convertTo(matrix,CV_64F);
    if(matrix.rows!=4||matrix.cols!=4)throw std::runtime_error("visualization requires a 4x4 transform");
    for(int r=0;r<4;++r)for(int c=0;c<4;++c)result.matrix()(r,c)=matrix.at<double>(r,c);}
  if(!result.matrix().allFinite())throw std::runtime_error("non-finite visualization transform");
  return result;
}
int main(int argc,char** argv) {
  try {
    if(argc!=4)throw std::runtime_error("usage: visualize input.json report.json output-directory");
    const auto input=orbvi::readCalibrationInput(argv[1]);
    const auto rig=orbvi::CameraRig::load(input.camera_config_path,input.max_incidence_deg);
    cv::FileStorage source(argv[1],cv::FileStorage::READ),report(argv[2],cv::FileStorage::READ);
    std::string stage;report["stage"]>>stage;
    if(report["T_cam0_lidar"].empty())return 0;
    const auto lidar=transform(report["T_cam0_lidar"]);
    std::map<std::string,cv::FileNode> poses;
    for(const auto& node:report["scenes"]) {std::string name;node["name"]>>name;poses.emplace(name,node);}
    const fs::path output(argv[3]);fs::create_directories(output);
    cv::FileStorage out((output/"visualization.json").string(),cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
    out<<"schema_version"<<"hscalib-b-visualization-v1"<<"stage"<<stage<<"views"<<"[";
    size_t si=0,view_count=0;
    for(const auto& scene:input.scenes) {
      cv::FileNode stats;
      if(stage=="scene_extraction"&&!poses.empty())stats=poses.begin()->second;
      else if(poses.count(scene.name))stats=poses.at(scene.name);
      if(stats.empty())throw std::runtime_error("visualization scene pose is missing");
      const auto board=transform(stats["T_cam0_board"]);
      std::vector<int> order;stats["lidar_center_order"]>>order;
      if(order.size()!=4)throw std::runtime_error("visualization center correspondence is missing");
      // scene.json already contains the frontend's ordered centers. The
      // extraction report's permutation refers to the pre-export raw centers.
      if(stage=="scene_extraction")order={0,1,2,3};
      auto observations=scene.observations;
      for(const auto& entry:rig.cameras) {
        const auto found=std::find_if(observations.begin(),observations.end(),[&](const auto& o){return o.camera_index==entry.first;});
        if(found==observations.end()) {orbvi::BoardObservation empty;empty.camera_index=entry.first;observations.push_back(empty);}
      }
      std::sort(observations.begin(),observations.end(),[](const auto& a,const auto& b){return a.camera_index<b.camera_index;});
      for(const auto& observation:observations) {
        std::string path,failure;
        for(const auto& raw:source["scenes"][int(si)]["observations"])if(int(raw["camera_index"])==observation.camera_index) {
          raw["source_image"]>>path;if(path.empty())raw["image"]>>path;
        }
        for(const auto& raw:source["scenes"][int(si)]["camera_images"])if(int(raw["camera_index"])==observation.camera_index) {
          if(path.empty())raw["image"]>>path;raw["failure_reason"]>>failure;
        }
        if(path.empty())continue;
        fs::path image_path(path);if(image_path.is_relative())image_path=fs::path(argv[1]).parent_path()/image_path;
        const auto image=cv::imread(image_path.string(),cv::IMREAD_GRAYSCALE);
        if(image.empty()||image.cols!=1280||image.rows!=1080)throw std::runtime_error("visualization requires the original 1280x1080 image");
        const auto name="scene-"+std::to_string(si)+"-cam"+std::to_string(observation.camera_index)+image_path.extension().string();
        fs::copy_file(image_path,output/name,fs::copy_options::overwrite_existing);
        const auto& camera=rig.at(observation.camera_index);
        const auto into_camera=camera.T_cam0_cam.inverse();
        out<<"{"<<"scene"<<scene.name<<"camera_index"<<observation.camera_index<<"image"<<name
          <<"width"<<image.cols<<"height"<<image.rows<<"participated"<<int(!observation.pixels.empty())
          <<"failure_reason"<<failure<<"corners"<<"[";
        for(size_t k=0;k<observation.pixels.size();++k) {
          Eigen::Vector2d projected;
          const auto& measured=observation.pixels[k];
          const bool valid=camera.model.project(into_camera*board*observation.board_points[k],projected);
          out<<"{"<<"measured"<<"["<<measured.x()<<measured.y()<<"]"<<"valid"<<int(valid);
          if(valid)out<<"projected"<<"["<<projected.x()<<projected.y()<<"]"<<"error_px"<<(projected-measured).norm();
          out<<"}";
        }
        out<<"]"<<"centers"<<"[";
        const auto centers=input.board.centers();
        for(int slot=0;slot<4;++slot) {
          Eigen::Vector2d target,pixel;
          const auto measured=lidar*scene.lidar_centers.at(order.at(slot));
          const auto expected=board*centers[slot];
          const bool valid=camera.model.project(into_camera*measured,pixel)&&camera.model.project(into_camera*expected,target);
          out<<"{"<<"slot"<<slot<<"valid"<<int(valid)<<"error_m"<<(measured-expected).norm();
          if(valid)out<<"board_pixel"<<"["<<target.x()<<target.y()<<"]"<<"lidar_pixel"<<"["<<pixel.x()<<pixel.y()<<"]"<<"error_px"<<(pixel-target).norm();
          out<<"}";
        }
        out<<"]"<<"cloud"<<"[";
        // Source coordinates remain available for the 3D view; the image overlay
        // uses the jointly estimated transform and never a fitted 2D warp.
        const auto preview=source["scenes"][int(si)]["cloud_preview"];
        for(const auto& row:preview) {
          std::vector<double> values;row>>values;if(values.size()<3)continue;
          const Eigen::Vector3d p=lidar*Eigen::Vector3d(values[0],values[1],values[2]);
          Eigen::Vector2d pixel;if(camera.model.project(into_camera*p,pixel)&&pixel.x()>=0&&pixel.x()<1280&&pixel.y()>=0&&pixel.y()<1080)
            out<<"["<<pixel.x()<<pixel.y()<<(values.size()>3?values[3]:0)<<"]";
        }
        out<<"]"<<"}";++view_count;
      }
      ++si;
    }
    out<<"]"<<"view_count"<<int(view_count)<<"geometry"<<"{"<<"frame"<<"front_optical"<<"unit"<<"m"<<"frames"<<"[";
    out<<"{"<<"name"<<"LiDAR"<<"matrix";matrix(out,lidar);out<<"}";
    for(const auto& entry:rig.cameras) {out<<"{"<<"name"<<("cam"+std::to_string(entry.first))<<"matrix";matrix(out,entry.second.T_cam0_cam);out<<"}";}
    out<<"]"<<"scenes"<<"[";si=0;
    const size_t budget=std::max(size_t(1),std::min(size_t(2000),size_t(20000)/input.scenes.size()));
    for(const auto& scene:input.scenes) {
      const auto stats=stage=="scene_extraction"?poses.begin()->second:poses.at(scene.name);
      auto board=transform(stats["T_cam0_board"]);std::vector<int> order;stats["lidar_center_order"]>>order;
      if(stage=="scene_extraction")order={0,1,2,3};
      out<<"{"<<"name"<<scene.name<<"centers"<<"[";
      for(int slot=0;slot<4;++slot)point(out,lidar*scene.lidar_centers.at(order.at(slot)));
      out<<"]"<<"board_centers"<<"[";
      for(const auto& center:input.board.centers())point(out,board*center);
      out<<"]"<<"cloud"<<"[";
      const auto preview=source["scenes"][int(si++)]["cloud_preview"];
      size_t k=0,emitted=0;const size_t stride=std::max(size_t(1),preview.size()/budget);
      for(const auto& row:preview) {if(k++%stride||emitted>=budget)continue;std::vector<double> values;row>>values;
        if(values.size()>=3) {point(out,lidar*Eigen::Vector3d(values[0],values[1],values[2]));++emitted;}}
      out<<"]"<<"}";
    }
    out<<"]"<<"}";out.release();return 0;
  }catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
