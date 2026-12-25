#include <cstdlib>
#include <pcl/search/kdtree.h>
// FR-RELOCALIZATION B -- bootstrap plus continuous prior-map correction.
// Built against the *existing* FR-SLAM ScanContext V3 and PCL.
// Does not modify FR-LIO/IESKF.  No navigation or robot-motion commands.
//
// INPUT IMPORTANT: /fr_slam/current_scan is already in odom coordinates.
// We invert the time-matched /lidar_odometry pose before generating SC/ICP.
//
// TF IMPORTANT: FR-LIO owns world->odom and odom->lidar.  This node can ONLY
// publish prior_map->world after explicit acceptance; it never owns odom.

#include "fr_slam/common/point_types.hpp"
#include "fr_slam/relocalization/bootstrap_window.hpp"
#include "fr_slam/relocalization/tracking_point_to_plane.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <optional>
#include "fr_slam/loop/scan_context.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/conversions.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
namespace {
constexpr double PI = 3.14159265358979323846;
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
using CloudPtr = Cloud::Ptr;
using LocalCloud = pcl::PointCloud<LIDAR_POINT>;
using Iso = Eigen::Isometry3d;

void Require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
double Stamp(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + 1.e-9*static_cast<double>(t.nanosec);
}
std::string ReadText(const fs::path& path) {
  std::ifstream in(path);
  Require(static_cast<bool>(in), "Cannot open " + path.string());
  std::ostringstream ss; ss << in.rdbuf();
  Require(static_cast<bool>(in) || in.eof(), "Cannot read " + path.string());
  return ss.str();
}
std::string JsonString(const std::string& s, const std::string& key) {
  const std::regex re("\\\"" + key + "\\\"\\s*:\\s*\\\"([^\\\"]+)\\\"");
  std::smatch m;
  Require(std::regex_search(s,m,re), "Manifest missing string: " + key);
  return m[1].str();
}
double JsonNumber(const std::string& s, const std::string& key) {
  const std::regex re("\\\"" + key + "\\\"\\s*:\\s*([-+0-9.eE]+)");
  std::smatch m;
  Require(std::regex_search(s,m,re), "Manifest missing number: " + key);
  const double value = std::stod(m[1].str());
  Require(std::isfinite(value), "Manifest non-finite number: " + key);
  return value;
}
template<class T> T ReadBin(std::ifstream& in) {
  T value{};
  in.read(reinterpret_cast<char*>(&value),sizeof(value));
  Require(static_cast<bool>(in),"Truncated SC database binary");
  return value;
}
std::vector<std::string> CsvParts(const std::string& s) {
  std::vector<std::string> parts; std::istringstream in(s); std::string token;
  while (std::getline(in,token,',')) parts.push_back(token);
  return parts;
}
Eigen::Quaterniond NormalizedQ(double x,double y,double z,double w) {
  Eigen::Quaterniond q(w,x,y,z);
  Require(q.coeffs().allFinite() && q.norm()>1e-8,"Invalid quaternion");
  q.normalize(); return q;
}
Iso ReadPose(const geometry_msgs::msg::Pose& p) {
  Iso t=Iso::Identity();
  t.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);
  t.linear()=NormalizedQ(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w).toRotationMatrix();
  Require(t.matrix().allFinite(),"Non-finite odometry pose"); return t;
}
void SetPose(geometry_msgs::msg::Pose& dst,const Iso& t) {
  Eigen::Quaterniond q(t.rotation()); q.normalize();
  dst.position.x=t.translation().x(); dst.position.y=t.translation().y(); dst.position.z=t.translation().z();
  dst.orientation.x=q.x(); dst.orientation.y=q.y(); dst.orientation.z=q.z(); dst.orientation.w=q.w();
}
void SetTransform(geometry_msgs::msg::Transform& dst,const Iso& t) {
  Eigen::Quaterniond q(t.rotation()); q.normalize();
  dst.translation.x=t.translation().x(); dst.translation.y=t.translation().y(); dst.translation.z=t.translation().z();
  dst.rotation.x=q.x(); dst.rotation.y=q.y(); dst.rotation.z=q.z(); dst.rotation.w=q.w();
}
double Yaw(const Iso& t) { const auto& r=t.linear(); return std::atan2(r(1,0),r(0,0)); }
double Wrap(double x) { return std::atan2(std::sin(x),std::cos(x)); }
double RotDiffDeg(const Iso& a,const Iso& b) {
  const Eigen::Matrix3d delta=a.rotation().transpose()*b.rotation();
  const double cs=std::max(-1.,std::min(1.,0.5*(delta.trace()-1.)));
  return 180./PI*std::acos(cs);
}
Iso YawAlignment(const Iso& map_anchor,const Iso& odom_center,double target_yaw) {
  const double dyaw=Wrap(target_yaw-Yaw(odom_center));
  Iso t=Iso::Identity();
  t.linear()=Eigen::AngleAxisd(dyaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation()=map_anchor.translation()-t.linear()*odom_center.translation();
  return t;
}
CloudPtr Voxel(const CloudPtr& cloud,float leaf) {
  CloudPtr out(new Cloud);
  if (!cloud || cloud->empty()) return out;
  pcl::VoxelGrid<Point> grid;
  grid.setLeafSize(leaf,leaf,leaf); grid.setInputCloud(cloud); grid.filter(*out);
  return out;
}
struct Historical {
  std::uint64_t id=0;
  double timestamp=0;
  Iso T_map_lidar=Iso::Identity();
  fs::path file;
  ScanContextDescriptor descriptor;
  Eigen::VectorXf ring;
};
std::vector<Historical> LoadDatabase(const fs::path& db, ScanContextConfig& config) {
  Require(fs::is_directory(db),"Missing relocalization database directory: "+db.string());
  const auto js=ReadText(db/"manifest.json");
  Require(JsonString(js,"format")=="fr_slam_relocalization","Wrong database format");
  Require(static_cast<int>(JsonNumber(js,"version"))==1,"Requires database v1");
  Require(JsonString(js,"keyframe_cloud_frame")=="lidar_local","Expected LiDAR-local historical PCDs");
  Require(JsonString(js,"optimized_pose")=="PoseGraphNode.T_WK_lidar_to_map","Unexpected historical pose convention");
  config.num_rings=static_cast<std::size_t>(JsonNumber(js,"num_rings"));
  config.num_sectors=static_cast<std::size_t>(JsonNumber(js,"num_sectors"));
  config.min_radius=JsonNumber(js,"min_radius");
  config.max_radius=JsonNumber(js,"max_radius");
  config.min_valid_points=static_cast<std::size_t>(JsonNumber(js,"min_valid_points"));
  config.min_occupied_sectors=static_cast<std::size_t>(JsonNumber(js,"min_occupied_sectors"));
  config.min_occupied_cells=static_cast<std::size_t>(JsonNumber(js,"min_occupied_cells"));
  config.min_sector_coverage_ratio=JsonNumber(js,"min_sector_coverage_ratio");
  config.coverage_penalty_weight=JsonNumber(js,"coverage_penalty_weight");
  config.occupied_height_epsilon=JsonNumber(js,"occupied_height_epsilon");
  Require(config.num_rings>=1 && config.num_rings<=100 && config.num_sectors>=3 && config.num_sectors<=360,
          "Unreasonable SC dimensions");
  const fs::path canonical_db=fs::canonical(db);
  std::ifstream csv(db/"keyframe_poses.csv");
  Require(static_cast<bool>(csv),"Missing keyframe_poses.csv");
  std::string line;
  Require(static_cast<bool>(std::getline(csv,line)),"Empty keyframe_poses.csv");
  Require(line=="id,timestamp,x,y,z,qx,qy,qz,qw,cloud_file", "Unexpected pose CSV header");
  std::map<std::uint64_t,Historical> byid;
  while (std::getline(csv,line)) {
    if (line.empty()) continue;
    auto p=CsvParts(line);
    Require(p.size()==10,"Bad pose CSV row");
    Historical h; h.id=std::stoull(p[0]); h.timestamp=std::stod(p[1]);
    h.T_map_lidar=Iso::Identity();
    h.T_map_lidar.translation()=Eigen::Vector3d(std::stod(p[2]),std::stod(p[3]),std::stod(p[4]));
    h.T_map_lidar.linear()=NormalizedQ(std::stod(p[5]),std::stod(p[6]),std::stod(p[7]),std::stod(p[8])).toRotationMatrix();
    Require(h.T_map_lidar.matrix().allFinite() && std::isfinite(h.timestamp),"Invalid historical pose");
    const fs::path relative(p[9]);
    Require(relative.is_relative() && !relative.empty(),"Non-relative PCD path");
    for (const auto& part:relative) Require(part!="..","Parent-relative PCD path rejected");
    h.file=fs::canonical(db/relative);
    auto a=h.file.lexically_normal().string(), b=canonical_db.string()+fs::path::preferred_separator;
    Require(a.rfind(b,0)==0,"PCD path escapes database");
    Require(byid.emplace(h.id,std::move(h)).second,"Duplicate historical ID");
    Require(byid.size()<=100000,"Too many historical keyframes");
  }
  Require(!byid.empty(),"No historical keyframes");
  std::ifstream bin(db/"sc_descriptors.bin",std::ios::binary);
  Require(static_cast<bool>(bin),"Missing sc_descriptors.bin");
  char magic[8]; bin.read(magic,8);
  Require(static_cast<bool>(bin) && std::string(magic,8)=="FRSCDB01","Incorrect SC binary magic");
  const std::uint32_t ver=ReadBin<std::uint32_t>(bin), rings=ReadBin<std::uint32_t>(bin), sectors=ReadBin<std::uint32_t>(bin);
  const std::uint64_t count=ReadBin<std::uint64_t>(bin);
  Require(ver==1 && rings==config.num_rings && sectors==config.num_sectors,"SC binary dimensions/version mismatch");
  Require(count<=byid.size() && count>0,"Descriptor count invalid");
  const std::uint64_t record_bytes=4*sizeof(std::uint64_t)+sizeof(float)*rings*sectors;
  Require(fs::file_size(db/"sc_descriptors.bin")==28+record_bytes*count,"SC binary size mismatch");
  const std::uint16_t probe=1;
  Require(*reinterpret_cast<const unsigned char*>(&probe)==1,"SC binary needs little-endian host");
  std::set<std::uint64_t> seen;
  for (std::uint64_t k=0;k<count;++k) {
    const std::uint64_t id=ReadBin<std::uint64_t>(bin);
    const auto npts=ReadBin<std::uint64_t>(bin), nsec=ReadBin<std::uint64_t>(bin), ncells=ReadBin<std::uint64_t>(bin);
    auto it=byid.find(id);
    Require(it!=byid.end() && seen.insert(id).second,"SC ID missing or duplicate");
    auto& d=it->second.descriptor;
    d.matrix=Eigen::MatrixXf::Zero(rings,sectors);
    d.valid_points=npts; d.occupied_sectors=nsec; d.occupied_cells=ncells;
    for (std::uint32_t r=0;r<rings;++r) for(std::uint32_t c=0;c<sectors;++c) {
      d.matrix(r,c)=ReadBin<float>(bin);
    }
    Require(d.matrix.allFinite(),"Non-finite SC descriptor");
    d.valid=true;
    it->second.ring=d.matrix.rowwise().mean();
  }
  std::vector<Historical> result;
  result.reserve(count);
  for (auto& kv:byid) if(kv.second.descriptor.valid) result.push_back(std::move(kv.second));
  Require(result.size()==count,"SC records mismatch");
  return result;
}

// FR_RELOC_UNIFIED_VIRTUAL_SC_V1

std::vector<Historical> LoadVirtualDatabase(
    const fs::path& db,
    const ScanContextConfig& cfg)
{
  const auto js = ReadText(db/"manifest.json");

  Require(
    JsonString(js,"format")=="fr_slam_virtual_sc",
    "Wrong virtual SC database format");

  Require(
    JsonNumber(js,"version")==1,
    "Unsupported virtual SC database version");

  Require(
    JsonNumber(js,"num_rings")==cfg.num_rings &&
    JsonNumber(js,"num_sectors")==cfg.num_sectors &&
    JsonNumber(js,"min_radius")==cfg.min_radius &&
    JsonNumber(js,"max_radius")==cfg.max_radius &&
    JsonNumber(js,"min_valid_points")==cfg.min_valid_points &&
    JsonNumber(js,"min_occupied_sectors")==cfg.min_occupied_sectors &&
    JsonNumber(js,"min_occupied_cells")==cfg.min_occupied_cells &&
    std::abs(JsonNumber(js,"occupied_height_epsilon")-
             cfg.occupied_height_epsilon)<1e-9,
    "Virtual SC configuration mismatch");

  std::ifstream csv(db/"virtual_icp_seeds.csv");

  Require(bool(csv),"Missing virtual_icp_seeds.csv");

  std::string line;

  Require(bool(std::getline(csv,line)),
          "Empty virtual seed CSV");

  Require(
    line.find(
      "id,x,y,z,qx,qy,qz,qw,"
    )==0,
    "Unexpected virtual seed CSV header");

  std::map<std::uint64_t,Historical> poses;

  constexpr std::uint64_t ID_OFFSET = 1000000000ULL;

  while(std::getline(csv,line)){

    if(line.empty())continue;

    auto p = CsvParts(line);

    Require(p.size()>=8,"Invalid virtual seed row");

    const auto id=std::stoull(p[0]);

    Require(id<ID_OFFSET,"Virtual ID too large");

    Historical h;

    h.id=ID_OFFSET+id;

    h.T_map_lidar=Iso::Identity();

    h.T_map_lidar.translation()=
      Eigen::Vector3d(
        std::stod(p[1]),
        std::stod(p[2]),
        std::stod(p[3]));

    h.T_map_lidar.linear()=
      NormalizedQ(
        std::stod(p[4]),
        std::stod(p[5]),
        std::stod(p[6]),
        std::stod(p[7])).toRotationMatrix();

    Require(
      h.T_map_lidar.matrix().allFinite(),
      "Invalid virtual pose");

    Require(
      poses.emplace(id,std::move(h)).second,
      "Duplicate virtual pose ID");
  }

  std::ifstream bin(
    db/"sc_descriptors.bin",
    std::ios::binary);

  Require(bool(bin),"Missing virtual SC binary");

  char magic[8];

  bin.read(magic,8);

  Require(
    bool(bin) &&
    std::string(magic,8)=="FRSCDB01",
    "Wrong virtual SC binary magic");

  const auto version=ReadBin<std::uint32_t>(bin);
  const auto rings=ReadBin<std::uint32_t>(bin);
  const auto sectors=ReadBin<std::uint32_t>(bin);
  const auto count=ReadBin<std::uint64_t>(bin);

  Require(
    version==1 &&
    rings==cfg.num_rings &&
    sectors==cfg.num_sectors,
    "Virtual SC binary dimensions mismatch");

  Require(
    count>0 &&
    count==poses.size() &&
    count==JsonNumber(js,"descriptor_count"),
    "Virtual descriptor count mismatch");

  const std::uint16_t endian_probe=1;

  Require(
    *reinterpret_cast<const unsigned char*>(
      &endian_probe)==1,
    "Virtual SC requires little-endian host");

  const std::uint64_t record_bytes=
    4*sizeof(std::uint64_t)+
    sizeof(float)*rings*sectors;

  Require(
    fs::file_size(db/"sc_descriptors.bin")==
      28+count*record_bytes,
    "Virtual SC binary size mismatch");

  std::set<std::uint64_t> seen;

  for(std::uint64_t k=0;k<count;++k){

    const auto id=ReadBin<std::uint64_t>(bin);

    const auto npts=ReadBin<std::uint64_t>(bin);
    const auto nsec=ReadBin<std::uint64_t>(bin);
    const auto ncells=ReadBin<std::uint64_t>(bin);

    auto it=poses.find(id);

    Require(
      it!=poses.end() && seen.insert(id).second,
      "Missing or duplicate virtual descriptor ID");

    auto& d=it->second.descriptor;

    d.matrix=Eigen::MatrixXf::Zero(rings,sectors);

    d.valid_points=npts;
    d.occupied_sectors=nsec;
    d.occupied_cells=ncells;

    for(std::uint32_t r=0;r<rings;++r)
      for(std::uint32_t c=0;c<sectors;++c)
        d.matrix(r,c)=ReadBin<float>(bin);

    Require(
      d.matrix.allFinite() &&
      (d.matrix.array()>=0.0f).all(),
      "Invalid virtual SC descriptor");

    d.valid=true;

    it->second.ring=d.matrix.rowwise().mean();
  }

  std::vector<Historical> result;

  result.reserve(count);

  for(auto& kv:poses){

    Require(
      kv.second.descriptor.valid,
      "Missing virtual descriptor");

    result.push_back(std::move(kv.second));
  }

  return result;
}


struct StampedPose { builtin_interfaces::msg::Time ros_stamp; double stamp=0; Iso T=Iso::Identity(); std::string header,child; };
struct Frame {
  double stamp=0;
  builtin_interfaces::msg::Time ros_stamp;
  Iso odom=Iso::Identity();
  Iso world=Iso::Identity();
  CloudPtr cloud;
  ScanContextDescriptor sc;
  Eigen::VectorXf ring;
};
struct Hypothesis {
  bool protected_center=false;
  std::size_t history_idx=0;
  Iso T_map_odom=Iso::Identity();
  double sc_distance=std::numeric_limits<double>::infinity();
  std::string source;
};
struct Registration {
  const char* diagnostic_reason="NOT_RUN";
  bool valid=false;
  Iso pose=Iso::Identity();
  double fit=std::numeric_limits<double>::infinity();
  double overlap=0;
  double correction_m=std::numeric_limits<double>::infinity();
  double correction_deg=std::numeric_limits<double>::infinity();
  fr_tracking::PlaneDiagnostics plane;
};
struct Verified {
  Hypothesis hypothesis;
  Iso T_map_odom=Iso::Identity();
  double median_fit=std::numeric_limits<double>::infinity();
  double mean_overlap=0;
  double scatter_m=std::numeric_limits<double>::infinity();
  double scatter_deg=std::numeric_limits<double>::infinity();
  std::size_t valid_frames=0;
};
// Append-only diagnostics. Dedicated writer thread: no disk IO in ROS callbacks or ICP loop.
// Queued records are bounded; dropped records are reported in events.log on shutdown.
class AuditLog {
public:
  explicit AuditLog(const fs::path& output_base) {
    Require(!output_base.empty(), "audit_output_dir must not be empty");
    fs::create_directories(output_base);
    const auto tick=std::chrono::system_clock::now().time_since_epoch();
    const auto millis=std::chrono::duration_cast<std::chrono::milliseconds>(tick).count();
    dir_=output_base/("run_"+std::to_string(millis));
    for (int seq=1;fs::exists(dir_);++seq)
      dir_=output_base/("run_"+std::to_string(millis)+"_"+std::to_string(seq));
    fs::create_directories(dir_);
    const std::array<std::pair<std::string,std::string>,10> specs={{
      {"retrieval.csv","attempt_id,stamp,query_index,kf_id,source,sc_distance,protected_center,seed_x,seed_y,seed_z,seed_yaw_deg"},
      {"registration.csv","attempt_id,stamp,candidate_index,kf_id,source,stage,frame_index,frame_stamp,converged_valid,fit_m2,overlap,correction_m,correction_deg,initial_x,initial_y,initial_z,result_x,result_y,result_z"},
      {"verification.csv","attempt_id,stamp,candidate_index,kf_id,source,valid_frames,required_frames,median_fit_m2,mean_overlap,scatter_m,scatter_deg,map_odom_x,map_odom_y,map_odom_z,full_window_valid,passes_quality"},
      {"decisions.csv","attempt_id,stamp,window_start,stationary,window_frames,travel_m,candidates,center_pass,verified,best_kf,best_source,fit_m2,overlap,scatter_m,scatter_deg,distinct_found,gap,passes_quality,accepted_by_rules,final_acceptable,reason,best_x,best_y,best_z,best_qx,best_qy,best_qz,best_qw,elapsed_s"},
      {"tracking.csv","stamp,accepted,reason,fit_m2,overlap,correction_m,correction_deg,elapsed_s,latest_jump_m,latest_jump_deg"},
      {"global_trajectory.csv","timestamp,x,y,z,qx,qy,qz,qw"},
      {"lio_trajectory.csv","timestamp,x,y,z,qx,qy,qz,qw"},
      {"tracking_geometry.csv","stamp,mode,accepted,reason,solver_reason,geometry_valid,iterations,correspondences,weak_directions,suppressed_directions,scale_L,rel0,rel1,rel2,rel3,rel4,rel5,weak_rx,weak_ry,weak_rz,weak_tx,weak_ty,weak_tz,stopped_by_increment,stopped_by_fitness,pred_x,pred_y,pred_z,pred_qx,pred_qy,pred_qz,pred_qw,result_x,result_y,result_z,result_qx,result_qy,result_qz,result_qw"},
      {"single_scan_results.csv","attempt_id,timestamp,kf_id,sc_distance,valid,quality_pass,reason,fitness_m2,overlap,x,y,z,qx,qy,qz,qw"},
      {"events.log","# unix_time_ms,event,description"}
    }};
    for(const auto& spec:specs){
      auto& out=streams_[spec.first];out.open(dir_/spec.first,std::ios::out|std::ios::trunc);
      Require(bool(out),"Cannot open diagnostic log "+(dir_/spec.first).string());
      out<<spec.second<<'\n';
    }
    thread_=std::thread([this]{WriteLoop();});
  }
  ~AuditLog(){
    {std::lock_guard<std::mutex> lock(mu_);stopping_=true;}
    cv_.notify_all();if(thread_.joinable())thread_.join();
  }
  const fs::path& directory()const{return dir_;}
  void Add(const std::string& file,std::string line){
    std::lock_guard<std::mutex> lock(mu_);
    if(queue_.size()>=100000){++dropped_;return;}
    queue_.emplace_back(file,std::move(line));cv_.notify_one();
  }
  void Event(const std::string& kind,const std::string& detail){
    const auto now=std::chrono::system_clock::now().time_since_epoch();
    const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    Add("events.log",std::to_string(ms)+","+kind+","+detail);
  }
private:
  void WriteLoop(){
    for(;;){
      std::deque<std::pair<std::string,std::string>> batch;
      {std::unique_lock<std::mutex> lock(mu_);
       cv_.wait(lock,[this]{return stopping_||!queue_.empty();});
       batch.swap(queue_);
       if(stopping_&&batch.empty())break;
      }
      for(const auto& record:batch){
        const auto found=streams_.find(record.first);
        if(found!=streams_.end())found->second<<record.second<<'\n';
      }
      for(auto& stream:streams_)stream.second.flush();
    }
    streams_["events.log"]<<"# dropped_records="<<dropped_<<'\n';
    for(auto& stream:streams_)stream.second.flush();
  }
  fs::path dir_;
  std::map<std::string,std::ofstream> streams_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::deque<std::pair<std::string,std::string>> queue_;
  std::thread thread_;
  bool stopping_=false;
  std::uint64_t dropped_=0;
};

std::string AuditNumber(double x){
  if(!std::isfinite(x))return "nan";
  std::ostringstream o;o<<std::setprecision(12)<<x;return o.str();
}
std::string AuditPose(const Iso& t){
  const auto& p=t.translation();
  Eigen::Quaterniond q(t.rotation());q.normalize();
  return AuditNumber(p.x())+","+AuditNumber(p.y())+","+AuditNumber(p.z())+","+
    AuditNumber(q.x())+","+AuditNumber(q.y())+","+AuditNumber(q.z())+","+AuditNumber(q.w());
}
std::string AuditVec3(const Iso& t){
  const auto& p=t.translation();
  return AuditNumber(p.x())+","+AuditNumber(p.y())+","+AuditNumber(p.z());
}
} // namespace

class Relocalizer : public rclcpp::Node {
public:
  Relocalizer():Node("relocalization") {
    db_=this->declare_parameter<std::string>("database_dir","");
    prior_frame_=this->declare_parameter<std::string>("prior_frame","prior_map");
    odom_frame_=this->declare_parameter<std::string>("odom_frame","odom");
    world_frame_=this->declare_parameter<std::string>("world_frame","world");
    scan_topic_=this->declare_parameter<std::string>("scan_topic","/fr_slam/current_scan");
    odom_topic_=this->declare_parameter<std::string>("odom_topic","/lidar_odometry");
    corrected_topic_=this->declare_parameter<std::string>("corrected_topic","/corrected_odometry");
    publish_tf_=this->declare_parameter<bool>("publish_prior_tf",false);
    auto_accept_=this->declare_parameter<bool>("auto_accept",false);
    candidate_distance_=declare_parameter<double>("candidate_distinct_distance_m",0.65);
    candidate_angle_=declare_parameter<double>("candidate_distinct_rotation_deg",12.0);
    allow_single_=declare_parameter<bool>("allow_single_candidate_accept",false);
    Require(std::isfinite(candidate_distance_) && candidate_distance_>0 &&
      std::isfinite(candidate_angle_) && candidate_angle_>0 && candidate_angle_<=180,
      "Invalid candidate separation thresholds");
    initial_top_k_=declare_parameter<int>("initial_top_k",5);

    // FR_RELOC_MULTI_HYPOTHESIS_V2
    multi_hypothesis_initial_ =
      declare_parameter<bool>("multi_hypothesis_initial",false);

    // FR_RELOC_MULTI_SCORING_V21
    multi_hypothesis_scoring_ =
      declare_parameter<bool>("multi_hypothesis_scoring",false);

    // FR_RELOC_GEOMETRIC_DECISION_V22
    multi_geometric_decision_ =
      declare_parameter<bool>("multi_geometric_decision",false);

    // FR_FIXED_HYPOTHESIS_V1
    fixed_hypothesis_verification_ =
      declare_parameter<bool>(
        "fixed_hypothesis_verification",false);

    multi_accept_mean_fit_ =
      declare_parameter<double>("multi_accept_mean_fit_m2",0.018);

    multi_accept_gap_ =
      declare_parameter<double>("multi_accept_gap",0.20);

    multi_min_frames_ =
      declare_parameter<int>("multi_min_frames",2);

    multi_max_frames_ =
      declare_parameter<int>("multi_max_frames",5);

    multi_max_misses_ =
      declare_parameter<int>("multi_max_misses",2);

    Require(
      multi_min_frames_>=2 &&
      multi_max_frames_>=multi_min_frames_ &&
      multi_max_frames_<=20 &&
      multi_max_misses_>=1,
      "Invalid multi-hypothesis scoring parameters");
    const bool relaxed_test =
      declare_parameter<bool>("relaxed_initial_test",false);

    Require(!relaxed_test ||
      (!auto_accept_ && !publish_tf_),
      "Relaxed test requires auto_accept=false and publish_prior_tf=false");
    declare_parameter<bool>("diagnose_initial_candidates",false);

    single_scan_eval_ =
      declare_parameter<bool>("single_scan_eval", false);

    Require(!single_scan_eval_ ||
      (!auto_accept_ && !publish_tf_ &&
       !relaxed_test &&
       !get_parameter("diagnose_initial_candidates").as_bool()),
      "Single-scan evaluation requires strict matching and no auto accept/TF");
    Require(initial_top_k_>=1 && initial_top_k_<=10,"initial_top_k must be 1..10");
    tracking_enabled_=declare_parameter<bool>("tracking_enabled",false);
    tracking_hz_=declare_parameter<double>("tracking_hz",0.5);
    tracking_registration_=declare_parameter<std::string>("tracking_registration","p2p");
    tracking_degen_hard_=declare_parameter<double>("tracking_degeneracy_hard_relative",0.01);
    tracking_degen_weak_=declare_parameter<double>("tracking_degeneracy_weak_relative",0.03);
    Require(tracking_registration_=="p2p" || tracking_registration_=="p2plane" ||
            tracking_registration_=="p2plane_degenerate",
            "Invalid tracking_registration");
    Require(std::isfinite(tracking_degen_hard_) && std::isfinite(tracking_degen_weak_) &&
            tracking_degen_hard_>0 && tracking_degen_weak_>=tracking_degen_hard_ &&
            tracking_degen_weak_<=1.0,"Invalid tracking degeneracy thresholds");
    RCLCPP_INFO(get_logger(),"[TRACK_SOLVER] %s hard=%.4f weak=%.4f",
                tracking_registration_.c_str(),tracking_degen_hard_,tracking_degen_weak_);
    tracking_corr_=declare_parameter<double>("tracking_correspondence_m",0.6);
    tracking_max_fit_=declare_parameter<double>("tracking_max_fitness_m2",0.035);
    tracking_overlap_=declare_parameter<double>("tracking_min_overlap",0.8);
    tracking_step_m_=declare_parameter<double>("tracking_max_correction_m",0.4);
    tracking_step_deg_=declare_parameter<double>("tracking_max_correction_deg",5.0);
    tracking_timeout_=declare_parameter<double>("tracking_timeout_s",10.0);

    // FR_CONTINUOUS_LIO_POSE_V1
    continuous_lio_pose_enable_=declare_parameter<bool>(
        "continuous_lio_pose_enable",false);
    input_timeout_=declare_parameter<double>("input_timeout_s",3.0);
    initial_age_=declare_parameter<double>("initial_max_age_s",8.0);
    failure_limit_=declare_parameter<int>("tracking_failure_limit",3);
    Require(std::isfinite(tracking_hz_) && tracking_hz_>0 && tracking_hz_<=10 &&
      std::isfinite(tracking_corr_) && tracking_corr_>0 && tracking_corr_<=2 &&
      std::isfinite(tracking_max_fit_) && tracking_max_fit_>0 &&
      tracking_overlap_>0 && tracking_overlap_<=1 &&
      std::isfinite(tracking_step_m_) && tracking_step_m_>0 &&
      std::isfinite(tracking_step_deg_) && tracking_step_deg_>0 &&
      std::isfinite(tracking_timeout_) && tracking_timeout_>1./tracking_hz_ &&
      std::isfinite(input_timeout_) && input_timeout_>0 &&
      std::isfinite(initial_age_) && initial_age_>0 && failure_limit_>0,
      "Invalid continuous localization parameters");
    stationary_first_=declare_parameter<bool>("stationary_first",true);
    stationary_m_=declare_parameter<double>("stationary_translation_m",0.08);
    stationary_deg_=declare_parameter<double>("stationary_rotation_deg",3.0);
    Require(stationary_m_>0 && stationary_deg_>0,"Invalid stationary tolerances");
    history_window_=this->declare_parameter<int>("window_size",5);
    min_travel_=this->declare_parameter<double>("min_travel_m",0.0);
    sample_distance_=this->declare_parameter<double>("sample_distance_m",0.40);
    sample_interval_=this->declare_parameter<double>("sample_interval_s",0.90);
    attempt_interval_=this->declare_parameter<double>("attempt_interval_s",2.0);
    max_probes_=this->declare_parameter<int>("max_center_probes",32);
    verify_top_=this->declare_parameter<int>("verify_top",6);
    voxel_=this->declare_parameter<double>("voxel_m",0.30);
    radius_=this->declare_parameter<double>("submap_radius_m",5.0);
    max_fit_=this->declare_parameter<double>("max_median_fitness_m2",0.035);
    min_overlap_=this->declare_parameter<double>("min_mean_overlap",0.80);
    min_gap_=this->declare_parameter<double>("min_distinct_fitness_gap",0.25);
    max_scatter_m_=this->declare_parameter<double>("max_se3_translation_scatter_m",0.20);
    max_scatter_deg_=this->declare_parameter<double>("max_se3_rotation_scatter_deg",2.0);
    audit_dir_=this->declare_parameter<std::string>("audit_output_dir","");
    Require(!db_.empty(),"database_dir must specify the previously saved FR-SLAM map");
    Require(prior_frame_!=world_frame_ && prior_frame_!=odom_frame_ && world_frame_!=odom_frame_,
            "prior_map, world and odom frames must all be different");
    Require(history_window_>=2 && history_window_<=12 && max_probes_>=16 && max_probes_<=150 &&
            verify_top_>=2 && verify_top_<=20 && voxel_>=0.1 && radius_>=2 &&
            min_travel_>=0 && min_overlap_>0 && min_overlap_<=1 &&
            max_fit_>0 && min_gap_>=0 && min_gap_<1,"Invalid relocalizer parameters");
    ScanContextConfig cfg;
    if(!audit_dir_.empty()){
      audit_=std::make_unique<AuditLog>(audit_dir_);

    }
    Require(!single_scan_eval_ || bool(audit_),
      "Single-scan evaluation requires audit_output_dir");


    historical_=LoadDatabase(db_,cfg);

    real_history_count_=historical_.size();

    sc_database_mode_=
      declare_parameter<std::string>(
        "sc_database_mode","original");

    virtual_sc_dir_=
      declare_parameter<std::string>(
        "virtual_sc_database_dir","");

    icp_target_mode_=
      declare_parameter<std::string>(
        "icp_target_mode","historical");

    prior_map_file_=
      declare_parameter<std::string>(
        "prior_map_file","");

    Require(
      sc_database_mode_=="original" ||
      sc_database_mode_=="unified" ||
      sc_database_mode_=="virtual",
      "Invalid sc_database_mode");

    Require(
      icp_target_mode_=="historical" ||
      icp_target_mode_=="global_map",
      "Invalid icp_target_mode");

    if(sc_database_mode_!="original"){

      Require(
        !virtual_sc_dir_.empty(),
        "Virtual SC database path required");

      Require(
        multi_hypothesis_initial_ &&
        multi_hypothesis_scoring_ &&
        multi_geometric_decision_,
        "Virtual SC requires V2.3 geometric mode");

      Require(
        !get_parameter(
          "diagnose_initial_candidates").as_bool(),
        "Virtual SC incompatible with forced KF diagnostics");

      auto virtual_history=
        LoadVirtualDatabase(virtual_sc_dir_,cfg);

      for(const auto& h:historical_)
        Require(
          h.id<1000000000ULL,
          "Historical ID conflicts with virtual ID range");

      for(auto& h:virtual_history)
        historical_.push_back(std::move(h));
    }

    if(icp_target_mode_=="global_map")
      InitializeGlobalMapTarget();

    RCLCPP_INFO(
      get_logger(),
      "[SC_DATABASE] mode=%s real=%zu virtual=%zu total=%zu target=%s",
      sc_database_mode_.c_str(),
      real_history_count_,
      historical_.size()-real_history_count_,
      historical_.size(),
      icp_target_mode_.c_str());

    if(audit_)
      audit_->Event(
        "SC_DATABASE",
        "mode="+sc_database_mode_+
        " real="+std::to_string(real_history_count_)+
        " virtual="+std::to_string(
          historical_.size()-real_history_count_)+
        " target="+icp_target_mode_);


    // FR_RELOC_SC_COVERAGE_ABLATION_V1
    cfg.coverage_penalty_weight =
      this->declare_parameter<double>(
        "sc_coverage_penalty_weight", 0.0);

    Require(
      std::isfinite(cfg.coverage_penalty_weight) &&
      cfg.coverage_penalty_weight >= 0.0 &&
      cfg.coverage_penalty_weight <= 1.0,
      "Invalid SC coverage penalty weight");



    sc_=std::make_unique<ScanContext>(cfg);
    if(audit_){
      std::ofstream config(audit_->directory()/"config_snapshot.yaml");
      config<<"database_dir: "<<db_<<"\n"<<"prior_frame: "<<prior_frame_
            <<"\n"<<"odom_frame: "<<odom_frame_<<"\n"<<"world_frame: "<<world_frame_
            <<"\n"<<"scan_topic: "<<scan_topic_<<"\n"<<"odom_topic: "<<odom_topic_
            <<"\n"<<"corrected_topic: "<<corrected_topic_<<"\n"
            <<"publish_prior_tf: "<<publish_tf_<<"\n"<<"auto_accept: "<<auto_accept_
            <<"\n"<<"single_scan_eval: "<<single_scan_eval_
             <<"\n"<<"stationary_first: "<<stationary_first_
            <<"\n"<<"window_size: "<<history_window_
            <<"\n"<<"stationary_translation_m: "<<stationary_m_
            <<"\n"<<"stationary_rotation_deg: "<<stationary_deg_
            <<"\n"<<"min_travel_m: "<<min_travel_
            <<"\n"<<"sample_distance_m: "<<sample_distance_
            <<"\n"<<"sample_interval_s: "<<sample_interval_
            <<"\n"<<"attempt_interval_s: "<<attempt_interval_
            <<"\n"<<"max_center_probes: "<<max_probes_
            <<"\n"<<"verify_top: "<<verify_top_
            <<"\n"<<"voxel_m: "<<voxel_<<"\n"<<"submap_radius_m: "<<radius_
            <<"\n"<<"max_median_fitness_m2: "<<max_fit_
            <<"\n"<<"min_mean_overlap: "<<min_overlap_
            <<"\n"<<"min_distinct_fitness_gap: "<<min_gap_
            <<"\n"<<"max_se3_translation_scatter_m: "<<max_scatter_m_
            <<"\n"<<"max_se3_rotation_scatter_deg: "<<max_scatter_deg_
            <<"\n"<<"historical_keyframes: "<<historical_.size()
            <<"\n"<<"sc_rings: "<<cfg.num_rings<<"\n"<<"sc_sectors: "<<cfg.num_sectors<<"\n";
      config<<"initial_top_k: "<<initial_top_k_<<"\n";
      config<<"sc_database_mode: "<<sc_database_mode_<<"\n";
      config<<"real_history_count: "<<real_history_count_<<"\n";
      config<<"virtual_history_count: "
            <<historical_.size()-real_history_count_<<"\n";
      config<<"virtual_sc_database_dir: "<<virtual_sc_dir_<<"\n";
      config<<"icp_target_mode: "<<icp_target_mode_<<"\n";
      config<<"prior_map_file: "<<prior_map_file_<<"\n";
      config<<"sc_coverage_penalty_weight: "
            <<cfg.coverage_penalty_weight<<"\n";
      config<<"multi_hypothesis_initial: "
            <<(multi_hypothesis_initial_?"true":"false")<<"\n";
      config<<"multi_hypothesis_scoring: "
            <<(multi_hypothesis_scoring_?"true":"false")<<"\n";
      config<<"multi_min_frames: "<<multi_min_frames_<<"\n";
      config<<"multi_max_frames: "<<multi_max_frames_<<"\n";
      config<<"multi_max_misses: "<<multi_max_misses_<<"\n";
      config<<"multi_geometric_decision: "
            <<(multi_geometric_decision_?"true":"false")<<"\n";
      config<<"fixed_hypothesis_verification: "
            <<(fixed_hypothesis_verification_?"true":"false")<<"\n";
      config<<"multi_accept_mean_fit_m2: "
            <<multi_accept_mean_fit_<<"\n";
      config<<"multi_accept_gap: "
            <<multi_accept_gap_<<"\n";
      config<<"candidate_distinct_distance_m: "<<candidate_distance_
        <<"\ncandidate_distinct_rotation_deg: "<<candidate_angle_
        <<"\nallow_single_candidate_accept: "<<allow_single_<<"\n";
      config<<"tracking_enabled: "<<tracking_enabled_<<"\ntracking_hz: "<<tracking_hz_
        <<"\ntracking_correspondence_m: "<<tracking_corr_<<"\ntracking_max_fitness_m2: "<<tracking_max_fit_
        <<"\ntracking_min_overlap: "<<tracking_overlap_<<"\ntracking_max_correction_m: "<<tracking_step_m_
        <<"\ntracking_max_correction_deg: "<<tracking_step_deg_<<"\ntracking_timeout_s: "<<tracking_timeout_
        <<"\ninput_timeout_s: "<<input_timeout_<<"\ninitial_max_age_s: "<<initial_age_
        <<"\ntracking_failure_limit: "<<failure_limit_<<"\n";
      config<<"tracking_registration: "<<tracking_registration_
        <<"\ntracking_degeneracy_hard_relative: "<<tracking_degen_hard_
        <<"\ntracking_degeneracy_weak_relative: "<<tracking_degen_weak_<<"\n";
      audit_->Event("START","historical_keyframes="+std::to_string(historical_.size()));
    }

    RCLCPP_INFO(
      get_logger(),
      "\n================ FR-SLAM RELOCALIZATION ================\n"
      " Historical keyframes : %zu\n"
      " Scan Context         : %zu x %zu\n"
      " SC coverage penalty  : %.3f\n"
      " Top-K candidates     : %d\n"
      " LocalMap radius      : %.2f m\n"
      " Voxel size           : %.2f m\n"
      " Initial fitness max  : %.3f m2\n"
      " Initial overlap min  : %.1f%%\n"
      " Tracking fitness max : %.3f m2\n"
      " Tracking overlap min : %.1f%%\n"
      " Tracking frequency   : %.2f Hz\n"
      " Tracking enabled     : %s\n"
      " Auto accept          : %s\n"
      " Publish prior TF     : %s\n"
      " State                : SEARCHING\n"
      " Scan topic           : %s\n"
      " Database             : %s\n"
      " Audit directory      : %s\n"
      "========================================================",
      historical_.size(),
      cfg.num_rings, cfg.num_sectors,
      cfg.coverage_penalty_weight,
      initial_top_k_, radius_, voxel_,
      max_fit_, min_overlap_ * 100.0,
      tracking_max_fit_, tracking_overlap_ * 100.0,
      tracking_hz_,
      tracking_enabled_ ? "YES" : "NO",
      auto_accept_ ? "YES" : "NO",
      publish_tf_ ? "YES" : "NO",
      scan_topic_.c_str(),
      db_.c_str(),
      audit_ ? audit_->directory().string().c_str() : "DISABLED");
    status_pub_=create_publisher<std_msgs::msg::String>("/fr_slam/relocalization/status",10);
    hypotheses_pub_=create_publisher<geometry_msgs::msg::PoseArray>("/fr_slam/relocalization/hypotheses",rclcpp::QoS(1).reliable().transient_local());
    candidate_pub_=create_publisher<geometry_msgs::msg::PoseStamped>("/fr_slam/relocalization/candidate_pose",10);
    aligned_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/fr_slam/relocalization/candidate_aligned_scan",rclcpp::QoS(2).reliable());
    global_pub_=create_publisher<geometry_msgs::msg::PoseStamped>("/fr_slam/relocalization/global_pose",10);
    map_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/fr_slam/relocalization/prior_map_cloud",
                 rclcpp::QoS(1).reliable().transient_local());
    broadcaster_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    auto reliable=rclcpp::QoS(rclcpp::KeepLast(200)).reliable();
    auto scan_qos=rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    raw_odom_sub_=create_subscription<nav_msgs::msg::Odometry>(odom_topic_,reliable,
        [this](const nav_msgs::msg::Odometry::SharedPtr m){OnOdom(m,false);});
    corrected_sub_=create_subscription<nav_msgs::msg::Odometry>(corrected_topic_,reliable,
        [this](const nav_msgs::msg::Odometry::SharedPtr m){OnOdom(m,true);});
    scan_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(scan_topic_,scan_qos,
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr m){OnScan(m);});
    reset_srv_=create_service<std_srvs::srv::Trigger>("/fr_slam/relocalization/reset",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> out){
        std::lock_guard<std::mutex> lock(mu_);
        Invalidate("RESET"); odom_poses_.clear(); world_poses_.clear();
        if(audit_)audit_->Event("RESET","epoch="+std::to_string(epoch_));
        ClearBootstrap();
        state_="SEARCHING"; query_window_.clear(); scan_queue_.clear(); last_eval_= -1.e99;
        out->success=true; out->message="reset; no TF until a new explicit acceptance";
        cv_.notify_all();
      });
    accept_srv_=create_service<std_srvs::srv::Trigger>("/fr_slam/relocalization/accept",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> out){
        std::lock_guard<std::mutex> lock(mu_);
        if(!pending_ || !Fresh(pending_stamp_,initial_age_) || SteadyNow()-pending_wall_>initial_age_) { out->success=false;out->message="No fresh, fully validated pending candidate";
          pending_=false;
          if(audit_)audit_->Event("ACCEPT_REJECTED","missing_or_stale_candidate");
          return; }
        Accept(pending_map_odom_,pending_stamp_);
        if(audit_)audit_->Event("ACCEPT","T_map_odom="+AuditPose(accepted_map_odom_));
        out->success=true;out->message=publish_tf_ ? "LOCALIZED, prior_map->world TF ENABLED" :
                                          "LOCALIZED diagnostic only; publish_prior_tf=false";
      });
    map_srv_=create_service<std_srvs::srv::Trigger>("/fr_slam/relocalization/publish_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> out){
        try {PublishHistoricalMap();out->success=true;out->message="historical cloud published";}
        catch(const std::exception& e){out->success=false;out->message=e.what();}
      });
    heartbeat_=create_wall_timer(std::chrono::seconds(1),[this]{
      std::lock_guard<std::mutex> lock(mu_);
      CheckHealth();
      PublishStatus();
    });
    worker_=std::thread([this]{Worker();});
    RCLCPP_WARN(
      get_logger(),
      "[RELOC] Verify localization in RViz before enabling navigation.");
  }
  ~Relocalizer() override {
    {std::lock_guard<std::mutex> lock(mu_); stop_=true;}
    cv_.notify_all(); if(worker_.joinable()) worker_.join();
  }
private:
  static double SteadyNow(){
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  bool Fresh(double stamp,double age) {
    const double now=get_clock()->now().seconds();
    return stamp>0 && now>=stamp-0.1 && now-stamp<=age &&
      !odom_poses_.empty() && odom_poses_.back().stamp-stamp<=age;
  }
  bool InputsFresh() {
    return !odom_poses_.empty() && !world_poses_.empty() &&
      SteadyNow()-raw_wall_<=input_timeout_ && SteadyNow()-world_wall_<=input_timeout_ &&
      Fresh(odom_poses_.back().stamp,input_timeout_) && Fresh(world_poses_.back().stamp,input_timeout_);
  }
  // Called with mu_ held. Publish transitions without waiting for the heartbeat.
  bool OrdinaryMatchingFailure() const {
    return reason_=="FITNESS" ||
           reason_=="OVERLAP" ||
           reason_=="REGISTRATION_FAILED" ||
           reason_=="TRACKING_TIMEOUT";
  }

  bool FallbackPoseAllowed() {
    return continuous_lio_pose_enable_ &&
           locked_ &&
           tracking_enabled_ &&
           state_=="TRACKING_HOLD" &&
           OrdinaryMatchingFailure() &&
           InputsFresh();
  }

  bool PoseOutputAllowed() {
    return (locked_ && state_=="LOCALIZED") ||
           FallbackPoseAllowed();
  }

  void PublishStatus(){
      const bool ready=locked_ && state_=="LOCALIZED" && tracking_enabled_ && InputsFresh() &&
        Fresh(last_good_stamp_,tracking_timeout_) && SteadyNow()-last_good_wall_<=tracking_timeout_ &&
        SteadyNow()-last_fusion_wall_<=input_timeout_;
      std_msgs::msg::String msg;
      msg.data="state="+state_+" candidate_acceptable="+
        ((pending_ && Fresh(pending_stamp_,initial_age_))?"true":"false")+
        " localization_ready="+(ready?"true":"false")+
        " tf_active="+((PoseOutputAllowed() && publish_tf_ && InputsFresh())?"true":"false")+
        " tracking_enabled="+(tracking_enabled_?"true":"false")+
        " tracking_failures="+std::to_string(tracking_failures_)+
        " reason="+reason_+" map_frame="+prior_frame_;

      if(continuous_lio_pose_enable_){
        const bool propagation_ready =
          PoseOutputAllowed() && InputsFresh() &&
          SteadyNow()-last_fusion_wall_<=input_timeout_;

        msg.data += " pose_propagation_ready="+
          std::string(propagation_ready?"true":"false");

        msg.data += " pose_source="+
          std::string(
            FallbackPoseAllowed() ? "LIO_FALLBACK" :
            state_=="LOCALIZED" && locked_ ?
              "MAP_CORRECTED_LIO" : "INVALID");

        msg.data += " map_correction_stamp_ns="+std::to_string(
          locked_ ? static_cast<std::int64_t>(std::llround(last_good_stamp_*1e9)) : 0);
        msg.data += " map_correction_age_s="+
          std::to_string(
            locked_ ? SteadyNow()-last_good_wall_ : -1.0);
      }
      status_pub_->publish(msg);
  }
  // All state transitions below run under mu_. ICP never holds this mutex.
  void Invalidate(const std::string& reason){
    ++epoch_;locked_=false;pending_=false;state_="DEGRADED";reason_=reason;
    ClearBootstrap();query_window_.clear();scan_queue_.clear();last_eval_=-1.e99;
    last_tracking_=-1.e99;last_fusion_stamp_=-1.e99;last_fusion_wall_=-1.e99;
    if(audit_)audit_->Event("INVALIDATED",reason);
    RCLCPP_WARN(
      get_logger(),
      "[RELOC][INVALIDATED] %s | State=DEGRADED",
      reason.c_str());
    PublishStatus();
  }
  void Accept(const Iso& transform,double stamp){
    accepted_map_odom_=transform;locked_=true;pending_=false;state_="LOCALIZED";reason_="ACCEPTED";
    last_good_stamp_=stamp;last_good_wall_=SteadyNow();tracking_failures_=0;
    last_tracking_=-1.e99;last_fusion_stamp_=-1.e99;last_fusion_wall_=-1.e99;
    scan_queue_.clear();
  }
  void CheckHealth(){
    if(!locked_)return;
    if(!InputsFresh())Invalidate("ODOMETRY_STALE");
    else if(tracking_enabled_ &&
            (!Fresh(last_good_stamp_,tracking_timeout_) ||
             SteadyNow()-last_good_wall_>tracking_timeout_)){

      if(!continuous_lio_pose_enable_){
        Invalidate("TRACKING_TIMEOUT");
      }
      else if(state_=="LOCALIZED"){
        state_="TRACKING_HOLD";
        reason_="TRACKING_TIMEOUT";

        if(audit_)
          audit_->Event(
            "LIO_FALLBACK_ENTER",
            "TRACKING_TIMEOUT");

        PublishStatus();
      }
      else if(!FallbackPoseAllowed()){
        Invalidate("TRACKING_TIMEOUT");
      }
    }
  }
  struct Queued {sensor_msgs::msg::PointCloud2::SharedPtr msg; std::chrono::steady_clock::time_point received;};
  void OnOdom(const nav_msgs::msg::Odometry::SharedPtr& msg,bool corrected) {
    try {
      const std::string& expect=corrected?world_frame_:odom_frame_;
      if(msg->header.frame_id!=expect) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,
            "Odometry frame mismatch: received %s but expected %s",msg->header.frame_id.c_str(),expect.c_str()); return;}
      StampedPose s; s.stamp=Stamp(msg->header.stamp);s.ros_stamp=msg->header.stamp;s.T=ReadPose(msg->pose.pose);
      s.header=msg->header.frame_id; s.child=msg->child_frame_id;
      std::lock_guard<std::mutex> lock(mu_);
      auto& q=corrected?world_poses_:odom_poses_;
      if(!q.empty() && s.stamp<q.back().stamp-0.1){
        Invalidate("ODOMETRY_TIME_REWIND");odom_poses_.clear();world_poses_.clear();
      }
      if(s.stamp<=0 || s.child.empty() || (!q.empty() && s.stamp<=q.back().stamp))return;
      q.push_back(s);
      (corrected?world_wall_:raw_wall_)=SteadyNow();
      while(q.size()>400)q.pop_front();
      // Continuous map-to-odom fusion.
      // Supports either odometry callback arrival order.
      CheckHealth();
      if(PoseOutputAllowed()){
        StampedPose raw, world;
        bool matched=false;

        if(corrected){
          world=s;
          matched=FindClosest(
            odom_poses_,s.stamp,raw);
        }else{
          raw=s;
          matched=FindClosest(
            world_poses_,s.stamp,world);
        }

        if(matched && raw.child==world.child &&
           std::abs(raw.stamp-world.stamp)<0.03 && raw.stamp>last_fusion_stamp_){

          const Iso T_world_odom =
              world.T * raw.T.inverse();

          const Iso T_prior_world =
              accepted_map_odom_ *
              T_world_odom.inverse();

          const Iso T_prior_lidar =
              accepted_map_odom_ * raw.T;

          if(T_prior_world.matrix().allFinite() &&
             T_prior_lidar.matrix().allFinite()){

            geometry_msgs::msg::PoseStamped global;
            global.header.frame_id=prior_frame_;
            global.header.stamp=raw.ros_stamp;
            last_fusion_stamp_=raw.stamp;last_fusion_wall_=SteadyNow();

            SetPose(global.pose,T_prior_lidar);
            global_pub_->publish(global);

            // FR_RELOC_GLOBAL_TRAJECTORY_V1
            if(audit_){
              const auto& p = global.pose.position;
              const auto& q = global.pose.orientation;
              const auto& ts = global.header.stamp;

              std::ostringstream row;

              row << ts.sec << '.'
                  << std::setfill('0')
                  << std::setw(9) << ts.nanosec
                  << std::setfill(' ')
                  << std::setprecision(17)
                  << "," << p.x
                  << "," << p.y
                  << "," << p.z
                  << "," << q.x
                  << "," << q.y
                  << "," << q.z
                  << "," << q.w;

              audit_->Add(
                  "global_trajectory.csv",
                  row.str());
              std::ostringstream local_row;
              local_row << ts.sec << '.' << std::setfill('0') << std::setw(9)
                        << ts.nanosec << ',' << AuditPose(raw.T);
              audit_->Add("lio_trajectory.csv",local_row.str());
            }


            if(publish_tf_){
              geometry_msgs::msg::TransformStamped t;
              t.header.frame_id=prior_frame_;
              t.child_frame_id=world_frame_;
              t.header.stamp=raw.ros_stamp;

              SetTransform(
                t.transform,T_prior_world);

              broadcaster_->sendTransform(t);
            }
          }
        }
      }

      cv_.notify_one();
    } catch(const std::exception& e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,"Bad odometry: %s",e.what());}
  }
  static bool FindClosest(const std::deque<StampedPose>& q,double stamp,StampedPose& out) {
    double best=0.03;bool found=false;
    for(auto it=q.rbegin();it!=q.rend();++it){
      const double d=std::abs(it->stamp-stamp);
      if(d<best){best=d;out=*it;found=true;}
      if(it->stamp<stamp-0.1)break;
    }
    return found;
  }
  void OnScan(const sensor_msgs::msg::PointCloud2::SharedPtr& msg){
    if(msg->header.frame_id!=odom_frame_){
      RCLCPP_WARN_THROTTLE(
        get_logger(),*get_clock(),10000,
        "Current scan must be odom frame. Received %s",
        msg->header.frame_id.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mu_);
    if(locked_ && !tracking_enabled_)return;
    if(locked_)scan_queue_.clear(); // latest-only while tracking

    if(scan_queue_.size()>=8)
      scan_queue_.pop_front();

    scan_queue_.push_back({
      msg,std::chrono::steady_clock::now()
    });

    cv_.notify_one();
  }

  void Worker(){
    while(rclcpp::ok()){
      Queued item;StampedPose odom,corrected;std::uint64_t session;
      {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait_for(lock,std::chrono::milliseconds(100),[this]{return stop_||!scan_queue_.empty();});
        if(stop_)break;
        if(scan_queue_.empty())continue;
        item=scan_queue_.front();
        const double ts=Stamp(item.msg->header.stamp);
        if(!FindClosest(odom_poses_,ts,odom)||!FindClosest(world_poses_,ts,corrected)||odom.child!=corrected.child || std::abs(odom.stamp-corrected.stamp)>=0.03){
          if(std::chrono::duration<double>(std::chrono::steady_clock::now()-item.received).count()>1.0){
            scan_queue_.pop_front();RCLCPP_WARN(get_logger(),"Drop unpaired current_scan at %.6f (no same-time odom/corrected odom)",ts);
          }else{cv_.wait_for(lock,std::chrono::milliseconds(40));}
          continue;
        }
        scan_queue_.pop_front();session=epoch_;
      }
      try {ProcessScan(item.msg,odom,corrected,session);}
      catch(const std::exception& e){RCLCPP_ERROR(get_logger(),"Online relocalization processing failed: %s",e.what());}
    }
  }
  CloudPtr LoadPcd(std::size_t idx){

    Require(
      idx<real_history_count_,
      "Virtual descriptor has no historical PCD");

    {std::lock_guard<std::mutex> lock(cache_mu_);auto it=pcd_cache_.find(idx);if(it!=pcd_cache_.end())return it->second;}
    CloudPtr raw(new Cloud);
    if(pcl::io::loadPCDFile<Point>(historical_.at(idx).file.string(),*raw)<0)
       throw std::runtime_error("Cannot load history PCD: "+historical_.at(idx).file.string());
    // The original PCD includes ring/time_offset; XYZ+intensity are sufficient for ICP.
    CloudPtr local=Voxel(raw,static_cast<float>(voxel_));
    std::lock_guard<std::mutex> lock(cache_mu_);
    auto found=pcd_cache_.find(idx);
    if(found!=pcd_cache_.end())return found->second;
    pcd_cache_[idx]=local;cache_fifo_.push_back(idx);
    while(cache_fifo_.size()>120){auto old=cache_fifo_.front();cache_fifo_.pop_front();pcd_cache_.erase(old);}
    return local;
  }
  // FR_RELOC_TARGET_CACHE_V1
  std::vector<std::size_t> cached_target_ids_;
  CloudPtr cached_target_;
  CloudPtr cached_tree_cloud_;

  pcl::search::KdTree<Point>::Ptr cached_target_tree_;


  void InitializeGlobalMapTarget(){

    Require(
      !prior_map_file_.empty(),
      "Global map target requires prior_map_file");

    Cloud raw;

    Require(
      pcl::io::loadPCDFile<Point>(
        prior_map_file_,raw)>=0,
      "Cannot load full prior map: "+prior_map_file_);

    global_target_map_.reset(new Cloud);

    global_target_xy_.reset(
      new pcl::PointCloud<pcl::PointXYZ>);

    global_target_map_->reserve(raw.size());
    global_target_xy_->reserve(raw.size());

    for(const auto& p:raw){

      if(!std::isfinite(p.x) ||
         !std::isfinite(p.y) ||
         !std::isfinite(p.z))
        continue;

      global_target_map_->push_back(p);

      pcl::PointXYZ xy;
      xy.x=p.x;
      xy.y=p.y;
      xy.z=0.0f;

      global_target_xy_->push_back(xy);
    }

    Require(
      global_target_map_->size()>=100,
      "Insufficient global prior map points");

    Require(
      global_target_map_->size()==
      global_target_xy_->size(),
      "Global XY index mismatch");

    global_target_tree_.setInputCloud(
      global_target_xy_);

    RCLCPP_INFO(
      get_logger(),
      "[GLOBAL_MAP_TARGET] Loaded %zu points | %s",
      global_target_map_->size(),
      prior_map_file_.c_str());
  }

  CloudPtr MakeGlobalMapTarget(
      const Eigen::Vector3d& center,
      double radius){

    CloudPtr raw(new Cloud);

    if(!center.allFinite() ||
       !global_target_map_ ||
       global_target_map_->empty())
      return raw;

    pcl::PointXYZ query;

    query.x=static_cast<float>(center.x());
    query.y=static_cast<float>(center.y());
    query.z=0.0f;

    std::vector<int> indices;
    std::vector<float> distances;

    global_target_tree_.radiusSearch(
      query,radius,indices,distances);

    if(indices.size()<100)
      return raw;

    raw->reserve(indices.size());

    for(const int idx:indices)
      raw->push_back(
        global_target_map_->at(idx));

    return Voxel(
      raw,static_cast<float>(voxel_));
  }


  CloudPtr MakeTarget(const Eigen::Vector3d& center,
                      double radius,
                      bool tracking_cache=false){

    if(icp_target_mode_=="global_map"){

      auto target=MakeGlobalMapTarget(center,radius);

      // A different target must rebuild the tracking KD-Tree.
      return target;
    }

    std::vector<std::size_t> ids;

    for(std::size_t i=0;i<real_history_count_;++i){
      const Eigen::Vector3d diff =
        historical_[i].T_map_lidar.translation()-center;

      if(diff.head<2>().norm()<=radius)
        ids.push_back(i);
    }

    if(tracking_cache && cached_target_ &&
       ids==cached_target_ids_){
      return cached_target_;
    }

    CloudPtr raw(new Cloud);
    std::size_t count=0;

    for(const auto i:ids){
      auto pc=LoadPcd(i);
      Cloud tmp;
      pcl::transformPointCloud(*pc,tmp,historical_[i].T_map_lidar.matrix().cast<float>());
      *raw+=tmp;
      ++count;
    }
    if(count<2||raw->size()<100)
      return CloudPtr(new Cloud);

    auto target=Voxel(raw,static_cast<float>(voxel_));

    if(tracking_cache){
      cached_target_ids_=ids;
      cached_target_=target;
    }

    return target;
  }
  Registration Align(const Frame& query,const Iso& seed,const CloudPtr& target,bool tracking=false){
    Registration ans;

    const bool relaxed_icp =
      !tracking &&
      get_parameter("relaxed_initial_test").as_bool();

    if(!target || target->size()<100 || !query.cloud || query.cloud->size()<100){
      ans.diagnostic_reason="INSUFFICIENT_POINTS";
      return ans;
    }
    Eigen::Matrix4f init=seed.matrix().cast<float>();
    if(!tracking){
    pcl::IterativeClosestPoint<Point,Point> coarse;
    coarse.setInputSource(query.cloud);coarse.setInputTarget(target);
    coarse.setMaxCorrespondenceDistance(5.0);coarse.setMaximumIterations(20);
    coarse.setTransformationEpsilon(1.e-8);Cloud coarse_out;
    coarse.align(coarse_out,init);
    if(!coarse.hasConverged()){
      ans.diagnostic_reason="COARSE_NOT_CONVERGED";
      return ans;
    }
    init=coarse.getFinalTransformation();
    }
    pcl::IterativeClosestPoint<Point,Point> fine;
    fine.setInputSource(query.cloud);
    fine.setInputTarget(target);

    if(tracking){
      if(!cached_target_tree_ ||
         cached_tree_cloud_.get()!=target.get()){

        cached_target_tree_.reset(
          new pcl::search::KdTree<Point>());

        cached_target_tree_->setInputCloud(target);
        cached_tree_cloud_=target;
      }

      fine.setSearchMethodTarget(
        cached_target_tree_,true);
    }
    fine.setMaxCorrespondenceDistance(tracking?tracking_corr_:1.0);fine.setMaximumIterations(25);
    fine.setTransformationEpsilon(1.e-8);Cloud fine_out;
    fine.align(fine_out,init);
    if(!fine.hasConverged()){
      ans.diagnostic_reason="FINE_NOT_CONVERGED";
      return ans;
    }
    const Eigen::Matrix4f mat=fine.getFinalTransformation();
    if(!mat.allFinite()){
      ans.diagnostic_reason="NONFINITE_TRANSFORM";
      return ans;
    }
    ans.pose.matrix()=mat.cast<double>();
    ans.correction_m=(ans.pose.translation()-seed.translation()).norm();
    ans.correction_deg=RotDiffDeg(ans.pose,seed);
    ans.fit=fine.getFitnessScore(1.0);
    if(!std::isfinite(ans.fit)){
      ans.diagnostic_reason="NONFINITE_FITNESS";
      return ans;
    }
    if(!relaxed_icp && ans.correction_m>2.5){
      ans.diagnostic_reason="TRANSLATION_LIMIT";
      return ans;
    }
    if(!relaxed_icp && ans.correction_deg>25.){
      ans.diagnostic_reason="ROTATION_LIMIT";
      return ans;
    }
    pcl::search::KdTree<Point>::Ptr overlap_tree;

    if(tracking){
      overlap_tree=cached_target_tree_;
    }else{
      overlap_tree.reset(
        new pcl::search::KdTree<Point>());
      overlap_tree->setInputCloud(target);
    }
    Cloud aligned;pcl::transformPointCloud(*query.cloud,aligned,mat);
    int hit=0;std::vector<int> index(1);std::vector<float> dist(1);
    for(const auto& p:aligned.points){if(overlap_tree->nearestKSearch(p,1,index,dist)>0 && dist[0]<=0.25f)++hit;}
    ans.overlap=aligned.empty()?0.:double(hit)/aligned.size();
    ans.valid=relaxed_icp || ans.overlap>=0.40;
    ans.diagnostic_reason=
      ans.valid ? "PASS_INTERNAL" : "INTERNAL_OVERLAP";
    return ans;
  }
  bool SameCandidate(const Iso& a,const Iso& b,const Iso& reference) const {
    // Compare predicted sensor poses, not map->odom translation: invariant to odom origin.
    const Iso pa=a*reference, pb=b*reference;
    return (pa.translation()-pb.translation()).norm()<candidate_distance_ &&
           RotDiffDeg(pa,pb)<candidate_angle_;
  }
  std::optional<double> DistinctGap(const std::vector<Verified>& ranked,const Iso& reference) const {
    if(ranked.empty())return std::nullopt;
    for(std::size_t i=1;i<ranked.size();++i){
      if(!SameCandidate(ranked.front().T_map_odom,ranked[i].T_map_odom,reference))
        return (ranked[i].median_fit-ranked.front().median_fit)/std::max(1.e-9,ranked[i].median_fit);
    }
    return std::nullopt;
  }
  // Tracking-only adapter. Preserve the existing Align() for initial
  // relocalization and for the original P2P baseline.
  Registration AlignTrackingPlane(const Frame& query,const Iso& seed,const CloudPtr& target){
    Registration ans;
    if(!target || target->size()<100 || !query.cloud || query.cloud->size()<100){
      ans.diagnostic_reason="INSUFFICIENT_POINTS";
      return ans;
    }
    if(!cached_target_tree_ || cached_tree_cloud_.get()!=target.get()){
      cached_target_tree_.reset(new pcl::search::KdTree<Point>());
      cached_target_tree_->setInputCloud(target);
      cached_tree_cloud_=target;
    }
    const bool suppress=tracking_registration_=="p2plane_degenerate";
    if(!fr_tracking::SolvePlane(query.cloud,target,cached_target_tree_,seed,
                                tracking_corr_,suppress,tracking_degen_hard_,
                                tracking_degen_weak_,ans.pose,ans.plane)){
      ans.diagnostic_reason="PLANE_SOLVER_FAILED";
      return ans;
    }
    if(!ans.pose.matrix().allFinite()){
      ans.diagnostic_reason="NONFINITE_TRANSFORM";
      return ans;
    }
    ans.correction_m=(ans.pose.translation()-seed.translation()).norm();
    // Use quaternion angle for the double-precision point-to-plane result.
    ans.correction_deg=Eigen::Quaterniond(ans.pose.rotation()).angularDistance(
        Eigen::Quaterniond(seed.rotation()))*180.0/PI;
    if(ans.correction_m>2.5 || ans.correction_deg>25.0){
      ans.diagnostic_reason="INTERNAL_CORRECTION_LIMIT";
      return ans;
    }
    // Same point-to-point post-registration metrics as the legacy branch:
    // PCL getFitnessScore(1.0) uses squared nearest-neighbor distances <=1.
    // Overlap uses squared distances <=0.25 (0.5 m).
    Cloud aligned;
    pcl::transformPointCloud(*query.cloud,aligned,ans.pose.matrix().cast<float>());
    std::vector<int> index(1);
    std::vector<float> dist(1);
    double sum=0.0;
    std::size_t fit_count=0,hit=0;
    for(const auto& p:aligned.points){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
      if(cached_target_tree_->nearestKSearch(p,1,index,dist)<=0 ||
         !std::isfinite(dist[0]))continue;
      if(dist[0]<=1.0f){sum+=dist[0];++fit_count;}
      if(dist[0]<=0.25f)++hit;
    }
    if(fit_count==0){
      ans.diagnostic_reason="NONFINITE_FITNESS";
      return ans;
    }
    ans.fit=sum/static_cast<double>(fit_count);
    ans.overlap=static_cast<double>(hit)/static_cast<double>(aligned.size());
    ans.valid=std::isfinite(ans.fit) && ans.overlap>=0.40;
    ans.diagnostic_reason=ans.valid?"PASS_INTERNAL":"INTERNAL_OVERLAP";
    return ans;
  }
  bool CurrentJumpAllowed(const Iso& proposed,const Iso& latest,double& meters,double& degrees) const {
    const Iso before=accepted_map_odom_*latest,after=proposed*latest;
    meters=(after.translation()-before.translation()).norm();degrees=RotDiffDeg(after,before);
    return std::isfinite(meters) && std::isfinite(degrees) &&
      meters<=tracking_step_m_ && degrees<=tracking_step_deg_;
  }
  void Track(const Frame& frame,std::uint64_t session){
    Iso prediction;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if(session!=epoch_ || !locked_ || !tracking_enabled_)return;
      if(!Fresh(frame.stamp,input_timeout_) || frame.stamp-last_tracking_<1./tracking_hz_)return;
      last_tracking_=frame.stamp;prediction=accepted_map_odom_*frame.odom;
    }
    const double start=SteadyNow();
    Registration reg;std::string reason="REGISTRATION_FAILED";
    try {
      const auto target=MakeTarget(prediction.translation(),radius_,true);
      if(tracking_registration_=="p2p")
        reg=Align(frame,prediction,target,true);
      else
        reg=AlignTrackingPlane(frame,prediction,target);
      if(reg.valid){
        if(reg.fit>tracking_max_fit_)reason="FITNESS";
        else if(reg.overlap<tracking_overlap_)reason="OVERLAP";
        else if(reg.correction_m>tracking_step_m_ || reg.correction_deg>tracking_step_deg_)reason="CORRECTION_JUMP";
        else reason="PASS";
      }
    }catch(const std::exception& e){reason="REGISTRATION_EXCEPTION";RCLCPP_WARN(get_logger(),"Tracking: %s",e.what());}
    std::lock_guard<std::mutex> lock(mu_);
    if(session!=epoch_ || !locked_)return;
    if(!Fresh(frame.stamp,input_timeout_) || SteadyNow()-start>input_timeout_)reason="STALE_RESULT";
    const Iso proposed=reg.pose*frame.odom.inverse();
    double latest_jump_m=std::numeric_limits<double>::quiet_NaN();
    double latest_jump_deg=std::numeric_limits<double>::quiet_NaN();
    if(reason=="PASS"){
      if(!InputsFresh())reason="ODOMETRY_STALE";
      else if(!CurrentJumpAllowed(proposed,odom_poses_.back().T,latest_jump_m,latest_jump_deg))
        reason="LATEST_POSE_JUMP";
    }
    const bool accepted=reason=="PASS";
    if(accepted){
      accepted_map_odom_=proposed;
      last_good_stamp_=frame.stamp;last_good_wall_=SteadyNow();tracking_failures_=0;
      state_="LOCALIZED";reason_="TRACKING_PASS";
    }else{
      ++tracking_failures_;state_="TRACKING_HOLD";reason_=reason;
      if(tracking_failures_>=failure_limit_ &&
         !FallbackPoseAllowed())
        Invalidate("TRACKING_FAILURE_LIMIT");
    }
    PublishStatus();
    if(audit_)audit_->Add("tracking.csv",AuditNumber(frame.stamp)+","+std::to_string(int(accepted))+","+reason+","+
      AuditNumber(reg.fit)+","+AuditNumber(reg.overlap)+","+AuditNumber(reg.correction_m)+","+
      AuditNumber(reg.correction_deg)+","+AuditNumber(SteadyNow()-start)+","+
      AuditNumber(latest_jump_m)+","+AuditNumber(latest_jump_deg));
    if(audit_){
      std::ostringstream g;
      g<<std::setprecision(17)<<frame.stamp<<','<<tracking_registration_
       <<','<<int(accepted)<<','<<reason<<','<<reg.diagnostic_reason
       <<','<<int(reg.plane.valid)<<','<<reg.plane.iterations
       <<','<<reg.plane.correspondences<<','<<reg.plane.weak_directions
       <<','<<reg.plane.suppressed_directions<<','<<reg.plane.scale_L;
      for(int i=0;i<6;++i)g<<','<<reg.plane.relative_eigenvalues(i);
      for(int i=0;i<6;++i)g<<','<<reg.plane.weakest_direction(i);
      g<<','<<int(reg.plane.stopped_by_increment)
       <<','<<int(reg.plane.stopped_by_fitness)<<','<<AuditPose(prediction)
       <<','<<AuditPose(reg.pose);
      audit_->Add("tracking_geometry.csv",g.str());
    }
    RCLCPP_INFO(
      get_logger(),
      "[TRACK][%03llu] Fit=%.5f | Ov=%5.1f%% | "
      "dP=%.3fm | dR=%.2fdeg | %4.0fms | %s",
      static_cast<unsigned long long>(++tracking_log_counter_),
      reg.fit,
      reg.overlap * 100.0,
      reg.correction_m,
      reg.correction_deg,
      (SteadyNow()-start) * 1000.0,
      reason.c_str());
  }
  std::vector<Hypothesis> MakeHypotheses(const std::deque<Frame>& frames){
    const Frame& middle=frames.at(frames.size()/2);
    struct Match {std::size_t hist;double distance;double ring;double shift;};
    std::map<std::size_t,Match> kept;
    std::set<std::size_t> protected_full_sc;
    const auto add=[&](const Frame& q,std::size_t take,bool by_ring){
      std::vector<Match> matches;matches.reserve(historical_.size());
      for(std::size_t i=0;i<historical_.size();++i){
        const auto& h=historical_[i];
        const double keydist=(h.ring-q.ring).norm();
        matches.push_back({i,std::numeric_limits<double>::infinity(),keydist,0.});
      }
      if(by_ring){
        std::sort(matches.begin(),matches.end(),[](const Match&a,const Match&b){return a.ring<b.ring;});
        if(matches.size()>30)matches.resize(30);
      }
      for(auto& m:matches){
        const auto scmatch=sc_->Compare(historical_[m.hist].descriptor,q.sc);
        if(scmatch.valid){m.distance=scmatch.distance;m.shift=scmatch.yaw_shift_deg*PI/180.;}
      }
      std::sort(matches.begin(),matches.end(),[](const Match&a,const Match&b){return a.distance<b.distance;});
      std::size_t count=0;
      for(const auto& m:matches){
        if(!std::isfinite(m.distance)||count>=take)break;
        const auto prev=kept.find(m.hist);
        if(prev==kept.end()||m.distance<prev->second.distance)kept[m.hist]=m;
        if(&q==&middle && !by_ring && count<5) protected_full_sc.insert(m.hist);
        ++count;
      }
    };
    add(middle,8,false);      // protected full-SC anchors: KF500 would retain H206/H207
    add(middle,5,true);       // protected RingKey30->V3 anchors
    add(frames.front(),3,false);
    add(frames.back(),3,false);
    // Re-score each anchor in CENTER coordinates, independent of query global pose.
    std::vector<Match> center_matches;
    for(const auto& kv:kept){
      auto m=kv.second;
      const auto scmatch=sc_->Compare(historical_[m.hist].descriptor,middle.sc);
      if(!scmatch.valid)continue;
      m.distance=scmatch.distance;m.shift=scmatch.yaw_shift_deg*PI/180.;center_matches.push_back(m);
    }
    std::sort(center_matches.begin(),center_matches.end(),[&](const Match&a,const Match&b){
      const bool ap=protected_full_sc.count(a.hist)>0, bp=protected_full_sc.count(b.hist)>0;
      if(ap!=bp)return ap;
      return a.distance<b.distance;
    });
    std::vector<Hypothesis> hypotheses;
    for(const auto& m:center_matches){
      const auto& h=historical_[m.hist];
      const double hyaw=Yaw(h.T_map_lidar);
      const double angles[]={hyaw,hyaw+PI,hyaw-m.shift,hyaw-m.shift+PI};
      for(int mode=0;mode<4;++mode){
        // Preserve both same- and reverse-direction hypotheses even if SC yaw is biased.
        if(mode>=2 && (std::abs(Wrap(angles[mode]-angles[mode-2]))<candidate_angle_*PI/180.))continue;
        Hypothesis hypo;hypo.history_idx=m.hist;hypo.sc_distance=m.distance;
        hypo.protected_center=(protected_full_sc.count(m.hist)>0 && mode<2);
        hypo.source=(mode==0?"SAME":mode==1?"REVERSE":mode==2?"SC_SHIFT":"SC_SHIFT_REVERSE");
        hypo.T_map_odom=YawAlignment(h.T_map_lidar,middle.odom,angles[mode]);
        bool duplicate=false;
        for(const auto& previous:hypotheses){
          if(SameCandidate(previous.T_map_odom,hypo.T_map_odom,middle.odom)){
            duplicate=true;break;
          }
        }
        if(!duplicate)hypotheses.push_back(hypo);
        if(static_cast<int>(hypotheses.size())>=max_probes_)break;
      }
      if(static_cast<int>(hypotheses.size())>=max_probes_)break;
    }
    return hypotheses;
  }
  static double Median(std::vector<double> v){
    if(v.empty())return std::numeric_limits<double>::infinity();
    std::sort(v.begin(),v.end());return v[v.size()/2];
  }
  Verified Verify(const Hypothesis& hypothesis,const std::deque<Frame>& frames,
                  std::uint64_t attempt,std::size_t candidate_index) {
    Verified r; r.hypothesis=hypothesis;
    std::vector<double> fits,overlaps;std::vector<Iso> mapodom;
    const std::size_t center=frames.size()/2;
    for(std::size_t i=0;i<frames.size();++i){
      Iso initial=hypothesis.T_map_odom*frames[i].odom;
      auto target=MakeTarget(initial.translation(),radius_);
      const auto reg=Align(frames[i],initial,target);
      if(audit_)audit_->Add("registration.csv",std::to_string(attempt)+","+AuditNumber(frames.back().stamp)+","+
        std::to_string(candidate_index)+","+std::to_string(historical_[hypothesis.history_idx].id)+","+
        hypothesis.source+",verify,"+std::to_string(i)+","+AuditNumber(frames[i].stamp)+","+
        std::to_string(int(reg.valid))+","+AuditNumber(reg.fit)+","+AuditNumber(reg.overlap)+","+
        AuditNumber(reg.correction_m)+","+AuditNumber(reg.correction_deg)+","+AuditVec3(initial)+","+AuditVec3(reg.pose));
      if(!reg.valid)break;
      ++r.valid_frames;
      fits.push_back(reg.fit);overlaps.push_back(reg.overlap);
      mapodom.push_back(reg.pose*frames[i].odom.inverse());
    }
    if(r.valid_frames!=frames.size()){
      if(audit_)audit_->Add("verification.csv",std::to_string(attempt)+","+AuditNumber(frames.back().stamp)+","+
        std::to_string(candidate_index)+","+std::to_string(historical_[hypothesis.history_idx].id)+","+
        hypothesis.source+","+std::to_string(r.valid_frames)+","+std::to_string(frames.size())+
        ",nan,nan,nan,nan,nan,nan,nan,0,0");
      return r;
    }
    r.median_fit=Median(fits);
    r.mean_overlap=std::accumulate(overlaps.begin(),overlaps.end(),0.)/overlaps.size();
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(const auto& t:mapodom)mean+=t.translation();
    mean/=mapodom.size();
    double sum_m=0;
    Eigen::Matrix4d A=Eigen::Matrix4d::Zero();
    for(const auto& t:mapodom){
      sum_m+=(t.translation()-mean).squaredNorm();
      Eigen::Quaterniond q(t.rotation());q.normalize();
      A+=q.coeffs()*q.coeffs().transpose();
    }
    r.scatter_m=std::sqrt(sum_m/mapodom.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(A);
    Eigen::Quaterniond mean_q;
    mean_q.coeffs()=solver.eigenvectors().col(3);mean_q.normalize();
    Iso avg=Iso::Identity();avg.linear()=mean_q.toRotationMatrix();
    double sum_a=0;
    for(const auto& t:mapodom){double d=RotDiffDeg(avg,t);sum_a+=d*d;}
    r.scatter_deg=std::sqrt(sum_a/mapodom.size());
    r.T_map_odom=mapodom[center]; // center ICP result, other frames used for verification only
    if(audit_){
      const bool pass=r.median_fit<=max_fit_ && r.mean_overlap>=min_overlap_ &&
        r.scatter_m<=max_scatter_m_ && r.scatter_deg<=max_scatter_deg_;
      audit_->Add("verification.csv",std::to_string(attempt)+","+AuditNumber(frames.back().stamp)+","+
        std::to_string(candidate_index)+","+std::to_string(historical_[hypothesis.history_idx].id)+","+
        hypothesis.source+","+std::to_string(r.valid_frames)+","+std::to_string(frames.size())+","+
        AuditNumber(r.median_fit)+","+AuditNumber(r.mean_overlap)+","+AuditNumber(r.scatter_m)+","+
        AuditNumber(r.scatter_deg)+","+AuditVec3(r.T_map_odom)+",1,"+std::to_string(int(pass)));
    }
    return r;
  }
  void ClearBootstrap() {
    bootstrap_={}; anchors_.clear(); singleton_.reset(); last_stamp_=-1.e99;
    temporal_hypotheses_.clear();
    geometry_msgs::msg::PoseArray empty;
    empty.header.frame_id=prior_frame_;
    empty.header.stamp=get_clock()->now();
    hypotheses_pub_->publish(empty);
  }

  void ProcessScan(const sensor_msgs::msg::PointCloud2::SharedPtr& msg,const StampedPose& odom,
                   const StampedPose& corrected,std::uint64_t session){
    // FR_RELOC_EARLY_TRACK_GATE_V1
    {
      std::lock_guard<std::mutex> lock(mu_);

      if(session != epoch_) return;

      if(locked_){
        const double ts = Stamp(msg->header.stamp);

        if(!tracking_enabled_ ||
           !Fresh(ts, input_timeout_) ||
           ts - last_tracking_ < 1.0 / tracking_hz_)
          return;
      }
    }

    LocalCloud cloud_in_odom;
    pcl::fromROSMsg(*msg,cloud_in_odom);
    if(cloud_in_odom.size()<150)return;
    const Iso to_local=odom.T.inverse();
    LocalCloud::Ptr local(new LocalCloud);
    local->reserve(cloud_in_odom.size());
    CloudPtr xyz(new Cloud); xyz->reserve(cloud_in_odom.size());
    for(const auto& p:cloud_in_odom){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
      Eigen::Vector3d pt=to_local*Eigen::Vector3d(p.x,p.y,p.z);
      if(!pt.allFinite())continue;
      LIDAR_POINT x=p;x.x=static_cast<float>(pt.x());x.y=static_cast<float>(pt.y());x.z=static_cast<float>(pt.z());
      local->push_back(x);
      Point v;v.x=x.x;v.y=x.y;v.z=x.z;v.intensity=x.intensity;xyz->push_back(v);
    }
    Frame frame;frame.stamp=Stamp(msg->header.stamp);frame.ros_stamp=msg->header.stamp;
    frame.odom=odom.T;frame.world=corrected.T;
    frame.cloud=Voxel(xyz,static_cast<float>(voxel_));
    if(frame.cloud->size()<100)return;
    bool tracking=false;
    {std::lock_guard<std::mutex> lock(mu_);if(session!=epoch_)return;tracking=locked_;}
    if(tracking){Track(frame,session);return;}

    // FR_FIXED_HYPOTHESIS_V1_STAGE2
    bool verify_only=false;
    std::size_t fixed_history_idx=historical_.size();

    if(fixed_hypothesis_verification_ &&
       multi_hypothesis_initial_ &&
       multi_hypothesis_scoring_ &&
       multi_geometric_decision_ &&
       !single_scan_eval_ &&
       !get_parameter("relaxed_initial_test").as_bool() &&
       !get_parameter("diagnose_initial_candidates").as_bool()){

      std::lock_guard<std::mutex> lock(mu_);

      if(session!=epoch_ || locked_)return;

      if(!temporal_hypotheses_.empty()){

        const auto& h=temporal_hypotheses_.front();

        const double age=frame.stamp-h.first_stamp;

        if(age<=initial_age_ &&
           frame.stamp>h.last_stamp &&
           h.evaluated_frames<multi_max_frames_ &&
           h.history_idx<historical_.size()){

          verify_only=true;
          fixed_history_idx=h.history_idx;
        }
      }
    }

    if(!verify_only){

      auto descriptor=sc_->MakeDescriptor(local);
      if(!descriptor.valid)return;

      frame.sc=std::move(descriptor);
      frame.ring=frame.sc.matrix.rowwise().mean();
    }

    // Bounded multi-candidate initialization; preserve absolute ICP quality gates.
    // Rank once, verify up to initial_top_k candidates; log every attempted candidate.

    {
      std::lock_guard<std::mutex> lock(mu_);

      if(session != epoch_ || locked_) return;
      if(!Fresh(frame.stamp, initial_age_)) return;

      if(frame.stamp <= last_eval_) return;
      if(frame.stamp - last_eval_ < sample_interval_) return;

      last_eval_ = frame.stamp;
      pending_ = false;
      state_ = "CHECKING_TOPK";
    }

    const double begin = SteadyNow();
    const std::uint64_t attempt = ++attempt_counter_;

    const bool diagnose =
      get_parameter("diagnose_initial_candidates").as_bool();

    if(diagnose && attempt != 1) return;

    // FR_SC_QUERY_EXPORT_V1
    // Debug export only. Disabled unless environment
    // variable FR_SC_QUERY_DIR is provided.
    if(!verify_only){

      const char* export_dir =
        std::getenv("FR_SC_QUERY_DIR");

      if(export_dir && *export_dir){

        try{

          const fs::path dir(export_dir);

          fs::create_directories(dir);
          fs::create_directories(dir/"icp");

          const std::string sid =
            std::to_string(frame.ros_stamp.sec) + "_" +
            std::to_string(frame.ros_stamp.nanosec);

          pcl::PointCloud<pcl::PointXYZ> query_xyz;

          query_xyz.reserve(local->size());

          for(const auto& p:*local){
            query_xyz.push_back(
              pcl::PointXYZ(p.x,p.y,p.z));
          }

          const auto query_path =
            dir/("scan_"+sid+".pcd");

          const auto icp_path =
            dir/"icp"/("scan_"+sid+".pcd");

          if(pcl::io::savePCDFileBinary(
               query_path.string(),query_xyz)<0)
            throw std::runtime_error(
              "SC query export failed");

          if(pcl::io::savePCDFileBinary(
               icp_path.string(),*frame.cloud)<0)
            throw std::runtime_error(
              "ICP query export failed");

          const auto csv_path =
            dir/"query_metadata.csv";

          const bool write_header =
            !fs::exists(csv_path);

          std::ofstream meta(
            csv_path,std::ios::app);

          if(write_header){
            meta << "scan_id,attempt_id,sec,nanosec,"
                    "timestamp,sc_points,icp_points\n";
          }

          meta << std::setprecision(17)
               << sid << ","
               << attempt << ","
               << frame.ros_stamp.sec << ","
               << frame.ros_stamp.nanosec << ","
               << frame.stamp << ","
               << local->size() << ","
               << frame.cloud->size() << "\n";

          meta.close();

          RCLCPP_INFO(
            get_logger(),
            "[SC_QUERY_EXPORT] attempt=%llu "
            "stamp=%.9f sc_points=%zu icp_points=%zu",
            static_cast<unsigned long long>(attempt),
            frame.stamp,
            local->size(),
            frame.cloud->size());

        }catch(const std::exception& e){

          RCLCPP_WARN(
            get_logger(),
            "[SC_QUERY_EXPORT_FAILED] %s",
            e.what());
        }
      }
    }



    // 1. Scan Context: retrieve only the best historical KF.
    struct Ranked {std::size_t idx;double distance,shift;};
    std::vector<Ranked> ranked;
    std::size_t best_idx = verify_only ?
      fixed_history_idx : historical_.size();

    double best_sc =
      std::numeric_limits<double>::infinity();

    if(verify_only && audit_){

      audit_->Event(
        "FIXED_HYPOTHESIS_VERIFY_ONLY",
        "attempt="+std::to_string(attempt)+
        " stamp="+AuditNumber(frame.stamp));
    }


    const std::size_t retrieval_begin =
      sc_database_mode_=="virtual" ?
      real_history_count_ : 0;

    const std::size_t retrieval_end =
      sc_database_mode_=="original" ?
      real_history_count_ : historical_.size();

    for(std::size_t i=retrieval_begin;
        !verify_only && i<retrieval_end;++i){

      const auto match = sc_->Compare(
        historical_[i].descriptor, frame.sc);

      if(match.valid && std::isfinite(match.distance))
        ranked.push_back({i,match.distance,match.yaw_shift_deg*PI/180.});
      if(match.valid &&
         std::isfinite(match.distance) &&
         match.distance < best_sc){

        best_idx = i;
        best_sc = match.distance;

      }
    }

    if(!verify_only && best_idx == historical_.size()){
      std::lock_guard<std::mutex> lock(mu_);
      if(session == epoch_ && !locked_){
        singleton_.reset();
        temporal_hypotheses_.clear();
        state_ = "SEARCHING";
        reason_ = "NO_SC_MATCH";
      }
      return;
    }

    const double sc_elapsed =
      verify_only ? 0.0 : SteadyNow()-begin;
    std::sort(ranked.begin(),ranked.end(),[](const Ranked& a,const Ranked& b){return a.distance<b.distance;});

    if(diagnose){


      // Reference pose reconstructed from the previously
      // accepted cross-session map-to-odom transform.
      Iso ref_map_odom=Iso::Identity();

      ref_map_odom.translation()=Eigen::Vector3d(
        5.10982879455,
        -2.15306264997,
        -0.159103952017);

      ref_map_odom.linear()=NormalizedQ(
        0.0105477814802,
        -0.00163178559485,
        0.999742273257,
        -0.0200366824648).toRotationMatrix();

      const Iso ref_pose=ref_map_odom*frame.odom;

      const auto h15=std::find_if(
        historical_.begin(),historical_.end(),
        [](const Historical& h){return h.id==15;});

      Require(h15!=historical_.end(),"Missing KF15");

      const auto match15=sc_->Compare(
        h15->descriptor,frame.sc);

      Require(match15.valid,"KF15 SC match invalid");

      const Iso sc_seed=YawAlignment(
        h15->T_map_lidar,
        frame.odom,
        Yaw(h15->T_map_lidar)
        -match15.yaw_shift_deg*PI/180.)*frame.odom;

      RCLCPP_INFO(
        get_logger(),"REFERENCE_ODOM | %s",
        AuditPose(frame.odom).c_str());

      RCLCPP_INFO(
        get_logger(),"REFERENCE_POSE | %s",
        AuditPose(ref_pose).c_str());

      std::array<Iso,5> seeds={
        sc_seed,sc_seed,sc_seed,ref_pose,ref_pose
      };

      seeds[1].translation()=ref_pose.translation();
      seeds[2].linear()=ref_pose.linear();

      const char* names[]={
        "A_BASELINE",
        "B_REFERENCE_POSITION",
        "C_REFERENCE_ROTATION",
        "D_REFERENCE_POSE",
        "E_REFERENCE_POSE_NEW_TARGET"
      };

      const auto fixed_target=MakeTarget(
        h15->T_map_lidar.translation(),radius_);

      for(int i=0;i<5;++i){

        const auto target=i==4 ?
          MakeTarget(ref_pose.translation(),radius_) :
          fixed_target;

        const auto reg=Align(frame,seeds[i],target);

        std::string reason=reg.diagnostic_reason;

        if(reg.valid){
          if(reg.fit>max_fit_)reason="FITNESS";
          else if(reg.overlap<min_overlap_)
            reason="OVERLAP";
          else reason="PASS";
        }

        const std::string detail=
          std::string("mode=")+names[i]+
          " seed_pose="+AuditPose(seeds[i])+
          " seed_yaw="+AuditNumber(
            Yaw(seeds[i])*180./PI)+
          " target_points="+std::to_string(target->size())+
          " fit="+AuditNumber(reg.fit)+
          " overlap="+AuditNumber(reg.overlap)+
          " correction_m="+AuditNumber(reg.correction_m)+
          " correction_deg="+AuditNumber(reg.correction_deg)+
          " reason="+reason+
          " result_pose="+AuditPose(reg.pose);

        RCLCPP_INFO(
          get_logger(),"REF_ICP | %s",detail.c_str());

        if(audit_)audit_->Event("REF_ICP",detail);
      }

      if(audit_)audit_->Event(
        "REFERENCE_POSE",AuditPose(ref_pose));

      RCLCPP_WARN(
        get_logger(),"REFERENCE_ICP_FINISHED");

      const std::uint64_t forced_ids[] = {14,15,16};

      for(const auto id : forced_ids){

        const auto hit = std::find_if(
          historical_.begin(),historical_.end(),
          [id](const Historical& h){return h.id==id;});

        if(hit==historical_.end()) continue;

        const std::size_t idx =
          std::distance(historical_.begin(),hit);

        const auto rit = std::find_if(
          ranked.begin(),ranked.end(),
          [idx](const Ranked& r){return r.idx==idx;});

        const bool sc_valid = rit!=ranked.end();

        const int rank = sc_valid ?
          static_cast<int>(
            std::distance(ranked.begin(),rit))+1 : -1;

        const double sc_distance = sc_valid ?
          rit->distance :
          std::numeric_limits<double>::infinity();

        const double shift =
          sc_valid ? rit->shift : 0.0;

        const double hyaw = Yaw(hit->T_map_lidar);

        const double angles[] = {
          hyaw-shift,
          hyaw,
          hyaw+PI,
          hyaw-shift+PI
        };

        const char* modes[] = {
          "SC_YAW",
          "HISTORY_YAW",
          "HISTORY_REVERSE",
          "SC_REVERSE"
        };

        for(int mode=0;mode<4;++mode){

          if(!sc_valid && (mode==0 || mode==3))
            continue;

          const Iso seed =
            YawAlignment(
              hit->T_map_lidar,
              frame.odom,
              angles[mode])*frame.odom;

          const auto target =
            MakeTarget(seed.translation(),radius_);

          const auto reg = Align(frame,seed,target);

          std::string reason = reg.diagnostic_reason;

          if(reg.valid){
            if(reg.fit>max_fit_)
              reason="FITNESS";
            else if(reg.overlap<min_overlap_)
              reason="OVERLAP";
            else
              reason="PASS";
          }

          const std::string detail =
            "kf="+std::to_string(id)+
            " rank="+std::to_string(rank)+
            " sc="+AuditNumber(sc_distance)+
            " mode="+modes[mode]+
            " seed_yaw_deg="+AuditNumber(Yaw(seed)*180./PI)+
            " target_points="+std::to_string(target->size())+
            " fit="+AuditNumber(reg.fit)+
            " overlap="+AuditNumber(reg.overlap)+
            " correction_m="+AuditNumber(reg.correction_m)+
            " correction_deg="+AuditNumber(reg.correction_deg)+
            " reason="+reason+
            " seed_xyz="+AuditVec3(seed)+
            " result_xyz="+AuditVec3(reg.pose);

          RCLCPP_INFO(
            get_logger(),
            "FORCED_ICP | %s",detail.c_str());

          if(audit_)
            audit_->Event("FORCED_ICP",detail);
        }
      }

      RCLCPP_WARN(
        get_logger(),
        "FORCED_ICP_DIAGNOSTIC_FINISHED");

      if(audit_)
        audit_->Event("DIAGNOSTIC_FINISHED",
                      "No localization accepted");

      return;
    }

    const bool relaxed =
      get_parameter("relaxed_initial_test").as_bool();

    Registration reg;Iso seed=Iso::Identity();
    double target_elapsed=0.,icp_elapsed=0.;
    std::vector<Verified> viable;

    struct InitialObservation {
      Registration reg;
      Iso seed;
      std::size_t history_idx;
      double sc_distance;
    };

    std::vector<InitialObservation> observations;
    for(std::size_t rank=0;
        !verify_only &&
        rank<std::min(ranked.size(),
          static_cast<std::size_t>(initial_top_k_));
        ++rank){
      {std::lock_guard<std::mutex> lock(mu_);if(session!=epoch_ || locked_)return;}
      const auto& candidate=ranked[rank];const auto& history=historical_[candidate.idx];
      const Iso guess=YawAlignment(history.T_map_lidar,frame.odom,Yaw(history.T_map_lidar)-candidate.shift)*frame.odom;
      const double t=SteadyNow();auto target=MakeTarget(guess.translation(),radius_);
      target_elapsed+=SteadyNow()-t;
      const double c=SteadyNow();auto match=Align(frame,guess,target);icp_elapsed+=SteadyNow()-c;
      const bool pass=match.valid &&
        (relaxed ||
        (match.fit<=max_fit_ &&
         match.overlap>=min_overlap_));
      if(audit_)audit_->Event("INITIAL_CANDIDATE","attempt="+std::to_string(attempt)+
        " rank="+std::to_string(rank+1)+" kf="+std::to_string(history.id)+
        " source="+std::string(
          candidate.idx<real_history_count_ ?
          "REAL":"VIRTUAL")+
        " seed_pose="+AuditPose(guess)+
        " target_points="+std::to_string(target->size())+
        " icp_reason="+std::string(match.diagnostic_reason)+
        " correction_m="+AuditNumber(match.correction_m)+
        " correction_deg="+AuditNumber(match.correction_deg)+
        " result_pose="+AuditPose(match.pose)+
        " sc="+AuditNumber(candidate.distance)+" valid="+std::to_string(match.valid)+
        " fit="+AuditNumber(match.fit)+" overlap="+AuditNumber(match.overlap)+" pass="+std::to_string(pass));
      if(rank==0 || (pass && (viable.empty() || match.fit<reg.fit))){
        reg=match;seed=guess;best_idx=candidate.idx;best_sc=candidate.distance;
      }
      if(pass){
        Verified v;
        v.T_map_odom=match.pose*frame.odom.inverse();
        v.median_fit=match.fit;
        viable.push_back(v);

        observations.push_back({
          match,guess,candidate.idx,candidate.distance
        });
      }
    }
    std::sort(viable.begin(),viable.end(),[](const Verified&a,const Verified&b){return a.median_fit<b.median_fit;});
    const auto gap=DistinctGap(viable,frame.odom);
    const bool ambiguous=!relaxed && gap && *gap<min_gap_;
    const bool use_multi =
      multi_hypothesis_initial_ &&
      !relaxed && !single_scan_eval_;

    const Historical* hist=&historical_[best_idx];
    const bool quality=reg.valid &&
      (relaxed ||
      (reg.fit<=max_fit_ &&
       reg.overlap>=min_overlap_ &&
       !ambiguous));
    // FR_SINGLE_SCAN_EVAL_V1
    if(single_scan_eval_){
      const std::string eval_reason =
        quality ? "PASS" :
        ambiguous ? "AMBIGUOUS_TOPK" :
        !reg.valid ? "ICP_FAILED" :
        reg.fit > max_fit_ ? "FITNESS" : "OVERLAP";

      std::ostringstream stamp_stream;
      stamp_stream << frame.ros_stamp.sec << "."
                   << std::setfill('0') << std::setw(9)
                   << frame.ros_stamp.nanosec;

      if(audit_){
        audit_->Add(
          "single_scan_results.csv",
          std::to_string(attempt)+","+
          stamp_stream.str()+","+
          std::to_string(hist->id)+","+
          AuditNumber(best_sc)+","+
          std::to_string(int(reg.valid))+","+
          std::to_string(int(quality))+","+
          eval_reason+","+
          AuditNumber(reg.fit)+","+
          AuditNumber(reg.overlap)+","+
          (reg.valid ? AuditPose(reg.pose) :
           std::string("nan,nan,nan,nan,nan,nan,nan")));
      }

      RCLCPP_INFO(
        get_logger(),
        "[SINGLE_SCAN][%04llu] KF=%llu Fit=%.5f Ov=%.2f%% %s",
        static_cast<unsigned long long>(attempt),
        static_cast<unsigned long long>(hist->id),
        reg.fit,
        reg.overlap*100.0,
        eval_reason.c_str());

      return;
    }

    std::vector<TemporalHypothesis> previous_hypotheses;
    std::vector<TemporalHypothesis> next_hypotheses;

    if(use_multi){
      std::lock_guard<std::mutex> lock(mu_);
      if(session!=epoch_ || locked_)return;
      previous_hypotheses=temporal_hypotheses_;
    }

    Iso proposal = reg.pose * frame.odom.inverse();

    std::optional<std::size_t> multi_winner;
    double multi_error_m=std::numeric_limits<double>::quiet_NaN();
    double multi_error_deg=std::numeric_limits<double>::quiet_NaN();


    const bool use_scoring =
      use_multi && multi_hypothesis_scoring_;

    const bool use_v22 =
      use_scoring && multi_geometric_decision_;

    struct ScoredRegistration {
      std::uint64_t hypothesis_id;
      InitialObservation observation;
      double consistency_m;
      double consistency_deg;
    };

    std::vector<ScoredRegistration> scored_registrations;

    // ========================================================
    // FR_RELOC_MULTI_SCORING_V21
    //
    // A fixed initial hypothesis cohort.
    // No uncontrolled candidate insertion.
    // All hypotheses evaluated on the same scan sequence.
    // ========================================================

    if(use_scoring){

      std::string score_reason="WAIT";

      if(!previous_hypotheses.empty()){

        const double age =
          frame.stamp -
          previous_hypotheses.front().first_stamp;

        if(age>initial_age_ ||
           frame.stamp<=previous_hypotheses.front().last_stamp){

          previous_hypotheses.clear();

          if(audit_)
            audit_->Event(
              "MULTI_SCORE_RESET",
              "attempt="+std::to_string(attempt)+
              " reason=WINDOW_EXPIRED");
        }
      }

      // ------------------------------------------------------
      // Stage A: initialize a fixed candidate cohort.
      // ------------------------------------------------------

      if(previous_hypotheses.empty()){

        std::sort(
          observations.begin(),
          observations.end(),
          [](const InitialObservation& a,
             const InitialObservation& b){
            return a.reg.fit<b.reg.fit;
          });

        for(std::size_t j=0;j<observations.size();++j){

          const auto& obs=observations[j];

          TemporalHypothesis h;

          h.T_map_odom=
            obs.reg.pose*frame.odom.inverse();

          h.first_stamp=frame.stamp;
          h.last_stamp=frame.stamp;
          h.history_idx=obs.history_idx;

          h.hypothesis_id=attempt*100+j;

          h.support=1;
          h.misses=0;
          h.evaluated_frames=1;
          h.passed_frames=1;

          h.fitness_sum=obs.reg.fit;
          h.overlap_sum=obs.reg.overlap;

          next_hypotheses.push_back(h);

          if(audit_){
            audit_->Event(
              "MULTI_SCORE_FRAME",
              "attempt="+std::to_string(attempt)+
              " hypothesis="+std::to_string(h.hypothesis_id)+
              " stamp="+AuditNumber(frame.stamp)+
              " kf="+std::to_string(historical_[h.history_idx].id)+
              " frames=1 support=1 misses=0 pass=1"+
              " fit="+AuditNumber(obs.reg.fit)+
              " overlap="+AuditNumber(obs.reg.overlap)+
              " consistency_m=nan consistency_deg=nan"+
              " mean_fit="+AuditNumber(h.fitness_sum)+
              " pose="+AuditPose(obs.reg.pose));
          }
        }

        score_reason="INITIALIZED";
      }

      // ------------------------------------------------------
      // Stage B: verify every existing hypothesis.
      // ------------------------------------------------------

      else{

        for(auto h:previous_hypotheses){

          {
            std::lock_guard<std::mutex> lock(mu_);
            if(session!=epoch_ || locked_)return;
          }

          const Iso prediction =
            h.T_map_odom*frame.odom;

          const double t=SteadyNow();

          auto target=
            MakeTarget(prediction.translation(),radius_);

          target_elapsed+=SteadyNow()-t;

          const double c=SteadyNow();

          const auto probe=
            Align(frame,prediction,target);

          icp_elapsed+=SteadyNow()-c;

          const double dm=
            (prediction.translation()-
             probe.pose.translation()).norm();

          const double dr=
            RotDiffDeg(prediction,probe.pose);

          const bool pass=
            probe.valid &&
            std::isfinite(probe.fit) &&
            probe.fit<=max_fit_ &&
            probe.overlap>=min_overlap_ &&
            std::isfinite(dm) &&
            std::isfinite(dr) &&
            dm<=max_scatter_m_ &&
            dr<=max_scatter_deg_;

          ++h.evaluated_frames;
          h.last_stamp=frame.stamp;

          if(pass){

            h.T_map_odom=
              probe.pose*frame.odom.inverse();

            h.fitness_sum+=probe.fit;
            h.overlap_sum+=probe.overlap;

            if(use_v22){

              scored_registrations.push_back({
                h.hypothesis_id,
                {
                  probe,
                  prediction,
                  h.history_idx,
                  std::numeric_limits<double>::quiet_NaN()
                },
                dm,
                dr
              });
            }

            ++h.passed_frames;
            ++h.support;

            h.misses=0;
          }
          else{

            // Fixed penalty keeps cumulative scores
            // comparable over the same observation window.
            h.fitness_sum+=max_fit_;

            h.support=0;
            ++h.misses;
          }

          const double mean_fit=
            h.fitness_sum/
            static_cast<double>(h.evaluated_frames);

          if(audit_){
            audit_->Event(
              "MULTI_SCORE_FRAME",
              "attempt="+std::to_string(attempt)+
              " hypothesis="+std::to_string(h.hypothesis_id)+
              " stamp="+AuditNumber(frame.stamp)+
              " kf="+std::to_string(historical_[h.history_idx].id)+
              " frames="+std::to_string(h.evaluated_frames)+
              " support="+std::to_string(h.support)+
              " misses="+std::to_string(h.misses)+
              " pass="+std::to_string(pass)+
              " fit="+AuditNumber(probe.fit)+
              " overlap="+AuditNumber(probe.overlap)+
              " consistency_m="+AuditNumber(dm)+
              " consistency_deg="+AuditNumber(dr)+
              " mean_fit="+AuditNumber(mean_fit)+
              " pose="+AuditPose(h.T_map_odom*frame.odom));
          }

          // Only repeated explicit verification failures
          // can remove a hypothesis.
          if(h.misses>=multi_max_misses_){

            if(audit_)
              audit_->Event(
                "MULTI_SCORE_PRUNED",
                "attempt="+std::to_string(attempt)+
                " hypothesis="+std::to_string(h.hypothesis_id)+
                " misses="+std::to_string(h.misses));

            continue;
          }

          next_hypotheses.push_back(h);
        }

        score_reason="VERIFIED";
      }

      // ------------------------------------------------------
      // Stage C: rank cumulative geometric evidence.
      // ------------------------------------------------------

      const auto mean_fit=[](const TemporalHypothesis& h){

        return h.fitness_sum/
          static_cast<double>(
            std::max(1,h.evaluated_frames));
      };

      std::sort(
        next_hypotheses.begin(),
        next_hypotheses.end(),
        [&](const TemporalHypothesis& a,
            const TemporalHypothesis& b){
          return mean_fit(a)<mean_fit(b);
        });

      double score_gap=
        std::numeric_limits<double>::quiet_NaN();

      double best_score=
        std::numeric_limits<double>::quiet_NaN();

      double second_score=
        std::numeric_limits<double>::quiet_NaN();

      if(!next_hypotheses.empty()){

        // FR_FIXED_HYPOTHESIS_V1:
        // Select from eligible hypotheses first.
        auto best_it=next_hypotheses.begin();

        if(use_v22 && fixed_hypothesis_verification_){

          const auto eligible=std::find_if(
            next_hypotheses.begin(),
            next_hypotheses.end(),
            [&](const TemporalHypothesis& h){

              return
                h.evaluated_frames>=multi_min_frames_ &&
                h.support>=multi_min_frames_ &&
                h.misses==0 &&
                std::isfinite(mean_fit(h));

            });

          if(eligible!=next_hypotheses.end())
            best_it=eligible;
        }

        const auto& best=*best_it;

        best_score=mean_fit(best);

        bool distinct_found=false;
        bool unresolved=false;

        for(const auto& h:next_hypotheses){

          if(SameCandidate(
               best.T_map_odom,
               h.T_map_odom,
               frame.odom))
            continue;

          if(!distinct_found){
            second_score=mean_fit(h);
            distinct_found=true;
          }

          if(h.misses>0)
            unresolved=true;
        }

        if(distinct_found){

          score_gap=
            (second_score-best_score)/
            std::max(1.e-9,second_score);
        }

        const bool score_dominant=
          !distinct_found ||
          score_gap>=min_gap_;

        const bool enough_support=
          best.evaluated_frames>=multi_min_frames_ &&
          best.support>=multi_min_frames_ &&
          best.misses==0;

        // ----------------------------------------------------
        // Stage D: require independent current SC + ICP
        // corroboration before accepting the score winner.
        // ----------------------------------------------------

        // V2.2: temporal consistency performs filtering;
        // cumulative geometric cost performs final selection.
        if(use_v22){

          const bool absolute_quality =
            std::isfinite(best_score) &&
            (fixed_hypothesis_verification_ ||
             best_score<=multi_accept_mean_fit_);

          const bool relative_quality =
            fixed_hypothesis_verification_ ||
            !distinct_found ||
            (std::isfinite(score_gap) &&
             score_gap>=multi_accept_gap_);

          if(!enough_support){

            score_reason="WAIT_SUPPORT";
          }
          else if(!absolute_quality){

            score_reason="WAIT_ABSOLUTE_SCORE";
          }
          else if(!relative_quality){

            score_reason="WAIT_SCORE_GAP";
          }
          else{

            score_reason="WAIT_VERIFIED_REGISTRATION";

            for(const auto& current:scored_registrations){

              if(current.hypothesis_id!=best.hypothesis_id)
                continue;

              // Reuse the existing acceptance state machine.
              // Append the actual verified current ICP result.
              observations.push_back(current.observation);

              multi_winner=observations.size()-1;

              multi_error_m=current.consistency_m;
              multi_error_deg=current.consistency_deg;

              score_reason="GEOMETRIC_SCORE_PASS";

              if(audit_){
                audit_->Event(
                  "MULTI_GEOMETRIC_ACCEPT",
                  "attempt="+std::to_string(attempt)+
                  " hypothesis="+
                    std::to_string(best.hypothesis_id)+
                  " kf="+
                    std::to_string(
                      historical_[best.history_idx].id)+
                  " stamp="+AuditNumber(frame.stamp)+
                  " mean_fit="+AuditNumber(best_score)+
                  " gap="+AuditNumber(score_gap)+
                  " consistency_m="+
                    AuditNumber(current.consistency_m)+
                  " consistency_deg="+
                    AuditNumber(current.consistency_deg)+
                  " pose="+
                    AuditPose(current.observation.reg.pose)+
                  " T_map_odom="+
                    AuditPose(best.T_map_odom));
              }

              break;
            }
          }
        }

        // Original V2.1 decision remains unchanged.
        else if(enough_support &&
           score_dominant &&
           !unresolved){

          const Iso verified_pose=
            best.T_map_odom*frame.odom;

          double best_association=
            std::numeric_limits<double>::infinity();

          for(std::size_t j=0;j<observations.size();++j){

            const auto& obs=observations[j];

            const double dm=
              (verified_pose.translation()-
               obs.reg.pose.translation()).norm();

            const double dr=
              RotDiffDeg(verified_pose,obs.reg.pose);

            if(!std::isfinite(dm) ||
               !std::isfinite(dr) ||
               dm>max_scatter_m_ ||
               dr>max_scatter_deg_)
              continue;

            const double association=
              dm/std::max(1.e-9,max_scatter_m_)+
              dr/std::max(1.e-9,max_scatter_deg_);

            if(association<best_association){

              best_association=association;
              multi_winner=j;
              multi_error_m=dm;
              multi_error_deg=dr;
            }
          }

          score_reason=multi_winner ?
            "SCORE_PASS" :
            "WAIT_INDEPENDENT_SUPPORT";
        }
        else if(!enough_support){

          score_reason="WAIT_SUPPORT";
        }
        else if(unresolved){

          score_reason="WAIT_UNRESOLVED_COMPETITOR";
        }
        else{

          score_reason="WAIT_SCORE_GAP";
        }

        if(audit_){
          audit_->Event(
            "MULTI_SCORE_RESULT",
            "attempt="+std::to_string(attempt)+
            " winner_id="+std::to_string(best.hypothesis_id)+
            " frames="+std::to_string(best.evaluated_frames)+
            " support="+std::to_string(best.support)+
            " hypotheses="+std::to_string(next_hypotheses.size())+
            " best_fit="+AuditNumber(best_score)+
            " second_fit="+AuditNumber(second_score)+
            " gap="+AuditNumber(score_gap)+
            " reason="+score_reason);
        }

        RCLCPP_INFO(
          get_logger(),
          "[MULTI_SCORE] frames=%d hypotheses=%zu | "
          "best=%.6f second=%.6f gap=%.3f | %s",
          best.evaluated_frames,
          next_hypotheses.size(),
          best_score,
          second_score,
          score_gap,
          score_reason.c_str());

        // A finite decision window.
        // Never force an ambiguous acceptance.
        if(!multi_winner &&
           best.evaluated_frames>=multi_max_frames_){

          if(audit_)
            audit_->Event(
              "MULTI_SCORE_RESET",
              "attempt="+std::to_string(attempt)+
              " reason=MAX_FRAMES");

          next_hypotheses.clear();
        }
      }
      else{

        if(audit_)
          audit_->Event(
            "MULTI_SCORE_RESET",
            "attempt="+std::to_string(attempt)+
            " reason=NO_VALID_HYPOTHESIS");
      }
    }

    // Keep original V2 available for ablation experiments.
    if(use_multi && !use_scoring){

      // Reinitialize the complete hypothesis set if its
      // original verification window has expired.
      bool expired=false;

      for(const auto& h:previous_hypotheses){
        if(frame.stamp<=h.last_stamp ||
           frame.stamp-h.first_stamp>initial_age_)
          expired=true;
      }

      if(expired)
        previous_hypotheses.clear();

      std::sort(
        observations.begin(),observations.end(),
        [](const InitialObservation& a,
           const InitialObservation& b){
          return a.reg.fit<b.reg.fit;
        });

      std::vector<bool> matched(observations.size(),false);
      std::vector<int> support(observations.size(),1);

      std::vector<double> errors_m(
        observations.size(),
        std::numeric_limits<double>::quiet_NaN());

      std::vector<double> errors_deg(
        observations.size(),
        std::numeric_limits<double>::quiet_NaN());

      const auto consistent =
        [&](const Iso& prediction,
            const Iso& measured,
            double& dm,double& dr){

          dm=(prediction.translation()-
              measured.translation()).norm();

          dr=RotDiffDeg(prediction,measured);

          return std::isfinite(dm) &&
                 std::isfinite(dr) &&
                 dm<=max_scatter_m_ &&
                 dr<=max_scatter_deg_;
        };

      for(auto old:previous_hypotheses){

        {
          std::lock_guard<std::mutex> lock(mu_);
          if(session!=epoch_ || locked_)return;
        }

        const Iso prediction=old.T_map_odom*frame.odom;

        bool found=false;

        // Independently retrieved SC + ICP observations.
        for(std::size_t j=0;j<observations.size();++j){

          double dm=0.,dr=0.;

          if(!consistent(
               prediction,observations[j].reg.pose,dm,dr))
            continue;

          auto h=old;
          h.T_map_odom=
            observations[j].reg.pose*frame.odom.inverse();

          h.last_stamp=frame.stamp;
          h.support=old.misses==0 ? old.support+1 : 1;
          h.misses=0;
          h.history_idx=observations[j].history_idx;

          matched[j]=true;
          found=true;

          next_hypotheses.push_back(h);

          if(h.support>support[j]){
            support[j]=h.support;
            errors_m[j]=dm;
            errors_deg[j]=dr;
          }
        }

        if(found)continue;

        // Missing from SC Top-K does not prove a
        // hypothesis wrong. Verify its predicted pose.
        const double t=SteadyNow();
        auto target=MakeTarget(prediction.translation(),radius_);
        target_elapsed+=SteadyNow()-t;

        const double c=SteadyNow();
        const auto probe=Align(frame,prediction,target);
        icp_elapsed+=SteadyNow()-c;

        double dm=0.,dr=0.;

        const bool pass=
          probe.valid &&
          probe.fit<=max_fit_ &&
          probe.overlap>=min_overlap_ &&
          consistent(prediction,probe.pose,dm,dr);

        if(pass){
          old.T_map_odom=probe.pose*frame.odom.inverse();
          old.support=old.misses==0 ? old.support+1 : 1;
          old.last_stamp=frame.stamp;
          old.misses=0;

          next_hypotheses.push_back(old);
        }
        else{
          // Retain unresolved alternatives.
          // Never eliminate a competitor solely because
          // retrieval or ICP failed once.
          old.support=0;
          ++old.misses;

          next_hypotheses.push_back(old);
        }

        if(audit_){
          audit_->Event(
            "TEMPORAL_PROBE",
            "attempt="+std::to_string(attempt)+
            " kf="+std::to_string(historical_[old.history_idx].id)+
            " pass="+std::to_string(pass)+
            " fit="+AuditNumber(probe.fit)+
            " overlap="+AuditNumber(probe.overlap)+
            " misses="+std::to_string(old.misses)+
            " pose="+AuditPose(probe.pose));
        }
      }

      // Newly discovered candidates start at one observation.
      for(std::size_t j=0;j<observations.size();++j){

        if(matched[j])continue;

        TemporalHypothesis h;
        h.T_map_odom=
          observations[j].reg.pose*frame.odom.inverse();

        h.first_stamp=frame.stamp;
        h.last_stamp=frame.stamp;
        h.history_idx=observations[j].history_idx;

        next_hypotheses.push_back(h);
      }

      // Merge only closely consistent hypotheses.
      // Do not use the wider ambiguity threshold here.
      std::vector<TemporalHypothesis> unique;

      std::sort(
        next_hypotheses.begin(),next_hypotheses.end(),
        [](const TemporalHypothesis& a,
           const TemporalHypothesis& b){
          return a.support>b.support;
        });

      for(const auto& h:next_hypotheses){

        bool duplicate=false;

        for(const auto& u:unique){

          double dm=0.,dr=0.;

          if(consistent(
               u.T_map_odom*frame.odom,
               h.T_map_odom*frame.odom,dm,dr)){
            duplicate=true;
            break;
          }
        }

        if(!duplicate)unique.push_back(h);
      }

      next_hypotheses.swap(unique);

      // Bound computation and memory.
      // Overflow restarts verification, never forces acceptance.
      if(next_hypotheses.size()>
         static_cast<std::size_t>(2*initial_top_k_)){

        next_hypotheses.clear();

        if(audit_)
          audit_->Event(
            "TEMPORAL_RESET","hypothesis_capacity_exceeded");
      }
      else{

        // A winner requires current independent SC + ICP
        // support, temporal consistency, and no distinct
        // unresolved alternative.
        for(std::size_t j=0;j<observations.size();++j){

          if(support[j]<2)continue;

          const Iso current=
            observations[j].reg.pose*frame.odom.inverse();

          bool distinct_alternative=false;

          for(const auto& h:next_hypotheses){

            if(!SameCandidate(
                 current,h.T_map_odom,frame.odom)){

              distinct_alternative=true;
              break;
            }
          }

          if(!distinct_alternative){
            multi_winner=j;
            multi_error_m=errors_m[j];
            multi_error_deg=errors_deg[j];
            break;
          }
        }
      }
    }

    double consistency_m =
      std::numeric_limits<double>::quiet_NaN();

    double consistency_deg =
      std::numeric_limits<double>::quiet_NaN();

    std::string result = "ICP_FAILED";
    bool accepted = false;

    // 5. Compare two independent initialization results.
    {
      std::lock_guard<std::mutex> lock(mu_);

      if(session != epoch_ || locked_) return;

      if(!Fresh(frame.stamp, initial_age_) || !InputsFresh()){
        result = "STALE_INITIAL_RESULT";
        singleton_.reset();
        temporal_hypotheses_.clear();
      }
      else if(use_multi){

        singleton_.reset();
        temporal_hypotheses_=next_hypotheses;

        geometry_msgs::msg::PoseArray arrows;
        arrows.header.frame_id=prior_frame_;
        arrows.header.stamp=frame.ros_stamp;

        for(const auto& h:temporal_hypotheses_){

          geometry_msgs::msg::Pose pose;
          SetPose(pose,h.T_map_odom*frame.odom);
          arrows.poses.push_back(pose);

          if(audit_){
            audit_->Event(
              "TEMPORAL_HYPOTHESIS",
              "attempt="+std::to_string(attempt)+
              " kf="+std::to_string(historical_[h.history_idx].id)+
              " support="+std::to_string(h.support)+
              " misses="+std::to_string(h.misses)+
              " T_map_odom="+AuditPose(h.T_map_odom));
          }
        }

        hypotheses_pub_->publish(arrows);

        if(multi_winner){

          const auto& obs=observations[*multi_winner];

          reg=obs.reg;
          seed=obs.seed;
          best_idx=obs.history_idx;
          best_sc=obs.sc_distance;
          hist=&historical_[best_idx];

          proposal=reg.pose*frame.odom.inverse();

          consistency_m=multi_error_m;
          consistency_deg=multi_error_deg;

          accepted=true;
          result="TWO_FRAME_PASS";

          pending_map_odom_=proposal;
          pending_stamp_=frame.stamp;
          pending_wall_=SteadyNow();
          pending_=true;

          temporal_hypotheses_.clear();
          state_="CANDIDATE";
        }
        else{

          if(next_hypotheses.empty())
            result="WAIT_MULTI_RESTART";
          else if(next_hypotheses.size()>1)
            result="WAIT_MULTI_HYPOTHESIS";
          else
            result="WAIT_SECOND_MATCH";

          state_="SEARCHING";
        }

        if(audit_){
          audit_->Event(
            "MULTI_HYPOTHESIS_RESULT",
            "attempt="+std::to_string(attempt)+
            " observations="+std::to_string(observations.size())+
            " hypotheses="+std::to_string(next_hypotheses.size())+
            " reason="+result);
        }

        RCLCPP_INFO(
          get_logger(),
          "[MULTI_RELOC] observations=%zu hypotheses=%zu | %s",
          observations.size(),
          next_hypotheses.size(),
          result.c_str());
      }
      else if(!quality){
        if(ambiguous) result = "AMBIGUOUS_TOPK";
        else if(!reg.valid) result = "ICP_FAILED";
        else if(reg.fit > max_fit_) result = "FITNESS";
        else result = "OVERLAP";

        singleton_.reset();
      }
      else{
        if(singleton_ &&
           frame.stamp > singleton_->second &&
           frame.stamp - singleton_->second <= initial_age_){

          // Propagate previous estimate to the current frame.
          const Iso previous =
            singleton_->first * frame.odom;

          consistency_m =
            (previous.translation() -
             reg.pose.translation()).norm();

          consistency_deg =
            RotDiffDeg(previous, reg.pose);

          // Require both translation and full rotation consistency, not position alone.
          accepted = relaxed ?
          consistency_m <= 2.0 :
          (consistency_m <= max_scatter_m_ &&
           consistency_deg <= max_scatter_deg_);
        }

        if(accepted){
          result = "TWO_FRAME_PASS";

          pending_map_odom_ = proposal;
          pending_stamp_ = frame.stamp;
          pending_wall_ = SteadyNow();
          pending_ = true;
          singleton_.reset();

          state_ = "CANDIDATE";
        }
        else{
          result = "WAIT_SECOND_MATCH";

          singleton_ = std::make_pair(
            proposal, frame.stamp);

          state_ = "SEARCHING";
        }
      }

      reason_ = result;

      if((!use_multi && !quality) || result == "STALE_INITIAL_RESULT"){
        state_ = "SEARCHING";
      }

      // Publish candidate for RViz diagnostics.
      if(reg.valid){
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = prior_frame_;
        pose.header.stamp = frame.ros_stamp;
        SetPose(pose.pose, reg.pose);
        candidate_pub_->publish(pose);

        Cloud in_prior;
        pcl::transformPointCloud(
          *frame.cloud,
          in_prior,
          reg.pose.matrix().cast<float>());

        sensor_msgs::msg::PointCloud2 aligned;
        pcl::toROSMsg(in_prior, aligned);
        aligned.header.frame_id = prior_frame_;
        aligned.header.stamp = frame.ros_stamp;
        aligned_pub_->publish(aligned);

        geometry_msgs::msg::PoseArray arrows;
        arrows.header = pose.header;
        arrows.poses.push_back(pose.pose);
        if(!use_multi)
          hypotheses_pub_->publish(arrows);
      }

      if(audit_){
        audit_->Add(
          "registration.csv",
          std::to_string(attempt)+","+
          AuditNumber(frame.stamp)+",0,"+
          std::to_string(hist->id)+",SC_TOP1,initial,0,"+
          AuditNumber(frame.stamp)+","+
          std::to_string(int(reg.valid))+","+
          AuditNumber(reg.fit)+","+
          AuditNumber(reg.overlap)+","+
          AuditNumber(reg.correction_m)+","+
          AuditNumber(reg.correction_deg)+","+
          AuditVec3(seed)+","+
          AuditVec3(reg.pose));

        audit_->Event(
          "TOPK_RESULT",
          "id="+std::to_string(attempt)+
          " kf="+std::to_string(hist->id)+
          " reason="+result+
          " fit="+AuditNumber(reg.fit)+
          " overlap="+AuditNumber(reg.overlap)+
          " consistency_m="+AuditNumber(consistency_m)+
          " consistency_deg="+AuditNumber(consistency_deg)+
          " sc_s="+AuditNumber(sc_elapsed)+
          " target_s="+AuditNumber(target_elapsed)+
          " icp_s="+AuditNumber(icp_elapsed)+
          " total_s="+AuditNumber(SteadyNow()-begin));
      }

      if(accepted && relaxed){
        RCLCPP_WARN(
          get_logger(),
          "RELAXED_TEST_PASS | KF%llu | fit=%.5f overlap=%.3f",
          static_cast<unsigned long long>(hist->id),
          reg.fit,reg.overlap);

        if(audit_)audit_->Event(
          "RELAXED_TEST_PASS",
          "kf="+std::to_string(hist->id)+
          " pose="+AuditPose(reg.pose)+
          " T_map_odom="+AuditPose(proposal));
      }

      if(accepted && auto_accept_){
        Accept(proposal, frame.stamp);

        RCLCPP_INFO(
          get_logger(),
          "\n================ RELOCALIZATION SUCCESS ================\n"
          " Attempt              : %llu\n"
          " Matched keyframe     : %llu\n"
          " Fitness              : %.5f m2\n"
          " Overlap              : %.2f%%\n"
          " Translation error    : %.3f m\n"
          " Rotation error       : %.2f deg\n"
          " State                : LOCALIZED\n"
          "========================================================",
          static_cast<unsigned long long>(attempt),
          static_cast<unsigned long long>(hist->id),
          reg.fit,
          reg.overlap * 100.0,
          consistency_m,
          consistency_deg);

        if(audit_){
          audit_->Event(
            "AUTO_ACCEPT",
            "T_map_odom="+AuditPose(accepted_map_odom_));
        }
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "[RELOC][%03llu] KF=%-3llu | SC=%.4f | "
      "Fit=%.5f | Ov=%5.1f%% | %4.0fms | %s",
      static_cast<unsigned long long>(attempt),
      static_cast<unsigned long long>(hist->id),
      best_sc,
      reg.fit,
      reg.overlap * 100.0,
      (SteadyNow()-begin) * 1000.0,
      result.c_str());
  }

  void PublishHistoricalMap(){
    CloudPtr all(new Cloud);
    for(std::size_t i=0;i<real_history_count_;++i){
      auto local=LoadPcd(i);Cloud transformed;
      pcl::transformPointCloud(*local,transformed,historical_[i].T_map_lidar.matrix().cast<float>());
      *all+=transformed;
      if(all->size()>2000000)all=Voxel(all,0.50f); // bound map-visualization RAM
    }
    auto down=Voxel(all,0.50f);
    if(down->size()>500000){CloudPtr reduced(new Cloud);const auto stride=(down->size()+499999)/500000;
      for(std::size_t i=0;i<down->size();i+=stride)reduced->push_back((*down)[i]);
      down=reduced;}
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*down,out);out.header.frame_id=prior_frame_;
    out.header.stamp=get_clock()->now();map_pub_->publish(out);
    RCLCPP_INFO(
      get_logger(),
      "[MAP] Historical cloud published | Frame=%s | Points=%zu",
      prior_frame_.c_str(),down->size());
  }
  std::string db_,prior_frame_,odom_frame_,world_frame_,scan_topic_,odom_topic_,corrected_topic_,audit_dir_;
  std::unique_ptr<AuditLog> audit_;
  std::uint64_t attempt_counter_=0;
  std::uint64_t tracking_log_counter_=0;
  double candidate_distance_=0.65,candidate_angle_=12.;
  bool allow_single_=false;
  bool single_scan_eval_=false;
  int initial_top_k_=5;
  bool tracking_enabled_=false;
  std::string tracking_registration_="p2p";
  double tracking_degen_hard_=0.01,tracking_degen_weak_=0.03;
  double tracking_hz_=0.5,tracking_corr_=0.6,tracking_max_fit_=0.035,tracking_overlap_=0.8;
  double tracking_step_m_=0.4,tracking_step_deg_=5.,tracking_timeout_=10.,input_timeout_=3.,initial_age_=8.;
  int failure_limit_=3,tracking_failures_=0;
  bool continuous_lio_pose_enable_=false;
  double raw_wall_=-1.e99,world_wall_=-1.e99,last_good_wall_=-1.e99,last_good_stamp_=-1.e99;
  double last_tracking_=-1.e99,last_fusion_stamp_=-1.e99,last_fusion_wall_=-1.e99;
  double pending_stamp_=-1.e99,pending_wall_=-1.e99;
  std::string reason_="NOT_INITIALIZED";
  bool publish_tf_=false,auto_accept_=false,stationary_first_=true;
  double stationary_m_=0.08,stationary_deg_=3.,last_stamp_=-1.e99;
  fr_slam_relocalization::BootstrapWindow<Frame> bootstrap_;
  std::vector<Hypothesis> anchors_;
  std::optional<std::pair<Iso,double>> singleton_;

  struct TemporalHypothesis {
    Iso T_map_odom=Iso::Identity();
    double first_stamp=0.;
    double last_stamp=0.;
    int support=1;
    int misses=0;
    std::size_t history_idx=0;

    // V2.1 cumulative evidence.
    std::uint64_t hypothesis_id=0;
    int evaluated_frames=0;
    int passed_frames=0;
    double fitness_sum=0.;
    double overlap_sum=0.;
  };

  bool multi_hypothesis_initial_=false;

  bool multi_hypothesis_scoring_=false;

  bool multi_geometric_decision_=false;
  bool fixed_hypothesis_verification_=false;
  double multi_accept_mean_fit_=0.018;
  double multi_accept_gap_=0.20;
  int multi_min_frames_=2;
  int multi_max_frames_=5;
  int multi_max_misses_=2;
  std::vector<TemporalHypothesis> temporal_hypotheses_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr hypotheses_pub_;
  int history_window_=5,max_probes_=32,verify_top_=6;
  double min_travel_=2.,sample_distance_=0.40,sample_interval_=0.90,attempt_interval_=2.;
  double voxel_=0.30,radius_=5.0,max_fit_=0.035,min_overlap_=0.80,min_gap_=0.25;
  double max_scatter_m_=0.20,max_scatter_deg_=2.0;

  std::vector<Historical> historical_;

  std::size_t real_history_count_=0;

  std::string sc_database_mode_="original";
  std::string virtual_sc_dir_;

  std::string icp_target_mode_="historical";
  std::string prior_map_file_;

  CloudPtr global_target_map_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr global_target_xy_;

  pcl::KdTreeFLANN<pcl::PointXYZ> global_target_tree_;

  std::unique_ptr<ScanContext> sc_;
  std::mutex mu_,cache_mu_;
  std::condition_variable cv_;
  std::deque<StampedPose> odom_poses_,world_poses_;
  std::deque<Queued> scan_queue_;
  std::deque<Frame> query_window_;
  std::unordered_map<std::size_t,CloudPtr> pcd_cache_;
  std::deque<std::size_t> cache_fifo_;
  bool stop_=false,locked_=false,pending_=false;
  std::uint64_t epoch_=0;
  std::string state_="SEARCHING";
  double last_eval_=-1.e99;
  Iso accepted_map_odom_=Iso::Identity(),pending_map_odom_=Iso::Identity();
  std::thread worker_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr raw_odom_sub_,corrected_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr candidate_pub_,global_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_,aligned_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_,accept_srv_,map_srv_;
  rclcpp::TimerBase::SharedPtr heartbeat_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
};

int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<Relocalizer>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    executor.add_node(node);executor.spin();
  }catch(const std::exception& e){
    fprintf(stderr,"FR-RELOC FATAL: %s\n",e.what());
    rclcpp::shutdown();return 2;
  }
  rclcpp::shutdown();return 0;
}
