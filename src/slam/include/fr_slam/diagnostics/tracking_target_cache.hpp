#pragma once
// K1-B experiment only. No change to registration, map geometry or state order.
#include "fr_slam/lidar/lidar_registration.hpp"
#include "fr_slam/mapping/submap.hpp"
#include <chrono>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <tuple>

namespace fr_target_cache {
template<class T> inline bool Bits(const T&a,const T&b){return std::memcmp(&a,&b,sizeof(T))==0;}
template<class M> inline bool Matrix(const M&a,const M&b){
 for(int i=0;i<a.size();++i) if(!Bits(a.data()[i],b.data()[i]))return false;return true;
}
inline bool Clouds(const pcl::PointCloud<LIDAR_POINT>&a,const pcl::PointCloud<LIDAR_POINT>&b){
 if(a.size()!=b.size()||a.width!=b.width||a.height!=b.height||a.is_dense!=b.is_dense||
 a.header.seq!=b.header.seq||a.header.stamp!=b.header.stamp||a.header.frame_id!=b.header.frame_id||
 !Matrix(a.sensor_origin_,b.sensor_origin_)||!Matrix(a.sensor_orientation_.coeffs(),b.sensor_orientation_.coeffs()))return false;
 for(size_t i=0;i<a.size();++i){const auto&x=a[i];const auto&y=b[i];
 if(!Bits(x.x,y.x)||!Bits(x.y,y.y)||!Bits(x.z,y.z)||!Bits(x.intensity,y.intensity)||
 x.ring!=y.ring||!Bits(x.time_offset,y.time_offset)||!Bits(x.data[3],y.data[3]))return false;}
 return true;
}
inline bool Planes(const std::vector<TargetPlane>&a,const std::vector<TargetPlane>&b){
 if(a.size()!=b.size())return false;
 for(size_t i=0;i<a.size();++i)if(a[i].state!=b[i].state||!Matrix(a[i].point,b[i].point)||!Matrix(a[i].normal,b[i].normal))return false;
 return true;
}
class Cache {
 using Clock=std::chrono::steady_clock;
 using Config=std::tuple<int,double,int>;
 bool valid_=false,blocked_=false;
 size_t id_=0,points_=0,valid_planes_=0,invalid_planes_=0;
 uint64_t revision_=0;
 Config config_{};
 pcl::PointCloud<LIDAR_POINT> snapshot_;
 pcl::PointCloud<LIDAR_POINT>::ConstPtr source_;
 std::shared_ptr<pcl::KdTreeFLANN<LIDAR_POINT>> tree_;
 std::vector<TargetPlane> planes_;
 static Config Configuration(const LidarRegistration&r){const auto&c=r.PreparationConfig();return {c.knn,c.max_plane_fit_error,c.min_correspondences};}
 static int Mode(){const char*p=std::getenv("FR_TARGET_CACHE_MODE");return p&&std::strcmp(p,"1")==0?1:p&&std::strcmp(p,"2")==0?2:0;}
 static bool MetadataKnown(const PreparedLidarTarget&t){const char*p=std::getenv("FR_SPATIAL_REF_AGE_V2");return !t.ref_age_metadata && !(p&&std::strcmp(p,"1")==0);}
 static bool Authorized(){const char*p=std::getenv("FR_TARGET_CACHE_GUARD_FILE");if(!p)return false;std::ifstream f(p);std::stringstream s;s<<f.rdbuf();return s.str().rfind("PASS K1B_V1\n",0)==0&&s.str().find("FAIL")==std::string::npos;}
 void Block(){blocked_=true;valid_=false;const char*p=std::getenv("FR_TARGET_CACHE_GUARD_FILE");if(p){std::ofstream f(p,std::ios::app);f<<"FAIL K1B_V1 numeric mismatch\n";}}
 void Remember(const Submap&s,const LidarRegistration&r,const PreparedLidarTarget&t){
  valid_=false;if(!t.ready||!t.cloud||!t.kdtree||!MetadataKnown(t))return;
  snapshot_=*t.cloud;source_=t.cloud;tree_=t.kdtree;planes_=t.planes;
  points_=t.cloud->size();id_=s.id;revision_=s.geometry_revision;config_=Configuration(r);
  valid_planes_=t.valid_planes;invalid_planes_=t.invalid_planes;valid_=true;
 }
 bool Exact(const PreparedLidarTarget&a,const PreparedLidarTarget&b,int knn){
  if(a.ready!=b.ready||a.valid_planes!=b.valid_planes||a.invalid_planes!=b.invalid_planes||!MetadataKnown(a)||!MetadataKnown(b)||
  !a.cloud||!b.cloud||!a.kdtree||!b.kdtree||!Clouds(snapshot_,*b.cloud)||!Planes(a.planes,b.planes))return false;
  std::vector<int> ai(knn),bi(knn);std::vector<float> ad(knn),bd(knn);
  for(const auto&p:b.cloud->points){int an=a.kdtree->nearestKSearch(p,knn,ai,ad);int bn=b.kdtree->nearestKSearch(p,knn,bi,bd);
   if(an!=bn)return false;for(int i=0;i<an;++i)if(ai[i]!=bi[i]||!Bits(ad[i],bd[i]))return false;}
  return true;
 }
 public:
 void Invalidate(){valid_=false;source_.reset();tree_.reset();planes_.clear();snapshot_.clear();}
 bool Prepare(const LidarRegistration&r,const Submap*s,const PreparedLidarTarget&old,
              PreparedLidarTarget&out,double timestamp,size_t kf){
  const auto begin=Clock::now();const int mode=Mode();const char*reason="MODE0";bool candidate=false,hit=false;int verification=-1;double prepare_ms=0;
  if(mode){
   if(blocked_)reason="SHADOW_MISMATCH_BLOCKED";
   else if(!s||!s->cloud_O)reason="NO_SUBMAP";
   else if(!valid_)reason="INVALIDATED";
   else if(s->id!=id_||s->cloud_O!=source_)reason="SUBMAP_SWITCH";
   else if(s->geometry_revision!=revision_)reason="GEOMETRY_REVISION";
   else if(Configuration(r)!=config_)reason="CONFIG_CHANGED";
   else if(s->cloud_O->size()!=points_)reason="POINT_COUNT";
   else if(!old.ready||old.cloud!=source_||old.kdtree!=tree_||old.planes.size()!=points_||old.valid_planes!=valid_planes_||old.invalid_planes!=invalid_planes_)reason="TARGET_REPLACED_OR_INVALID";
   else if(!MetadataKnown(old))reason="METADATA_UNPROVEN";
   else if(!Clouds(snapshot_,*s->cloud_O))reason="MUTABLE_CLOUD_CHANGED";
   else if(!Planes(planes_,old.planes))reason="TARGET_PLANES_CHANGED";
   else {candidate=true;reason="EXACT_INPUT";}
  }
  const double check_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();bool ok;
  if(mode==2&&candidate&&Authorized()){out=old;ok=true;hit=true;}
  else {
   if(mode==2&&candidate)reason="NO_VERIFICATION_AUTHORIZATION";
   const auto t=Clock::now();ok=r.PrepareTarget(s?s->cloud_O:nullptr,out);
   prepare_ms=std::chrono::duration<double,std::milli>(Clock::now()-t).count();
   if(mode==1&&candidate){verification=ok&&Exact(old,out,r.PreparationConfig().knn)?1:0;
    if(!verification){reason="SHADOW_NUMERIC_MISMATCH";Block();}}
  }
  if(!ok||!s||mode==0)Invalidate();
  else if(!hit&&!blocked_)Remember(*s,r,out);
  std::fprintf(stderr,"FR_TARGET_CACHE_V1 | timestamp=%.9f keyframe_id=%zu submap_id=%zu geometry_revision=%llu target_points=%zu cache_mode=%d cache_hit=%d rebuild_required=%d reason=%s verification_pass=%d cache_check_ms=%.6f prepare_ms=%.6f\n",timestamp,kf,s?s->id:0,(unsigned long long)(s?s->geometry_revision:0),s&&s->cloud_O?s->cloud_O->size():0,mode,hit?1:0,hit?0:1,reason,verification,check_ms,prepare_ms);
  return ok;
 }
};
} // namespace fr_target_cache
