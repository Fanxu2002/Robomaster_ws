#pragma once
// FR_DETERMINISM_TRACE_V1: read-only numeric fingerprints, frontend thread only.
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstddef>
#include <algorithm>
#include <vector>
#include <fr_slam/common/point_types.hpp>
#include <fr_slam/lidar/lidar_registration.hpp>
#include <fr_slam/common/lidar_frame.hpp>
#include <fr_slam/frontend/lio_state.hpp>
#include <fr_slam/imu/imu_types.hpp>
namespace fr_det {
struct Hash {
    std::uint64_t v = 14695981039346656037ULL;
    void u(std::uint64_t x) { v ^= x; v *= 1099511628211ULL; v ^= v >> 32; }
    void d(double x) { std::uint64_t b; std::memcpy(&b,&x,8); u(b); }
    void f(float x) { std::uint32_t b; std::memcpy(&b,&x,4); u(b); }
    template<class M> void mat(const M& m) {
        u(m.rows()); u(m.cols());
        for (int r=0;r<m.rows();++r) for(int c=0;c<m.cols();++c) d(m(r,c));
    }
    template<class P> void xyz(const P& p) { f(p.x); f(p.y); f(p.z); }
};
inline std::uint64_t mix(std::uint64_t x) {
    x ^= x >> 30; x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27; x *= 0x94d049bb133111ebULL; return x ^ (x >> 31);
}
struct Context { bool active=false; double stamp=0; std::size_t frame=0, event=0; };
inline Context& ctx() { static thread_local Context c; return c; }
inline bool enabled() { static const bool e=[](){const char* p=std::getenv("FR_DETERMINISM_TRACE"); return p && std::strcmp(p,"1")==0;}(); return e; }
inline bool active() { return ctx().active; }
inline std::size_t limit() { static const std::size_t n=[](){const char* p=std::getenv("FR_DETERMINISM_FRAMES"); return p ? static_cast<std::size_t>(std::strtoull(p,nullptr,10)) : std::size_t(300);}(); return n; }
inline FILE* output() {
    static FILE* fp=[](){const char* p=std::getenv("FR_DETERMINISM_TRACE_FILE");
        if(!p || !*p) {std::fprintf(stderr,"FR_DET ERROR: missing FR_DETERMINISM_TRACE_FILE\n"); std::abort();}
        FILE* f=std::fopen(p,"wx"); if(!f){std::perror(p); std::abort();}
        std::fprintf(f,"frame,timestamp,event,stage,count,hash,unordered_sum,unordered_sum2\n"); return f;}();
    return fp;
}
inline void emit(const char* stage, std::size_t n, const Hash& h, std::uint64_t s=0, std::uint64_t s2=0) {
    if(!active()) return;
    auto& c=ctx();
    if(std::fprintf(output(),"%zu,%.17g,%zu,%s,%zu,%016llx,%016llx,%016llx\n",c.frame,c.stamp,++c.event,stage,n,(unsigned long long)h.v,(unsigned long long)s,(unsigned long long)s2)<0) std::abort();
}
struct FrameScope {
    explicit FrameScope(double t) {
        auto& c=ctx(); if(!enabled()) return; ++c.frame; c.stamp=t; c.event=0; c.active=c.frame<=limit();
        if(c.active) emit("frame_begin",0,Hash{});
    }
    ~FrameScope(){if(active()){emit("frame_end",0,Hash{});if(std::fflush(output())!=0)std::abort();}ctx().active=false;}
};
inline bool detail() {
    if(!active())return false;
    static const double t=[](){const char* p=std::getenv("FR_DETERMINISM_DETAIL_T");return p?std::strtod(p,nullptr):-1.0;}();
    return std::abs(ctx().stamp-t)<1e-5;
}
template<class Ptr> void cloud(const char* name,const Ptr& c,bool timed=false) {
    if(!active())return;
    Hash h; std::uint64_t s=0,s2=0; h.u(bool(c));
    if(c){h.u(c->size());h.u(c->width);h.u(c->height);h.u(c->is_dense);
        for(const auto& p:c->points){Hash q;q.xyz(p);if(timed)q.d(p.time_offset);h.u(q.v);s+=mix(q.v);s2+=mix(q.v^0xa0761d6478bd642fULL);}}
    emit(name,c?c->size():0,h,s,s2);
}
inline void frame(const char* name,const LIDAR_FRAME& f,bool timed=false) {
    if(!active())return; Hash h;h.d(f.scan_start_time);h.d(f.scan_duration);h.u(f.has_point_time);emit("frame_metadata",0,h);cloud(name,f.cloud,timed);
}
inline void imu(const char* name,const std::vector<IMU_DATA>& a){if(!active())return;Hash h;for(const auto& p:a){h.d(p.timestamp);h.mat(p.gyro);h.mat(p.accelerometer);}emit(name,a.size(),h);}
inline void poses(const char* name,const std::vector<IMU_POSE>& a){if(!active())return;Hash h;for(const auto& p:a){h.d(p.timestamp);h.mat(p.Q_WI.coeffs());h.mat(p.P_WI);h.mat(p.V_WI);}emit(name,a.size(),h);}
inline void state(const char* name,const LioState& a){if(!active())return;Hash h;h.d(a.timestamp);h.mat(a.Q_WI.coeffs());h.mat(a.P_WI);h.mat(a.V_WI);h.mat(a.gyro_bias);h.mat(a.accel_bias);h.mat(a.gravity_W);h.mat(a.Q_IL.coeffs());h.mat(a.P_IL);emit(name,1,h);}
template<class M> void matrix(const char* name,const M& m){if(!active())return;Hash h;h.mat(m);emit(name,m.size(),h);}
inline void planes(const char* name,const PreparedLidarTarget& a){if(!active())return;Hash h;h.u(a.ready);h.u(a.valid_planes);h.u(a.invalid_planes);for(const auto& p:a.planes){h.u(static_cast<unsigned>(p.state));if(p.state==TargetPlane::State::Valid){h.mat(p.point);h.mat(p.normal);}}emit(name,a.planes.size(),h);}
inline void target(const char* name,const PreparedLidarTarget* a){if(!active())return;Hash h;h.u(a!=nullptr);emit(name,0,h);if(a){cloud("target_xyz",a->cloud);planes("target_planes",*a);}}
inline void neighbors(Hash& h,int n,const std::vector<int>& ids,const std::vector<float>& dist){h.u(static_cast<std::uint64_t>(n));const int k=std::min(n,static_cast<int>(std::min(ids.size(),dist.size())));for(int j=0;j<k;++j){h.u(static_cast<std::uint64_t>(ids[j]));h.f(dist[j]);}}
// K1-B: complete final state/covariance values, independent of event numbering.
template<class M> inline void export_state(const LioState& a,const M& covariance) {
 if(!active())return;
 static FILE* f=[](){const char*p=std::getenv("FR_K1B_STATE_FILE");if(!p)return static_cast<FILE*>(nullptr);FILE*q=std::fopen(p,"wx");if(!q)std::abort();return q;}();
 if(!f)return;
 std::fprintf(f,"%zu,%.17g",ctx().frame,a.timestamp);
 auto put=[&](double v){std::fprintf(f,",%.17g",v);};
 auto mat=[&](const auto& m){for(int r=0;r<m.rows();++r)for(int c=0;c<m.cols();++c)put(m(r,c));};
 mat(a.Q_WI.coeffs());mat(a.P_WI);mat(a.V_WI);mat(a.gyro_bias);mat(a.accel_bias);mat(a.gravity_W);mat(a.Q_IL.coeffs());mat(a.P_IL);mat(covariance);
 std::fprintf(f,"\n");std::fflush(f);
}
} // namespace fr_det
