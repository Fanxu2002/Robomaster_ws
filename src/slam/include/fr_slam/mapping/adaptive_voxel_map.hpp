#pragma once

// Independent incremental probabilistic planar voxel map for FR-SLAM.
// C++17 + Eigen3 only; no ROS, PCL, or existing frontend dependencies.
// No third-party implementation copied into this file.

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fr_slam {
namespace mapping {

struct AdaptiveVoxelSettings {
    double root_size_m = 1.0;
    int max_depth = 3;
    std::size_t split_after_points = 48;
    std::size_t min_plane_points = 12;
    std::size_t reservoir_points = 192;
    double planarity_ratio_max = 0.025;
    double min_tangent_variance_m2 = 2.0e-4;
    double sensor_noise_std_m = 0.03;
    double sensor_angular_noise_rad = 0.002; // range-angle model (approximate)
    double min_plane_variance_m2 = 1.0e-5;
    double max_abs_residual_m = 0.30;
    double chi2_gate = 9.0;
    double active_radius_m = 30.0;
    std::size_t max_root_voxels = 120000; // 0 means unlimited
    bool query_neighbor_roots = true;
    bool prefer_deepest = false; // deprecated: selection always uses probability density

    // Reference-compatible (VoxelMap 2022) semantics, selected by the
    // separate map_backend=voxelmap_reference. Never changes legacy/adaptive.
    bool reference_mode = false;
    double reference_plane_eigenvalue_m2 = 0.01;
    std::array<int,5> reference_layer_min_points{{5,5,5,5,5}};
    std::size_t reference_max_cov_points_size = 1000;
    std::size_t reference_max_points_size = 1000;
    std::size_t reference_update_batch_size = 5;
    double reference_support_radius_scale = 3.0;
    bool reference_pose_covariance = true;
    double max_plane_extrapolation_m = 0.25;
};

struct PlaneMatch {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Vector3d point_on_plane = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    Eigen::Matrix3d normal_covariance = Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,6,6> plane_covariance = Eigen::Matrix<double,6,6>::Zero();
    double log_probability = -std::numeric_limits<double>::infinity();
    double signed_distance_m = 0.0;
    double plane_offset_m = 0.0;
    double residual_variance_m2 = 0.0;
    double chi2 = std::numeric_limits<double>::infinity();
    std::size_t plane_points = 0;
    int depth = -1;
    double first_observed_time = 0.0;
    double last_observed_time = 0.0;
};

struct VoxelMapMetrics {
    std::size_t root_cells = 0;
    std::size_t all_nodes = 0;
    std::size_t planar_nodes = 0;
    std::uint64_t observed_points = 0;
    std::uint64_t matched_queries = 0;
    std::uint64_t unmatched_queries = 0;
    std::uint64_t evicted_roots = 0;
};

struct VoxelIndex {
    std::int64_t x = 0, y = 0, z = 0;
    bool operator==(const VoxelIndex& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelIndexHash {
    std::size_t operator()(const VoxelIndex& k) const noexcept {
        auto mix = [](std::uint64_t x) {
            x ^= x >> 30; x *= 0xbf58476d1ce4e5b9ULL;
            x ^= x >> 27; x *= 0x94d049bb133111ebULL;
            return x ^ (x >> 31);
        };
        const std::uint64_t a = mix(static_cast<std::uint64_t>(k.x));
        const std::uint64_t b = mix(static_cast<std::uint64_t>(k.y));
        const std::uint64_t c = mix(static_cast<std::uint64_t>(k.z));
        return static_cast<std::size_t>(a ^ (b << 1 | b >> 63) ^ (c << 7 | c >> 57));
    }
};

// Online Welford sample scatter, not the navigation filter's pose covariance.
struct OnlinePlaneStatistics {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    std::uint64_t count = 0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    double first_time = 0.0;
    double last_time = 0.0;
    void Add(const Eigen::Vector3d& x, double time) {
        if (count == 0) first_time = time;
        ++count;
        const Eigen::Vector3d delta = x - mean;
        mean += delta / static_cast<double>(count);
        const Eigen::Vector3d delta2 = x - mean;
        scatter.noalias() += delta * delta2.transpose();
        last_time = time;
    }
    Eigen::Matrix3d Covariance() const {
        if (count > 1) return scatter / static_cast<double>(count - 1);
        return Eigen::Matrix3d::Zero();
    }
};

class AdaptiveVoxelMap {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    explicit AdaptiveVoxelMap(AdaptiveVoxelSettings settings = {}) : settings_(settings) {
        Validate(settings_);
    }
    const AdaptiveVoxelSettings& Settings() const noexcept { return settings_; }
    void Clear() {
        roots_.clear();
        metrics_ = {};
        reference_nodes_ = 0;
        reference_planes_ = 0;
        active_center_ = Eigen::Vector3d::Zero();
    }
    void SetActiveCenter(const Eigen::Vector3d& center_w) {
        if (center_w.allFinite()) active_center_ = center_w;
    }
    void InsertPointWorld(const Eigen::Vector3d& point_w, double time_s,
                          const Eigen::Matrix3d* cov_w = nullptr) {
        if (!point_w.allFinite() || !std::isfinite(time_s)) return;
        const VoxelIndex index = RootIndex(point_w);
        auto& root = roots_[index];
        if (!root) {
            root = std::make_unique<Node>();
            root->origin = Eigen::Vector3d(static_cast<double>(index.x),
                                            static_cast<double>(index.y),
                                            static_cast<double>(index.z)) * settings_.root_size_m;
            root->size = settings_.root_size_m;
        }
        const Eigen::Matrix3d default_cov = Eigen::Matrix3d::Identity() *
            (settings_.sensor_noise_std_m * settings_.sensor_noise_std_m);
        const Eigen::Matrix3d& point_cov = (cov_w && cov_w->allFinite()) ? *cov_w : default_cov;
        if (settings_.reference_mode) {
            if (root->stats.count == 0) ++reference_nodes_;
            InsertNodeReference(*root, point_w, point_cov, time_s, 0);
        } else {
            InsertNode(*root, point_w, point_cov, time_s, 0);
        }
        ++metrics_.observed_points;
    }
    void InsertScanWorld(const std::vector<Eigen::Vector3d>& points_w, double time_s) {
        for (const auto& p : points_w) InsertPointWorld(p, time_s);
        Prune();
    }
    void InsertScanSensor(const std::vector<Eigen::Vector3d>& points_l,
                          const Eigen::Matrix3d& R_wl,
                          const Eigen::Vector3d& t_wl,
                          double time_s) {
        for (const auto& p : points_l) {
            if (p.allFinite()) {
                const Eigen::Matrix3d c=SensorCovarianceWorld(p,R_wl);
                InsertPointWorld(R_wl*p+t_wl,time_s,&c);
            }
        }
        SetActiveCenter(t_wl);
        Prune();
    }
    // PCL-compatible accessor: cloud.points elements expose float x,y,z.
    template<class CloudT>
    void InsertXYZCloud(const CloudT& cloud,
                        const Eigen::Matrix3d& R_wl,
                        const Eigen::Vector3d& t_wl,
                        double time_s) {
        for (const auto& p : cloud.points) {
            const Eigen::Vector3d x(static_cast<double>(p.x),
                                    static_cast<double>(p.y),
                                    static_cast<double>(p.z));
            if (x.allFinite()) {
                const Eigen::Matrix3d c=SensorCovarianceWorld(x,R_wl);
                InsertPointWorld(R_wl*x+t_wl,time_s,&c);
            }
        }
        SetActiveCenter(t_wl);
        Prune();
    }
    // Reference-map insertion: propagate sensor noise + historical 23D
    // filter pose/extrinsic covariance into each WORLD point. This follows
    // the published approximation (historical state covariance as per-point
    // uncertainty) but does not model inter-point/inter-scan correlations.
    template<class CloudT>
    void InsertXYZCloudWithPoseCov(
        const CloudT& cloud, const Eigen::Matrix3d& R_wi,
        const Eigen::Vector3d& t_wi, const Eigen::Matrix3d& R_il,
        const Eigen::Vector3d& t_il,
        const Eigen::Matrix<double,23,23>& P,
        double time_s,
        bool estimate_extrinsic = true) {
        if (!settings_.reference_mode || !settings_.reference_pose_covariance ||
            !P.allFinite()) {
            const Eigen::Matrix3d R_wl=R_wi*R_il;
            InsertXYZCloud(cloud,R_wl,R_wi*t_il+t_wi,time_s);
            return;
        }
        const Eigen::Matrix3d R_wl=R_wi*R_il;
        // Drop the 11 unused state directions once per scan. This avoids
        // multiplying dense 23x23 matrices for every single LiDAR point.
        static constexpr int idx[12]={0,1,2,3,4,5,17,18,19,20,21,22};
        Eigen::Matrix<double,12,12> Ppose;
        for (int i=0;i<12;++i)
            for (int j=0;j<12;++j)
                Ppose(i,j)=0.5*(P(idx[i],idx[j])+P(idx[j],idx[i]));
        // Ieskf::ApplyEstimationMask() uses identity INFORMATION on frozen
        // extrinsic state dimensions (17..22). After posterior inversion this
        // becomes P_ext=I, which is merely a solver placeholder, NOT a
        // 1-rad / 1-m calibration uncertainty. Never propagate it into map
        // point covariance when lio_estimate_extrinsic=false.
        // Include cross-blocks: fixed extrinsics cannot covary with pose.
        if (!estimate_extrinsic) {
            Ppose.block<6,12>(6,0).setZero();
            Ppose.block<12,6>(0,6).setZero();
        }
        for(const auto& point:cloud.points) {
            const Eigen::Vector3d p_l(point.x,point.y,point.z);
            if(!p_l.allFinite()) continue;
            const Eigen::Vector3d q_i=R_il*p_l+t_il;
            const Eigen::Vector3d p_w=R_wi*q_i+t_wi;
            Eigen::Matrix<double,3,12> J=Eigen::Matrix<double,3,12>::Zero();
            J.block<3,3>(0,0)=-R_wi*SkewMatrix(q_i);
            J.block<3,3>(0,3)=Eigen::Matrix3d::Identity();
            J.block<3,3>(0,6)=-R_wl*SkewMatrix(p_l);
            J.block<3,3>(0,9)=R_wi;
            Eigen::Matrix3d cov=SensorCovarianceWorld(p_l,R_wl);
            cov.noalias()+=J*Ppose*J.transpose();
            cov=0.5*(cov+cov.transpose()).eval();
            if (!cov.allFinite()) continue;
            InsertPointWorld(p_w,time_s,&cov);
        }
        SetActiveCenter(R_wi*t_il+t_wi);
        Prune();
    }
    // Returns a world-frame geometric observation; caller must map it to the
    // existing IESKF state ordering / residual sign / measurement Jacobian.
    bool MatchPointWorld(const Eigen::Vector3d& point_w, PlaneMatch* out,
                         const Eigen::Matrix3d* point_cov_w = nullptr) const {
        if (!out || !point_w.allFinite()) return false;
        if (settings_.active_radius_m > 0.0 &&
            (point_w - active_center_).squaredNorm() >
                settings_.active_radius_m * settings_.active_radius_m) {
            ++metrics_.unmatched_queries;
            return false;
        }
        const VoxelIndex here = RootIndex(point_w);
        bool have = false;
        PlaneMatch best;
        if (settings_.reference_mode) {
            // Official association: primary voxel, then ONE neighboring voxel
            // only on a miss, rather than 27 roots for every point/iteration.
            const auto it = roots_.find(here);
            if (it != roots_.end())
                SearchNode(*it->second, point_w, point_cov_w, 0, &have, &best);
            if (!have && it != roots_.end() && settings_.query_neighbor_roots) {
                VoxelIndex neighbor = here;
                Eigen::Vector3d center(
                    (static_cast<double>(here.x)+0.5)*settings_.root_size_m,
                    (static_cast<double>(here.y)+0.5)*settings_.root_size_m,
                    (static_cast<double>(here.z)+0.5)*settings_.root_size_m);
                const double quarter = 0.25*settings_.root_size_m;
                for (int a=0;a<3;++a) {
                    const double delta=point_w[a]-center[a];
                    auto* index = (a==0) ? &neighbor.x : ((a==1) ? &neighbor.y : &neighbor.z);
                    if (delta > quarter) ++(*index);
                    else if (delta < -quarter) --(*index);
                }
                const auto nit = roots_.find(neighbor);
                if (nit!=roots_.end())
                    SearchNode(*nit->second,point_w,point_cov_w,0,&have,&best);
            }
        } else {
        const int search = settings_.query_neighbor_roots ? 1 : 0;
        for (int dx=-search; dx<=search; ++dx) {
            for (int dy=-search; dy<=search; ++dy) {
                for (int dz=-search; dz<=search; ++dz) {
                    const VoxelIndex id{here.x+dx, here.y+dy, here.z+dz};
                    auto it = roots_.find(id);
                    if (it == roots_.end()) continue;
                    SearchNode(*it->second, point_w, point_cov_w, 0, &have, &best);
                }
            }
        }
        }
        if (have) {
            *out = best;
            ++metrics_.matched_queries;
        } else ++metrics_.unmatched_queries;
        return have;
    }
    bool MatchPointSensor(const Eigen::Vector3d& point_l,
                          const Eigen::Matrix3d& R_wl,
                          const Eigen::Vector3d& t_wl,
                          PlaneMatch* out,
                          const Eigen::Matrix3d* point_cov_w = nullptr) const {
        return MatchPointWorld(R_wl * point_l + t_wl, out, point_cov_w);
    }
    void Prune() {
        if (settings_.max_root_voxels == 0 ||
            roots_.size() <= settings_.max_root_voxels) return;
        // Prefer evicting older roots outside the active radius. Historical
        // roots inside the budget are retained indefinitely for revisit.
        struct Candidate { VoxelIndex id; bool outside; double last; };
        std::vector<Candidate> candidates;
        candidates.reserve(roots_.size());
        const double r2 = settings_.active_radius_m * settings_.active_radius_m;
        for (const auto& kv : roots_) {
            const Node& n = *kv.second;
            const Eigen::Vector3d c = n.origin + Eigen::Vector3d::Constant(n.size*0.5);
            const bool outside = settings_.active_radius_m > 0.0 &&
                                 (c - active_center_).squaredNorm() > r2;
            candidates.push_back({kv.first, outside, n.stats.last_time});
        }
        const std::size_t remove_n = roots_.size() - settings_.max_root_voxels;
        if (remove_n < candidates.size()) {
            std::nth_element(candidates.begin(), candidates.begin()+remove_n,
                             candidates.end(),
                             [](const Candidate& a, const Candidate& b) {
                                if (a.outside != b.outside) return a.outside > b.outside;
                                return a.last < b.last;
                             });
        }
        for (std::size_t i=0; i<remove_n; ++i) {
            if (settings_.reference_mode) {
                const auto it=roots_.find(candidates[i].id);
                if (it!=roots_.end()) RemoveReferenceCounters(*it->second);
            }
            roots_.erase(candidates[i].id);
        }
        metrics_.evicted_roots += remove_n;
    }
    VoxelMapMetrics Metrics() const {
        VoxelMapMetrics result = metrics_;
        result.root_cells = roots_.size();
        if (settings_.reference_mode) {
            // O(1) diagnostics; never fit planes during a diagnostic read.
            result.all_nodes = reference_nodes_;
            result.planar_nodes = reference_planes_;
        } else {
            for (const auto& r : roots_) CountNodes(*r.second, &result);
        }
        return result;
    }
private:
    struct Node {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d origin = Eigen::Vector3d::Zero();
        double size = 0.0;
        OnlinePlaneStatistics stats;
        struct Sample {
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW
            Eigen::Vector3d point;
            Eigen::Matrix3d cov = Eigen::Matrix3d::Identity();
            double time = 0.0;
        };
        std::vector<Sample, Eigen::aligned_allocator<Sample>> reservoir;
        std::array<std::unique_ptr<Node>, 8> children;
        bool split = false;
        mutable bool dirty = true;
        mutable bool planar = false;
        mutable Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        mutable Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero();
        mutable Eigen::Matrix3d normal_cov = Eigen::Matrix3d::Zero();
        mutable Eigen::Matrix<double,6,6> plane_cov = Eigen::Matrix<double,6,6>::Zero();
        // VoxelMap-reference lifecycle; old adaptive path never uses these.
        bool reference_initialized = false;
        bool reference_geometry_frozen = false;
        bool reference_covariance_frozen = false;
        std::size_t reference_since_update = 0;
        double reference_radius = 0.0;
        bool reference_covariance_valid = false;
    };
    using Roots = std::unordered_map<VoxelIndex, std::unique_ptr<Node>, VoxelIndexHash>;
    static void Validate(const AdaptiveVoxelSettings& s) {
        if (!std::isfinite(s.root_size_m) || s.root_size_m <= 0.0 ||
            s.max_depth < 0 || s.max_depth > 12 ||
            s.min_plane_points < 3 ||
            s.split_after_points < s.min_plane_points ||
            s.reservoir_points < s.split_after_points ||
            s.reservoir_points > 200000 ||
            !std::isfinite(s.reference_plane_eigenvalue_m2) ||
            s.reference_plane_eigenvalue_m2 <= 0.0 ||
            s.reference_max_cov_points_size < 3 ||
            s.reference_max_points_size < s.reference_max_cov_points_size ||
            s.reference_update_batch_size < 1 ||
            !std::isfinite(s.reference_support_radius_scale) ||
            s.reference_support_radius_scale <= 0.0 ||
            !std::isfinite(s.planarity_ratio_max) || s.planarity_ratio_max <= 0.0 ||
            !std::isfinite(s.sensor_noise_std_m) || s.sensor_noise_std_m <= 0.0 ||
            !std::isfinite(s.sensor_angular_noise_rad) || s.sensor_angular_noise_rad<=0.0 ||
            !std::isfinite(s.min_plane_variance_m2) || s.min_plane_variance_m2 <= 0.0 ||
            !std::isfinite(s.max_abs_residual_m) || s.max_abs_residual_m <= 0.0 ||
            !std::isfinite(s.chi2_gate) || s.chi2_gate <= 0.0 ||
            !std::isfinite(s.active_radius_m) || s.active_radius_m < 0.0 ||
            !std::isfinite(s.max_plane_extrapolation_m) ||
            s.max_plane_extrapolation_m < 0.0) {
            throw std::invalid_argument("Invalid AdaptiveVoxelSettings");
        }
    }
    static Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d& p) {
        Eigen::Matrix3d A;
        A << 0,-p.z(),p.y(), p.z(),0,-p.x(),-p.y(),p.x(),0;
        return A;
    }
    static std::uint64_t Mix64(std::uint64_t x) {
        x ^= x >> 30; x *= 0xbf58476d1ce4e5b9ULL;
        x ^= x >> 27; x *= 0x94d049bb133111ebULL;
        return x ^ (x >> 31);
    }
    Eigen::Matrix3d SensorCovarianceWorld(const Eigen::Vector3d& p_l,
                                          const Eigen::Matrix3d& R_wl) const {
        const double r=std::max(1.e-3,p_l.norm());
        const Eigen::Vector3d u=p_l/r;
        const Eigen::Matrix3d uu=u*u.transpose();
        const double sr2=settings_.sensor_noise_std_m*settings_.sensor_noise_std_m;
        const double sa2=std::pow(r*settings_.sensor_angular_noise_rad,2);
        const Eigen::Matrix3d c=sr2*uu+sa2*(Eigen::Matrix3d::Identity()-uu);
        return R_wl*c*R_wl.transpose();
    }
    VoxelIndex RootIndex(const Eigen::Vector3d& p) const {
        const Eigen::Vector3d index = (p / settings_.root_size_m).array().floor();
        return {static_cast<std::int64_t>(index.x()),
                static_cast<std::int64_t>(index.y()),
                static_cast<std::int64_t>(index.z())};
    }
    static int ChildIndex(const Node& n, const Eigen::Vector3d& p) {
        const Eigen::Vector3d m = n.origin + Eigen::Vector3d::Constant(0.5*n.size);
        return (p.x() >= m.x() ? 1 : 0) |
               (p.y() >= m.y() ? 2 : 0) |
               (p.z() >= m.z() ? 4 : 0);
    }
    static Node& Child(Node& n, int id) {
        if (!n.children[static_cast<std::size_t>(id)]) {
            auto c = std::make_unique<Node>();
            c->size = 0.5*n.size;
            c->origin = n.origin + c->size * Eigen::Vector3d(
                (id & 1) ? 1.0 : 0.0,
                (id & 2) ? 1.0 : 0.0,
                (id & 4) ? 1.0 : 0.0);
            n.children[static_cast<std::size_t>(id)] = std::move(c);
        }
        return *n.children[static_cast<std::size_t>(id)];
    }
    int ReferenceLayerThreshold(int depth) const {
        const int i=std::min(depth,4);
        return std::max(3,settings_.reference_layer_min_points[static_cast<std::size_t>(i)]);
    }
    void SetReferencePlanar(Node& n, bool planar) {
        if (n.planar == planar) return;
        if (planar) ++reference_planes_;
        else if (reference_planes_ > 0) --reference_planes_;
        n.planar=planar;
    }
    void RemoveReferenceCounters(const Node& n) {
        if (reference_nodes_ > 0) --reference_nodes_;
        if (n.planar && reference_planes_ > 0) --reference_planes_;
        for(const auto& c:n.children) if(c) RemoveReferenceCounters(*c);
    }
    // Computes exactly the *first-order per-point covariance propagation*
    // from VoxelMap's PCA eigenvector Jacobian, including center-normal cross
    // blocks. It uses ALL retained points while covariance updates are on;
    // after the configured cap, covariance is frozen, as in the reference.
    // It does NOT model correlations between points from the same scan.
    void RefreshReferencePlane(Node& n) {
        n.reference_since_update=0;
        if (n.stats.count < 3) return;
        const Eigen::Matrix3d c=0.5*(n.stats.Covariance()+n.stats.Covariance().transpose());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(c);
        if (es.info()!=Eigen::Success) { SetReferencePlanar(n,false); return; }
        const auto eigenvalues=es.eigenvalues().cwiseMax(0.0).eval();
        n.eigenvalues=eigenvalues;
        n.reference_radius=std::sqrt(eigenvalues(2));
        if (eigenvalues(0)>=settings_.reference_plane_eigenvalue_m2 ||
            eigenvalues(1)<=1.e-10) {
            SetReferencePlanar(n,false);
            return;
        }
        const Eigen::Vector3d normal=es.eigenvectors().col(0);
        Eigen::Matrix<double,6,6> pc=n.plane_cov;
        if (!n.reference_covariance_frozen &&
            n.reservoir.size()==n.stats.count &&
            n.reservoir.size()>=3) {
            pc.setZero();
            const double N=static_cast<double>(n.reservoir.size());
            for(const auto& sample:n.reservoir) {
                const Eigen::Vector3d d=sample.point-n.stats.mean;
                Eigen::Matrix3d Jn=Eigen::Matrix3d::Zero();
                for(int axis=1;axis<3;++axis) {
                    const Eigen::Vector3d vk=es.eigenvectors().col(axis);
                    const double gap=eigenvalues(0)-eigenvalues(axis);
                    if (std::abs(gap) < 1.e-10) continue;
                    const Eigen::RowVector3d f=(
                        vk.dot(d)*normal.transpose()+
                        normal.dot(d)*vk.transpose())/(N*gap);
                    Jn.noalias()+=vk*f;
                }
                Eigen::Matrix<double,6,3> J=Eigen::Matrix<double,6,3>::Zero();
                J.topRows<3>()=Jn;
                J.bottomRows<3>()=Eigen::Matrix3d::Identity()/N;
                pc.noalias()+=J*sample.cov*J.transpose();
            }
            pc=0.5*(pc+pc.transpose()).eval();
            if (pc.allFinite()) n.reference_covariance_valid=true;
        }
        // The reference normal is deterministic under sign convention.
        const Eigen::Vector3d oriented=normal.z() < 0.0 ? -normal : normal;
        if(n.reference_covariance_valid &&
            (n.reference_covariance_frozen ? oriented.dot(n.normal)<0.0 : oriented.dot(normal)<0.0)) {
            // Both covariance cross-blocks must flip with normal sign.
            pc.topRightCorner<3,3>() *= -1;
            pc.bottomLeftCorner<3,3>() *= -1;
        }
        if (!pc.allFinite()) {SetReferencePlanar(n,false);return;}
        n.normal=oriented;
        if (n.reference_covariance_valid) {
            n.plane_cov=pc;
            n.normal_cov=pc.topLeftCorner<3,3>();
        }
        SetReferencePlanar(n, n.reference_covariance_valid);
    }
    void InsertNodeReference(Node& n, const Eigen::Vector3d& p,
                             const Eigen::Matrix3d& cov,double t,int depth) {
        if (n.split) {
            n.stats.Add(p,t); // last_observed_time for root eviction only
            const int id=ChildIndex(n,p);
            if(!n.children[static_cast<std::size_t>(id)]) ++reference_nodes_;
            InsertNodeReference(Child(n,id),p,cov,t,depth+1);
            return;
        }
        if (n.reference_geometry_frozen) return;
        n.stats.Add(p,t);
        if (!n.reference_covariance_frozen)
            n.reservoir.push_back({p,cov,t});
        ++n.reference_since_update;
        if (!n.reference_initialized) {
            if (n.stats.count <= static_cast<std::uint64_t>(ReferenceLayerThreshold(depth)))return;
            n.reference_initialized=true;
            RefreshReferencePlane(n);
            if(!n.planar && depth<settings_.max_depth) {
                n.split=true;
                const auto replay=std::move(n.reservoir);
                n.reservoir.clear();
                for (const auto& sample:replay) {
                    const int id=ChildIndex(n,sample.point);
                    if(!n.children[static_cast<std::size_t>(id)]) ++reference_nodes_;
                    InsertNodeReference(Child(n,id),sample.point,sample.cov,sample.time,depth+1);
                }
            }
        } else if (n.reference_since_update > settings_.reference_update_batch_size) {
            RefreshReferencePlane(n);
            // If max-depth leaf is non-planar, keep updating; if a previously
            // planar cell becomes non-planar, allow it to split to next layer.
            if (!n.planar && depth<settings_.max_depth &&
                !n.reference_covariance_frozen) {
                n.split=true;
                const auto replay=std::move(n.reservoir);
                n.reservoir.clear();
                for(const auto& sample:replay) {
                    const int id=ChildIndex(n,sample.point);
                    if(!n.children[static_cast<std::size_t>(id)]) ++reference_nodes_;
                    InsertNodeReference(Child(n,id),sample.point,sample.cov,sample.time,depth+1);
                }
            }
        }
        if (n.split) return;
        if (!n.reference_covariance_frozen &&
            n.stats.count>=settings_.reference_max_cov_points_size) {
            // Ensure one final first-order covariance before releasing points.
            RefreshReferencePlane(n);
            n.reference_covariance_frozen=true;
            std::vector<typename Node::Sample,Eigen::aligned_allocator<typename Node::Sample>>().swap(n.reservoir);
        }
        if (n.stats.count>=settings_.reference_max_points_size) {
            if (n.reference_since_update) RefreshReferencePlane(n);
            n.reference_geometry_frozen=true;
            std::vector<typename Node::Sample,Eigen::aligned_allocator<typename Node::Sample>>().swap(n.reservoir);
        }
    }
    void UpdateStats(Node& node, const Eigen::Vector3d& p,
                     const Eigen::Matrix3d& cov, double t) {
        node.stats.Add(p, t);
        node.dirty = true;
        if (node.split) return;
        if (node.reservoir.size() < settings_.reservoir_points) {
            node.reservoir.push_back({p, cov, t});
        } else {
            // Deterministic reservoir sampling; cap memory without discarding
            // the exact Welford statistics in the node.
            const std::uint64_t j = Mix64(node.stats.count) % node.stats.count;
            if (j < settings_.reservoir_points)
                node.reservoir[static_cast<std::size_t>(j)] = {p, cov, t};
        }
    }
    void InsertNode(Node& node, const Eigen::Vector3d& p,
                    const Eigen::Matrix3d& cov, double t, int depth) {
        UpdateStats(node, p, cov, t);
        if (node.split) {
            InsertNode(Child(node, ChildIndex(node, p)), p, cov, t, depth+1);
            return;
        }
        if (depth >= settings_.max_depth ||
            node.stats.count < settings_.split_after_points ||
            (node.stats.count != settings_.split_after_points && node.stats.count % 16 != 0)) return;
        ComputePlane(node);
        if (node.planar) return;
        node.split = true;
        const auto replay = std::move(node.reservoir);
        node.reservoir.clear();
        // Child statistics reconstructed from bounded reservoir; parent stats
        // always remain exact for all observations.
        for (const auto& old : replay) {
            Node& child = Child(node, ChildIndex(node, old.point));
            InsertNode(child, old.point, old.cov, old.time, depth+1);
        }
    }
    void ComputePlane(const Node& n) const {
        if (!n.dirty) return;
        n.dirty = false;
        n.planar = false;
        n.normal_cov.setZero();
        n.plane_cov.setZero();
        if (n.stats.count < settings_.min_plane_points) return;
        const Eigen::Matrix3d cov = 0.5 * (n.stats.Covariance() + n.stats.Covariance().transpose());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info() != Eigen::Success) return;
        n.eigenvalues = eig.eigenvalues().cwiseMax(0.0);
        if (n.eigenvalues(1) < settings_.min_tangent_variance_m2) return;
        const double total = n.eigenvalues.sum();
        if (total <= 1.e-12 || n.eigenvalues(0) / total > settings_.planarity_ratio_max) return;
        n.normal = eig.eigenvectors().col(0);
        if (!n.normal.allFinite()) return;
        if (n.normal.z() < 0.0) n.normal = -n.normal; // deterministic sign only
        // First-order perturbation of PCA plane parameters (normal + centroid).
        // Covariance of historical samples is propagated through eigenvector
        // Jacobians. Reservoir truncation and shared pose errors mean this is
        // an approximation, NOT an exact full-history Bayesian covariance.
        const double N=static_cast<double>(n.reservoir.size());
        if (N<3.0) return;
        const Eigen::Vector3d v0=n.normal;
        for (const auto& sample:n.reservoir) {
            const Eigen::Vector3d u=sample.point-n.stats.mean;
            Eigen::Matrix3d Jn=Eigen::Matrix3d::Zero();
            for (int axis=1;axis<=2;++axis) {
                const Eigen::Vector3d vk=eig.eigenvectors().col(axis);
                const double gap=std::max(1.e-9,n.eigenvalues(axis)-n.eigenvalues(0));
                const Eigen::RowVector3d row=
                    (vk.dot(u)*v0.transpose()+v0.dot(u)*vk.transpose())/(N*gap);
                Jn.noalias()-=vk*row;
            }
            Eigen::Matrix<double,6,3> J=Eigen::Matrix<double,6,3>::Zero();
            J.topRows<3>()=Jn;
            J.bottomRows<3>()=Eigen::Matrix3d::Identity()/N;
            n.plane_cov.noalias()+=J*sample.cov*J.transpose();
        }
        n.plane_cov=0.5*(n.plane_cov+n.plane_cov.transpose());
        if (!n.plane_cov.allFinite()) return;
        n.normal_cov=n.plane_cov.topLeftCorner<3,3>();
        n.planar = true;
    }
    void TryCandidate(const Node& n, const Eigen::Vector3d& p,
                      const Eigen::Matrix3d* point_cov_w, int depth,
                      bool* found, PlaneMatch* best) const {
        if (!settings_.reference_mode) ComputePlane(n);
        if (!n.planar) return;
        if (settings_.reference_mode) {
            // Official VoxelMap support: 3 * sqrt(max PCA eigenvalue).
            const Eigen::Vector3d delta=p-n.stats.mean;
            const double residual=n.normal.dot(delta);
            const Eigen::Vector3d tangent=delta-residual*n.normal;
            if (tangent.norm()>settings_.reference_support_radius_scale*n.reference_radius)
                return;
            Eigen::Matrix<double,1,6> Jpi;
            Jpi << delta.transpose(), -n.normal.transpose();
            double var=(Jpi*n.plane_cov*Jpi.transpose())(0,0);
            if (point_cov_w) {
                if(!point_cov_w->allFinite())return;
                var+=n.normal.dot((*point_cov_w)*n.normal);
            } else var+=settings_.sensor_noise_std_m*settings_.sensor_noise_std_m;
            var=std::max(var,settings_.min_plane_variance_m2);
            if (!std::isfinite(var)||var<=0.0)return;
            const double chi2=residual*residual/var;
            if (chi2>settings_.chi2_gate)return;
            // Published association uses the probabilistic (3-sigma) gate;
            // the FR-SLAM measurement layer still has its own hard safety gate.
            const double score=-0.5*chi2-0.5*std::log(var);
            if (*found && score<=best->log_probability)return;
            *found=true;
            best->point_on_plane=n.stats.mean;
            best->normal=n.normal;
            best->normal_covariance=n.normal_cov;
            best->plane_covariance=n.plane_cov;
            best->log_probability=score;
            best->signed_distance_m=residual;
            best->plane_offset_m=-n.normal.dot(n.stats.mean);
            best->residual_variance_m2=var;
            best->chi2=chi2;
            best->plane_points=static_cast<std::size_t>(n.stats.count);
            best->depth=depth;
            best->first_observed_time=n.stats.first_time;
            best->last_observed_time=n.stats.last_time;
            return;
        }
        // Limit support extrapolation across empty space / adjacent cells.
        const double ext = settings_.max_plane_extrapolation_m;
        const Eigen::Vector3d lo = n.origin.array() - ext;
        const Eigen::Vector3d hi = n.origin.array() + n.size + ext;
        if ((p.array() < lo.array()).any() || (p.array() > hi.array()).any()) return;
        const double residual = n.normal.dot(p - n.stats.mean);
        if (std::abs(residual) > settings_.max_abs_residual_m) return;
        const Eigen::Vector3d d = p - n.stats.mean;
        // Restrict infinite plane extrapolation to observed tangent support.
        const Eigen::Vector3d tangent = d - n.normal * n.normal.dot(d);
        const double support_radius = std::min(
            0.9 * std::sqrt(3.0) * n.size,
            2.5 * std::sqrt(std::max(0.0,n.eigenvalues(2))));
        if (tangent.norm() > support_radius + settings_.max_plane_extrapolation_m)
            return;
        Eigen::Matrix<double,1,6> Jpi;
        Jpi << d.transpose(), -n.normal.transpose();
        const double map_variance=(Jpi*n.plane_cov*Jpi.transpose())(0,0);
        double var = std::max(settings_.min_plane_variance_m2,map_variance);
        if (point_cov_w) {
            if (!point_cov_w->allFinite()) return;
            var += std::max(0.0,n.normal.dot((*point_cov_w)*n.normal));
        } else {
            var += settings_.sensor_noise_std_m*settings_.sensor_noise_std_m;
        }
        if (!std::isfinite(var) || var <= 0.0) return;
        const double chi2 = residual * residual / var;
        if (chi2 > settings_.chi2_gate) return;
        // Candidate with maximum normalized Gaussian likelihood wins.
        // Depth alone must not override a more plausible correspondence.
        const double log_prob=-0.5*chi2-0.5*std::log(var);
        const bool better=!*found || log_prob>best->log_probability;
        if (!better) return;
        *found = true;
        best->point_on_plane = n.stats.mean;
        best->normal = n.normal;
        best->normal_covariance = n.normal_cov;
        best->plane_covariance = n.plane_cov;
        best->log_probability = log_prob;
        best->signed_distance_m = residual;
        best->plane_offset_m = -n.normal.dot(n.stats.mean);
        best->residual_variance_m2 = var;
        best->chi2 = chi2;
        best->plane_points = static_cast<std::size_t>(n.stats.count);
        best->depth = depth;
        best->first_observed_time = n.stats.first_time;
        best->last_observed_time = n.stats.last_time;
    }
    void SearchNode(const Node& n, const Eigen::Vector3d& p,
                    const Eigen::Matrix3d* cov, int depth,
                    bool* found, PlaneMatch* best) const {
        if (!n.split) {
            TryCandidate(n, p, cov, depth, found, best);
            return;
        }
        // Split nodes are NOT valid planar candidates. Search all children:
        // an adjacent leaf can hold the best supported plane near a boundary.
        for (const auto& child:n.children)
            if (child) SearchNode(*child,p,cov,depth+1,found,best);
    }
    void CountNodes(const Node& n, VoxelMapMetrics* out) const {
        ++out->all_nodes;
        if (!settings_.reference_mode) ComputePlane(n);
        if (n.planar && !n.split) ++out->planar_nodes;
        for (const auto& c : n.children) if (c) CountNodes(*c, out);
    }
    AdaptiveVoxelSettings settings_;
    Roots roots_;
    Eigen::Vector3d active_center_ = Eigen::Vector3d::Zero();
    mutable VoxelMapMetrics metrics_;
    std::size_t reference_nodes_ = 0;
    std::size_t reference_planes_ = 0;
};

} // namespace mapping
} // namespace fr_slam
