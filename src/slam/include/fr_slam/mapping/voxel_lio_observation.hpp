#pragma once
#include "fr_slam/mapping/adaptive_voxel_map.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
#include <string>

namespace fr_slam {
namespace mapping {

enum class MapBackend { Legacy, AdaptiveVoxel, VoxelMapReference };

inline MapBackend ParseMapBackend(const std::string& backend) {
    if (backend == "legacy") return MapBackend::Legacy;
    if (backend == "adaptive_voxel") return MapBackend::AdaptiveVoxel;
    if (backend == "voxelmap_reference") return MapBackend::VoxelMapReference;
    throw std::invalid_argument("Unknown map_backend: " + backend);
}

// Explicit convention: T_WI maps IMU points to world; T_IL maps LiDAR points
// into IMU coordinates. Right-multiplicative SO(3) perturbations:
//   R_WI(new)=R_WI * Exp(delta_theta_I)
// State tangent columns [delta_t_world(3), delta_theta_imu(3)].
// NOTE: Existing FR-SLAM IESKF's state order / left-or-right convention MUST
// be inspected before using this row in its measurement update.
struct VoxelPoseObservation {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double residual = 0.0;
    double variance = 0.0;
    Eigen::Matrix<double,1,6> H_position_rotation =
        Eigen::Matrix<double,1,6>::Zero();
    PlaneMatch plane;
};

inline Eigen::Matrix3d Skew(const Eigen::Vector3d& p) {
    Eigen::Matrix3d s;
    s << 0.0, -p.z(), p.y(), p.z(), 0.0, -p.x(), -p.y(), p.x(), 0.0;
    return s;
}

inline bool EvaluateVoxelPoseObservation(
    const AdaptiveVoxelMap& map,
    const Eigen::Vector3d& p_l,
    const Eigen::Matrix3d& R_wi,
    const Eigen::Vector3d& t_wi,
    const Eigen::Matrix3d& R_il,
    const Eigen::Vector3d& t_il,
    VoxelPoseObservation* result,
    const Eigen::Matrix3d* point_cov_world = nullptr) {
    if (!result) return false;
    const Eigen::Vector3d p_i = R_il * p_l + t_il;
    const Eigen::Vector3d p_w = R_wi * p_i + t_wi;
    PlaneMatch m;
    if (!map.MatchPointWorld(p_w, &m, point_cov_world)) return false;
    result->residual = m.signed_distance_m;
    result->variance = m.residual_variance_m2;
    result->H_position_rotation.block<1,3>(0,0) = m.normal.transpose();
    result->H_position_rotation.block<1,3>(0,3) =
        -m.normal.transpose() * R_wi * Skew(p_i);
    result->plane = m;
    return true;
}

} // namespace mapping
} // namespace fr_slam
