#include "fr_slam/diagnostics/determinism_trace.hpp"
#include <Eigen/Eigenvalues>
#include "fr_slam/frontend/lio_measurement.hpp"

#include <cmath>
#include <algorithm>
#include <numeric>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <iostream>
#include <vector>

#include "fr_slam/frontend/lio_math.hpp"

namespace
{

        bool MeasurementStateIsFinite(
            const LioState &state)
        {
                return std::isfinite(state.timestamp) &&
                       state.Q_WI.coeffs().allFinite() &&
                       state.Q_WI.norm() > 1.0e-12 &&
                       state.P_WI.allFinite() &&
                       state.V_WI.allFinite() &&
                       state.gyro_bias.allFinite() &&
                       state.accel_bias.allFinite() &&
                       state.gravity_W.allFinite() &&
                       state.gravity_W.norm() > 1.0e-12 &&
                       state.Q_IL.coeffs().allFinite() &&
                       state.Q_IL.norm() > 1.0e-12 &&
                       state.P_IL.allFinite();
        }

        bool LidarPointIsFinite(
            const LIDAR_POINT &point)
        {
                return std::isfinite(static_cast<double>(point.x)) &&
                       std::isfinite(static_cast<double>(point.y)) &&
                       std::isfinite(static_cast<double>(point.z));
        }

} // namespace

LioMeasurementBuilder::LioMeasurementBuilder(
    const LioMeasurementConfig &config)
    : config_(config)
{
}

bool LioMeasurementBuilder::SetConfig(
    const LioMeasurementConfig &config)
{
        if (!ConfigIsValid(config))
        {
                return false;
        }

        config_ = config;
        return true;
}

void LioMeasurementBuilder::SetVoxelPrimaryTarget(
    const PreparedLidarTarget *primary,
    const fr_slam::mapping::AdaptiveVoxelMap *map) noexcept
{
    voxel_primary_target_ = primary;
    voxel_map_ = (primary != nullptr) ? map : nullptr;
}

const LioMeasurementConfig &
LioMeasurementBuilder::Config() const
{
        return config_;
}

bool LioMeasurementBuilder::ConfigIsValid(
    const LioMeasurementConfig &config) const
{
        return config.knn > 0 &&
               std::isfinite(config.max_correspondence_distance) &&
               config.max_correspondence_distance > 0.0 &&
               std::isfinite(config.max_point_to_plane_distance) &&
               config.max_point_to_plane_distance > 0.0 &&
               config.min_correspondences > 0 &&
               (!config.enable_huber_loss ||
                (std::isfinite(config.huber_delta) &&
                 config.huber_delta > 0.0)) &&
               std::isfinite(config.point_to_plane_noise_std) &&
               config.point_to_plane_noise_std > 0.0;
}

bool LioMeasurementBuilder::Build(
    const LioState &state,
    const pcl::PointCloud<LIDAR_POINT>::ConstPtr &deskewed_scan_L,
    const PreparedLidarTarget &target,
    LioMeasurementResult &result) const
{
        result = LioMeasurementResult();

        if (voxel_map_ != nullptr &&
            voxel_primary_target_ == &target)
        {
            return BuildAdaptiveVoxel(state, deskewed_scan_L, result);
        }

        if (!ConfigIsValid(config_) ||
            !MeasurementStateIsFinite(state) ||
            !deskewed_scan_L ||
            deskewed_scan_L->empty() ||
            !target.ready ||
            !target.cloud ||
            target.cloud->empty() ||
            !target.kdtree ||
            target.planes.size() != target.cloud->size())
        {
                return false;
        }

        const Eigen::Matrix3d R_WI =
            state.Q_WI.normalized().toRotationMatrix();

        const Eigen::Matrix3d R_IL =
            state.Q_IL.normalized().toRotationMatrix();

        const double max_correspondence_distance_squared =
            config_.max_correspondence_distance *
            config_.max_correspondence_distance;

        const double measurement_variance =
            config_.point_to_plane_noise_std *
            config_.point_to_plane_noise_std;

        const double inverse_measurement_variance =
            1.0 / measurement_variance;

        std::vector<int> neighbor_indices(
            static_cast<std::size_t>(config_.knn));

        std::vector<float> neighbor_squared_distances(
            static_cast<std::size_t>(config_.knn));

        fr_det::Hash fr_knn, fr_selected, fr_accepted;
        std::size_t fr_index = 0;
        fr_det::state("measurement_state", state);
        double squared_error_sum = 0.0;
        double robust_squared_error_sum = 0.0;
        double robust_weight_sum = 0.0;

        for (const LIDAR_POINT &point :
             deskewed_scan_L->points)
        {
                const std::size_t fr_point = fr_index++;
                if (fr_det::active()) fr_knn.u(fr_point);
                if (!LidarPointIsFinite(point))
                {
                        continue;
                }

                const Eigen::Vector3d p_L(
                    static_cast<double>(point.x),
                    static_cast<double>(point.y),
                    static_cast<double>(point.z));

                const Eigen::Vector3d q_I =
                    R_IL * p_L +
                    state.P_IL;

                const Eigen::Vector3d p_W =
                    R_WI * q_I +
                    state.P_WI;

                if (!p_W.allFinite())
                {
                        continue;
                }

                LIDAR_POINT query_point = point;

                query_point.x =
                    static_cast<float>(p_W.x());

                query_point.y =
                    static_cast<float>(p_W.y());

                query_point.z =
                    static_cast<float>(p_W.z());

                const int found =
                    target.kdtree->nearestKSearch(
                        query_point,
                        config_.knn,
                        neighbor_indices,
                        neighbor_squared_distances);

                if (fr_det::active()) {
                    fr_det::Hash q; q.u(fr_point); q.xyz(query_point);
                    fr_det::neighbors(q, found, neighbor_indices, neighbor_squared_distances);
                    fr_knn.u(q.v);
                    if (fr_det::detail()) fr_det::emit("match_knn_query", fr_point, q);
                }
                if (found <= 0)
                {
                        continue;
                }

                int plane_index = -1;
                for (int j = 0; j < found; ++j)
                {
                    const std::size_t j_index = static_cast<std::size_t>(j);
                    const double distance_squared = static_cast<double>(neighbor_squared_distances[j_index]);
                    if (!std::isfinite(distance_squared))
                    {
                        continue;
                    }
                    if (distance_squared > max_correspondence_distance_squared)
                    {
                        break;
                    }
                    const int candidate_index = neighbor_indices[j_index];
                    if (candidate_index < 0)
                    {
                        continue;
                    }
                    const std::size_t candidate = static_cast<std::size_t>(candidate_index);
                    if (candidate >= target.planes.size())
                    {
                        continue;
                    }
                    if (target.planes[candidate].state != TargetPlane::State::Valid)
                    {
                        continue;
                    }
                    plane_index = candidate_index;
                    break;
                }
                if (fr_det::active()) {fr_selected.u(fr_point);fr_selected.u(static_cast<std::uint64_t>(plane_index));}
                if (plane_index < 0)
                {
                    continue;
                }
                const TargetPlane &plane =
                    target.planes[static_cast<std::size_t>(plane_index)];

                if (!plane.point.allFinite() ||
                    !plane.normal.allFinite())
                {
                        continue;
                }

                Eigen::Vector3d normal =
                    plane.normal;

                const double normal_norm =
                    normal.norm();

                if (!std::isfinite(normal_norm) ||
                    normal_norm < 1.0e-12)
                {
                        continue;
                }

                normal /= normal_norm;

                const double residual =
                    normal.dot(
                        p_W -
                        plane.point);

                if (!std::isfinite(residual))
                {
                        continue;
                }

                const double absolute_residual =
                    std::abs(residual);

                if (absolute_residual >
                    config_.max_point_to_plane_distance)
                {
                        continue;
                }

                Eigen::Matrix<double, 1, Ieskf::STATE_DIM> H =
                    Eigen::Matrix<double, 1, Ieskf::STATE_DIM>::Zero();

                H.block<1, 3>(
                    0,
                    LioStateIndex::ROTATION) =
                    -normal.transpose() *
                    R_WI *
                    Skew(q_I);

                H.block<1, 3>(
                    0,
                    LioStateIndex::POSITION) =
                    normal.transpose();

                H.block<1, 3>(
                    0,
                    LioStateIndex::EXTRINSIC_ROTATION) =
                    -normal.transpose() *
                    R_WI *
                    R_IL *
                    Skew(p_L);

                H.block<1, 3>(
                    0,
                    LioStateIndex::EXTRINSIC_POSITION) =
                    normal.transpose() *
                    R_WI;

                if (!H.allFinite())
                {
                        continue;
                }

                double robust_weight = 1.0;

                if (config_.enable_huber_loss &&
                    absolute_residual >
                        config_.huber_delta)
                {
                        robust_weight =
                            config_.huber_delta /
                            absolute_residual;

                        ++result.downweighted_correspondences;
                }

                if (!std::isfinite(robust_weight) ||
                    robust_weight <= 0.0)
                {
                        continue;
                }

                const double information_weight =
                    robust_weight *
                    inverse_measurement_variance;



                // FR_HISTORY_ABLATION_CAPTURE_V1
                // Same accepted correspondence and robust weight as production.
                // Pure-recent group: all valid support points are nonhistorical.
                // A mixed support plane is NOT treated as pure recent.


                if (fr_det::active()) {
                    fr_det::Hash q; q.u(fr_point); q.u(plane_index); q.d(residual); q.d(robust_weight); q.mat(H);
                    fr_accepted.u(q.v);
                    if (fr_det::detail()) fr_det::emit("match_accepted_point", fr_point, q);
                }
                result.information.noalias() +=
                    information_weight *
                    H.transpose() *
                    H;

                result.gradient.noalias() +=
                    information_weight *
                    H.transpose() *
                    residual;

                squared_error_sum +=
                    residual *
                    residual;

                robust_squared_error_sum +=
                    robust_weight *
                    residual *
                    residual;

                robust_weight_sum +=
                    robust_weight;

                ++result.correspondences;
        }

        if (result.correspondences > 0)
        {
                result.rmse =
                    std::sqrt(
                        squared_error_sum /
                        static_cast<double>(
                            result.correspondences));
        }

        if (robust_weight_sum > 0.0)
        {
                result.robust_rmse =
                    std::sqrt(
                        robust_squared_error_sum /
                        robust_weight_sum);
        }

        result.robust_weight_sum =
            robust_weight_sum;





        // FR_HISTORY_ABLATION_CAPTURE_V1
        // Diagnostic data only: no changes to result or filter update.


        result.information =
            0.5 *
            (result.information +
             result.information.transpose());

        fr_det::emit("match_knn", fr_index, fr_knn);
        fr_det::emit("match_selected_planes", fr_index, fr_selected);
        fr_det::emit("match_accepted", result.correspondences, fr_accepted);
        fr_det::matrix("match_information", result.information);
        fr_det::matrix("match_gradient", result.gradient);
        if (!result.information.allFinite() ||
            !result.gradient.allFinite() ||
            result.correspondences <
                config_.min_correspondences)
        {
                result.success = false;
                return false;
        }

        result.success = true;
        return true;
}

// ============================================================================
// FR_ADAPTIVE_VOXEL_PRIMARY_V1
// Same 23D IESKF state indices / perturbation convention / residual sign as
// legacy Build().  The ONLY change is where the planar correspondence and its
// observation variance come from.  Never use this path for historical targets.
// ============================================================================
bool LioMeasurementBuilder::BuildAdaptiveVoxel(
    const LioState &state,
    const pcl::PointCloud<LIDAR_POINT>::ConstPtr &deskewed_scan_L,
    LioMeasurementResult &result) const
{
    result = LioMeasurementResult();
    if (!voxel_map_ || !ConfigIsValid(config_) ||
        !MeasurementStateIsFinite(state) ||
        !deskewed_scan_L || deskewed_scan_L->empty())
        return false;

    const Eigen::Matrix3d R_WI = state.Q_WI.normalized().toRotationMatrix();
    const Eigen::Matrix3d R_IL = state.Q_IL.normalized().toRotationMatrix();
    const double sigma2 = config_.point_to_plane_noise_std *
                          config_.point_to_plane_noise_std;
    double squared_error_sum = 0.0;
    double robust_squared_error_sum = 0.0;
    double robust_weight_sum = 0.0;

    for (const LIDAR_POINT &point : deskewed_scan_L->points)
    {
        if (!LidarPointIsFinite(point)) continue;
        const Eigen::Vector3d p_L(
            static_cast<double>(point.x),
            static_cast<double>(point.y),
            static_cast<double>(point.z));
        const Eigen::Vector3d q_I = R_IL * p_L + state.P_IL;
        const Eigen::Vector3d p_W = R_WI * q_I + state.P_WI;
        if (!p_W.allFinite()) continue;

        // Current scan measurement uncertainty (range + two angular axes).
        // Pose prior P is deliberately NOT injected again into R to avoid
        // double-counting the same current IEKF state uncertainty.
        const auto& vcfg=voxel_map_->Settings();
        const double range=std::max(1.e-3,p_L.norm());
        const Eigen::Vector3d unit=p_L/range;
        const Eigen::Matrix3d radial=unit*unit.transpose();
        const double rvar=vcfg.sensor_noise_std_m*vcfg.sensor_noise_std_m;
        const double avar=std::pow(range*vcfg.sensor_angular_noise_rad,2);
        const Eigen::Matrix3d cov_l=rvar*radial+avar*(Eigen::Matrix3d::Identity()-radial);
        const Eigen::Matrix3d R_WL=R_WI*R_IL;
        const Eigen::Matrix3d cov_w=R_WL*cov_l*R_WL.transpose();
        fr_slam::mapping::PlaneMatch match;
        if (!voxel_map_->MatchPointWorld(p_W, &match, &cov_w)) continue;
        if (!match.normal.allFinite() ||
            !std::isfinite(match.signed_distance_m) ||
            !std::isfinite(match.residual_variance_m2) ||
            match.residual_variance_m2 <= 0.0) continue;

        // Map already includes sensor measurement noise.  max(), not +,
        // prevents counting the same noise twice when the two are configured
        // equally.  Eigenvalue/normal uncertainty remains inside map variance.
        const double var = std::max(sigma2, match.residual_variance_m2);
        const double residual = match.signed_distance_m;
        const double abs_residual = std::abs(residual);
        if (abs_residual > config_.max_point_to_plane_distance) continue;

        Eigen::Matrix<double, 1, Ieskf::STATE_DIM> H =
            Eigen::Matrix<double, 1, Ieskf::STATE_DIM>::Zero();
        const Eigen::Vector3d &normal = match.normal;
        H.block<1,3>(0, LioStateIndex::ROTATION) =
            -normal.transpose() * R_WI * Skew(q_I);
        H.block<1,3>(0, LioStateIndex::POSITION) =
            normal.transpose();
        H.block<1,3>(0, LioStateIndex::EXTRINSIC_ROTATION) =
            -normal.transpose() * R_WI * R_IL * Skew(p_L);
        H.block<1,3>(0, LioStateIndex::EXTRINSIC_POSITION) =
            normal.transpose() * R_WI;
        if (!H.allFinite()) continue;

        double robust_weight = 1.0;
        if (config_.enable_huber_loss &&
            abs_residual > config_.huber_delta)
        {
            robust_weight = config_.huber_delta / abs_residual;
            ++result.downweighted_correspondences;
        }
        if (!std::isfinite(robust_weight) || robust_weight <= 0.0) continue;
        const double information_weight = robust_weight / var;
        result.information.noalias() +=
            information_weight * H.transpose() * H;
        result.gradient.noalias() +=
            information_weight * H.transpose() * residual;
        squared_error_sum += residual * residual;
        robust_squared_error_sum += robust_weight * residual * residual;
        robust_weight_sum += robust_weight;
        ++result.correspondences;
    }
    if (result.correspondences > 0)
        result.rmse = std::sqrt(
            squared_error_sum / static_cast<double>(result.correspondences));
    if (robust_weight_sum > 0.0)
        result.robust_rmse = std::sqrt(robust_squared_error_sum / robust_weight_sum);
    result.robust_weight_sum = robust_weight_sum;
    result.information = 0.5 *
        (result.information + result.information.transpose());
    result.success = result.information.allFinite() &&
        result.gradient.allFinite() &&
        result.correspondences >= config_.min_correspondences;
    return result.success;
}
