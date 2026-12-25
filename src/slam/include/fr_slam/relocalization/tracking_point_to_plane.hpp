#pragma once

#include <cstddef>
#include <Eigen/Geometry>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>

namespace fr_tracking {

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

struct PlaneDiagnostics {
    std::size_t iterations = 0;
    std::size_t correspondences = 0;
    std::size_t weak_directions = 0;
    std::size_t suppressed_directions = 0;
    double scale_L = 0.0;
    Eigen::Matrix<double,6,1> relative_eigenvalues =
        Eigen::Matrix<double,6,1>::Zero();
    Eigen::Matrix<double,6,1> weakest_direction =
        Eigen::Matrix<double,6,1>::Zero();
    bool stopped_by_increment = false;
    bool stopped_by_fitness = false;
    bool valid = false;
};

// CPU extraction of Loop Point-to-Plane V2.
// Input source: lidar-local; target: prior-map frame.
// Both clouds are already voxelized by the caller.
bool SolvePlane(
    const Cloud::ConstPtr& source,
    const Cloud::ConstPtr& target,
    const pcl::search::KdTree<pcl::PointXYZI>::Ptr& tree,
    const Eigen::Isometry3d& seed,
    double correspondence_m,
    bool suppress_degeneracy,
    double hard_relative,
    double weak_relative,
    Eigen::Isometry3d& pose,
    PlaneDiagnostics& diagnostics);

} // namespace fr_tracking
