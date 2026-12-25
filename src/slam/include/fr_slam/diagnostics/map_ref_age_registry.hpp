#pragma once

#include <cstddef>
#include <vector>
#include <limits>

#include <pcl/point_cloud.h>

#include "fr_slam/common/point_types.hpp"

namespace fr_slam_ref_age_diag
{

struct PointTimeInfo
{
    double earliest = std::numeric_limits<double>::quiet_NaN();
    double latest = std::numeric_limits<double>::quiet_NaN();
    bool historical = false;
};

bool SetPointTimeInfo(const pcl::PointCloud<LIDAR_POINT> *cloud,
                      const std::vector<PointTimeInfo> &info);
bool GetPointTimeInfo(const pcl::PointCloud<LIDAR_POINT> *cloud,
                      std::size_t index, PointTimeInfo &info);
void ErasePointTimeInfo(const pcl::PointCloud<LIDAR_POINT> *cloud);

bool AppendMapPointTimes(
    const pcl::PointCloud<LIDAR_POINT> *cloud,
    double timestamp,
    std::size_t count);

bool GetMapPointTime(
    const pcl::PointCloud<LIDAR_POINT> *cloud,
    std::size_t index,
    double &timestamp);

std::size_t RegisteredPointCount(
    const pcl::PointCloud<LIDAR_POINT> *cloud);

}  // namespace fr_slam_ref_age_diag
