#pragma once

// ROS2 Gazebo Classic PointCloud2 (x/y/z/intensity FLOAT32) -> FR-LIO.
// Simulation-only bridge. Gazebo gpu_ray supplies no per-point timestamps.
// This adapter uses a 1 ms synthetic scan window solely to satisfy the
// current FR-LIO frontend's nonzero-duration IMU trajectory requirement.
// It is not a physical Livox firing-time model or valid motion deskew.

#include "fr_slam/sensor/lidar_adapter.hpp"

#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_field.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <string>

class GazeboXYZIAdapter final : public Lidar_Adapt
{
public:
    LIDAR_FRAME convert(
        const sensor_msgs::msg::PointCloud2 &msg) override
    {
        LIDAR_FRAME output;
        output.frame_id = msg.header.frame_id;
        output.scan_start_time =
            static_cast<double>(msg.header.stamp.sec) +
            1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
        output.scan_duration = 0.0;
        output.has_point_time = false;

        if (msg.is_bigendian || msg.point_step == 0 ||
            msg.width == 0 || msg.height == 0 ||
            msg.row_step < msg.point_step * static_cast<std::size_t>(msg.width) ||
            msg.data.size() <
                static_cast<std::size_t>(msg.row_step) * msg.height)
        {
            return output;
        }

        // Match the actual Gazebo gpu_ray PointCloud2 fields strictly.
        for (const std::string &name : {"x", "y", "z", "intensity"})
        {
            bool found = false;
            for (const auto &field : msg.fields)
            {
                if (field.name == name &&
                    field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                    field.count == 1 &&
                    field.offset + sizeof(float) <= msg.point_step)
                {
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                return output;
            }
        }

        pcl::PointCloud<pcl::PointXYZI> source;
        pcl::fromROSMsg(msg, source);
        output.cloud->reserve(source.size());
        for (const auto &p : source.points)
        {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
                !std::isfinite(p.z))
            {
                continue;
            }
            LIDAR_POINT q{};
            q.x = p.x;
            q.y = p.y;
            q.z = p.z;
            q.intensity = std::isfinite(p.intensity) ? p.intensity : 0.0f;
            q.ring = 0;
            q.time_offset = 0.0;
            output.cloud->push_back(q);
        }
        // FR-LIO's FindScanTimeRange() computes the scan end from the
        // maximum POINT offset (not from scan_duration). All-zero offsets
        // therefore create scan_start == scan_end, which is rejected by
        // ImuIntegrator::Extract(). Keep all geometry at the header stamp
        // except ONE point, which anchors a tiny synthetic integration window.
        // At 0.1 m/s, 1 ms corresponds to 0.1 mm of translation.
        if (output.cloud->size() >= 2)
        {
            constexpr double kSyntheticScanWindowSec = 1.0e-3;
            output.cloud->points.back().time_offset =
                kSyntheticScanWindowSec;
            output.scan_duration = kSyntheticScanWindowSec;
            output.has_point_time = true;
        }
        output.cloud->width =
            static_cast<std::uint32_t>(output.cloud->size());
        output.cloud->height = 1;
        output.cloud->is_dense = true;
        return output;
    }
};
