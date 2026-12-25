#pragma once

// FR-SLAM Relocalization DB v1: offline/quiescent snapshot exporter.
// Requires no CMake change: header-only, using the existing PCL and ScanContext linkage.
// IMPORTANT: The caller MUST quiesce frontend/backend processing before obtaining
// GetKeyframes() and GetPoseGraphSnapshot(); those existing accessors are not a
// documented atomic cross-component snapshot API.

#include "fr_slam/backend/pose_graph.hpp"
#include "fr_slam/loop/scan_context.hpp"
#include "fr_slam/mapping/keyframe.hpp"

#include <pcl/io/pcd_io.h>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fr_slam_relocalization {

struct ExportReport {
    bool success = false;
    std::size_t keyframes = 0;
    std::size_t descriptors = 0;
    std::size_t invalid_descriptors = 0;
    std::string message;
};

namespace detail {
inline std::string KeyframeFilename(std::size_t id) {
    std::ostringstream s;
    s << "kf_" << std::setfill('0') << std::setw(6) << id << ".pcd";
    return s.str();
}
inline void Require(bool condition, const std::string& what) {
    if (!condition) throw std::runtime_error(what);
}
template <typename T>
inline void WriteRaw(std::ofstream& out, const T& value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
    Require(static_cast<bool>(out), "SC binary write failed");
}
inline std::string BoolJson(bool b) { return b ? "true" : "false"; }
} // namespace detail

// This function intentionally regenerates the v3 Scan Context descriptors
// from the raw local LiDAR-frame Keyframe::cloud, not from a global PCD.
// The caller must supply the same SC configuration used at query time.
inline ExportReport ExportDatabase(
    const std::filesystem::path& target_dir,
    const std::vector<Keyframe>& keyframes,
    const std::vector<PoseGraphNode>& graph_nodes,
    const ScanContextConfig& requested_sc_config = ScanContextConfig()) {
    namespace fs = std::filesystem;
    ExportReport report;
    fs::path staging = target_dir;
    staging += ".tmp";
    bool created_staging = false;
    try {
        detail::Require(!target_dir.empty(), "empty destination path");
        detail::Require(!fs::exists(target_dir), "destination exists (refusing overwrite): " + target_dir.string());
        detail::Require(!fs::exists(staging), "staging directory exists: " + staging.string());
        detail::Require(!keyframes.empty(), "no Keyframes to export");
        detail::Require(!graph_nodes.empty(), "PoseGraph has no nodes");
        const std::uint16_t endian_probe = 1;
        detail::Require(*reinterpret_cast<const unsigned char*>(&endian_probe) == 1,
                        "v1 binary requires little-endian machine");
        detail::Require(sizeof(float) == 4, "v1 requires float32");

        std::unordered_map<std::size_t, const PoseGraphNode*> nodes_by_id;
        for (const auto& node : graph_nodes) {
            detail::Require(nodes_by_id.emplace(node.id, &node).second,
                            "duplicate PoseGraph node ID");
        }
        std::vector<const Keyframe*> ordered;
        ordered.reserve(keyframes.size());
        std::unordered_set<std::size_t> seen_ids;
        for (const auto& kf : keyframes) {
            detail::Require(seen_ids.insert(kf.id).second, "duplicate Keyframe ID");
            detail::Require(nodes_by_id.count(kf.id) == 1,
                            "Keyframe missing optimized PoseGraph node: " + std::to_string(kf.id));
            detail::Require(kf.cloud && !kf.cloud->empty(),
                            "empty Keyframe cloud: " + std::to_string(kf.id));
            detail::Require(std::isfinite(kf.timestamp), "non-finite Keyframe timestamp");
            detail::Require(nodes_by_id.at(kf.id)->T_WK.matrix().allFinite(),
                            "non-finite optimized pose");
            ordered.push_back(&kf);
        }
        // For an immutable final map there should be one graph node per KF;
        // reject mismatches rather than silently creating ambiguous ID mappings.
        detail::Require(nodes_by_id.size() == ordered.size(),
                        "graph/keyframe count mismatch: stop updates and retry after backend settles");
        // Preflight generous disk capacity for the local-frame PCD files.
        // PCL may serialize fewer bytes than sizeof(LIDAR_POINT), so this
        // intentionally estimates on the conservative side.
        const auto disk = fs::space(target_dir.parent_path());
        long double estimated_bytes = 0.0L;
        for (const Keyframe* kf : ordered) {
            estimated_bytes += static_cast<long double>(kf->cloud->size()) *
                               static_cast<long double>(sizeof(LIDAR_POINT));
        }
        estimated_bytes += static_cast<long double>(ordered.size()) * 8192.0L;
        detail::Require(static_cast<long double>(disk.available) >
                            estimated_bytes * 1.3L + 2.0L * 1024.0L * 1024.0L * 1024.0L,
                        "insufficient free disk for Keyframe PCD export and 2 GiB reserve");
        std::sort(ordered.begin(), ordered.end(),
                  [](const Keyframe* a, const Keyframe* b) { return a->id < b->id; });

        ScanContext sc(requested_sc_config);
        const ScanContextConfig sc_cfg = sc.GetConfig();
        detail::Require(sc_cfg.num_rings > 0 && sc_cfg.num_sectors > 0,
                        "invalid Scan Context dimensions");
        detail::Require(sc_cfg.num_rings <= 1000 && sc_cfg.num_sectors <= 1000,
                        "suspicious SC dimensions");

        struct Entry {
            std::uint64_t id = 0, valid_points = 0, sectors = 0, cells = 0;
            Eigen::MatrixXf matrix;
        };
        std::vector<Entry> descriptors;
        descriptors.reserve(ordered.size());
        for (const Keyframe* kf : ordered) {
            ScanContextDescriptor d = sc.MakeDescriptor(kf->cloud);
            if (!d.valid) {
                ++report.invalid_descriptors;
                continue;
            }
            detail::Require(d.matrix.rows() == static_cast<Eigen::Index>(sc_cfg.num_rings) &&
                            d.matrix.cols() == static_cast<Eigen::Index>(sc_cfg.num_sectors) &&
                            d.matrix.allFinite(), "invalid SC matrix shape/numbers");
            Entry entry;
            entry.id = static_cast<std::uint64_t>(kf->id);
            entry.valid_points = static_cast<std::uint64_t>(d.valid_points);
            entry.sectors = static_cast<std::uint64_t>(d.occupied_sectors);
            entry.cells = static_cast<std::uint64_t>(d.occupied_cells);
            entry.matrix = std::move(d.matrix);
            descriptors.push_back(std::move(entry));
        }
        detail::Require(!descriptors.empty(), "all SC descriptors invalid");

        fs::create_directories(staging / "keyframes");
        created_staging = true;
        {
            std::ofstream csv(staging / "keyframe_poses.csv", std::ios::binary);
            detail::Require(static_cast<bool>(csv), "cannot create pose CSV");
            csv << "id,timestamp,x,y,z,qx,qy,qz,qw,cloud_file\n";
            csv << std::setprecision(17);
            for (const Keyframe* kf : ordered) {
                const Eigen::Isometry3d& T = nodes_by_id.at(kf->id)->T_WK;
                Eigen::Quaterniond q(T.rotation());
                detail::Require(q.coeffs().allFinite() && q.norm() > 1.0e-12,
                                "invalid optimized quaternion");
                q.normalize();
                const Eigen::Vector3d p = T.translation();
                const std::string filename = detail::KeyframeFilename(kf->id);
                csv << kf->id << ',' << kf->timestamp << ','
                    << p.x() << ',' << p.y() << ',' << p.z() << ','
                    << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
                    << "keyframes/" << filename << '\n';
                detail::Require(static_cast<bool>(csv), "pose CSV write failed");
                const fs::path pcd_path = staging / "keyframes" / filename;
                detail::Require(pcl::io::savePCDFileBinary(pcd_path.string(), *kf->cloud) == 0,
                                "failed writing PCD for KF " + std::to_string(kf->id));
            }
            csv.flush();
            detail::Require(static_cast<bool>(csv), "pose CSV flush failed");
        }
        {
            std::ofstream bin(staging / "sc_descriptors.bin", std::ios::binary);
            detail::Require(static_cast<bool>(bin), "cannot create SC binary");
            const char magic[8] = {'F','R','S','C','D','B','0','1'};
            bin.write(magic, sizeof(magic));
            detail::Require(static_cast<bool>(bin), "cannot write magic");
            detail::WriteRaw(bin, static_cast<std::uint32_t>(1));
            detail::WriteRaw(bin, static_cast<std::uint32_t>(sc_cfg.num_rings));
            detail::WriteRaw(bin, static_cast<std::uint32_t>(sc_cfg.num_sectors));
            detail::WriteRaw(bin, static_cast<std::uint64_t>(descriptors.size()));
            for (const auto& d : descriptors) {
                detail::WriteRaw(bin, d.id);
                detail::WriteRaw(bin, d.valid_points);
                detail::WriteRaw(bin, d.sectors);
                detail::WriteRaw(bin, d.cells);
                // Explicit row-major iteration, independent of Eigen storage order.
                for (Eigen::Index r = 0; r < d.matrix.rows(); ++r) {
                    for (Eigen::Index c = 0; c < d.matrix.cols(); ++c) {
                        detail::WriteRaw(bin, d.matrix(r, c));
                    }
                }
            }
            bin.flush();
            detail::Require(static_cast<bool>(bin), "SC binary flush failed");
        }
        {
            std::ofstream manifest(staging / "manifest.json", std::ios::binary);
            detail::Require(static_cast<bool>(manifest), "cannot create manifest");
            manifest << std::setprecision(17);
            manifest << "{\n"
                     << "  \"format\": \"fr_slam_relocalization\",\n"
                     << "  \"version\": 1,\n"
                     << "  \"binary_encoding\": \"little_endian_float32_row_major\",\n"
                     << "  \"keyframe_cloud_frame\": \"lidar_local\",\n"
                     << "  \"optimized_pose\": \"PoseGraphNode.T_WK_lidar_to_map\",\n"
                     << "  \"descriptor_source\": \"all_valid_keyframe_clouds\",\n"
                     << "  \"keyframe_count\": " << ordered.size() << ",\n"
                     << "  \"descriptor_count\": " << descriptors.size() << ",\n"
                     << "  \"invalid_descriptor_count\": " << report.invalid_descriptors << ",\n"
                     << "  \"scan_context\": {\n"
                     << "    \"num_rings\": " << sc_cfg.num_rings << ",\n"
                     << "    \"num_sectors\": " << sc_cfg.num_sectors << ",\n"
                     << "    \"min_radius\": " << sc_cfg.min_radius << ",\n"
                     << "    \"max_radius\": " << sc_cfg.max_radius << ",\n"
                     << "    \"min_valid_points\": " << sc_cfg.min_valid_points << ",\n"
                     << "    \"min_occupied_sectors\": " << sc_cfg.min_occupied_sectors << ",\n"
                     << "    \"min_occupied_cells\": " << sc_cfg.min_occupied_cells << ",\n"
                     << "    \"min_sector_coverage_ratio\": " << sc_cfg.min_sector_coverage_ratio << ",\n"
                     << "    \"coverage_penalty_weight\": " << sc_cfg.coverage_penalty_weight << ",\n"
                     << "    \"occupied_height_epsilon\": " << sc_cfg.occupied_height_epsilon << "\n"
                     << "  }\n"
                     << "}\n";
            manifest.flush();
            detail::Require(static_cast<bool>(manifest), "manifest flush failed");
        }
        fs::rename(staging, target_dir); // atomic within same filesystem
        created_staging = false;
        report.success = true;
        report.keyframes = ordered.size();
        report.descriptors = descriptors.size();
        report.message = "relocalization export successful";
    } catch (const std::exception& e) {
        report.message = e.what();
        std::error_code ignored;
        if (created_staging) fs::remove_all(staging, ignored); // never touch pre-existing paths
    }
    return report;
}

} // namespace fr_slam_relocalization
