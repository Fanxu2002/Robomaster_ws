#include "fr_slam/loop/scan_context.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;

template<typename T>
void WriteBinary(std::ostream& out, const T& value)
{
    out.write(
        reinterpret_cast<const char*>(&value),
        sizeof(T)
    );
}

struct VirtualRecord
{
    uint64_t id;
    double x;
    double y;
    ScanContextDescriptor descriptor;
};

int main(int argc, char** argv)
{
    try
    {
        if (argc != 4)
        {
            std::cerr
                << "Usage: generate_virtual_sc "
                << "<map.pcd> <output_dir> <step_m>\n";

            return 1;
        }

        const fs::path map_path = argv[1];
        const fs::path out_dir = argv[2];
        const double step = std::stod(argv[3]);

        if (!std::isfinite(step) || step <= 0.0)
            throw std::runtime_error("Invalid grid step");

        if (fs::exists(out_dir))
            throw std::runtime_error(
                "Output directory already exists"
            );

        const auto start =
            std::chrono::steady_clock::now();

        // Load XYZ only. The original map remains unchanged.
        pcl::PointCloud<pcl::PointXYZ> map;

        if (pcl::io::loadPCDFile(
                map_path.string(), map) < 0)
        {
            throw std::runtime_error(
                "Cannot load prior map"
            );
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr xy(
            new pcl::PointCloud<pcl::PointXYZ>()
        );

        pcl::PointCloud<pcl::PointXYZ> valid_map;

        double xmin =
            std::numeric_limits<double>::infinity();

        double ymin = xmin;
        double xmax = -xmin;
        double ymax = -xmin;

        for (const auto& p : map)
        {
            if (!std::isfinite(p.x) ||
                !std::isfinite(p.y) ||
                !std::isfinite(p.z))
                continue;

            valid_map.push_back(p);

            // Flatten Z only for horizontal radius search.
            xy->push_back(
                pcl::PointXYZ(p.x, p.y, 0.0f)
            );

            xmin = std::min(xmin, double(p.x));
            xmax = std::max(xmax, double(p.x));
            ymin = std::min(ymin, double(p.y));
            ymax = std::max(ymax, double(p.y));
        }

        if (valid_map.empty())
            throw std::runtime_error("Empty valid map");

        pcl::KdTreeFLANN<pcl::PointXYZ> tree(false);

        tree.setInputCloud(xy);

        ScanContextConfig cfg;

        cfg.num_rings = 20;
        cfg.num_sectors = 60;
        cfg.min_radius = 1.0;
        cfg.max_radius = 30.0;

        cfg.min_valid_points = 100;
        cfg.min_occupied_sectors = 6;
        cfg.min_occupied_cells = 12;
        cfg.min_sector_coverage_ratio = 0.20;
        cfg.coverage_penalty_weight = 0.50;
        cfg.occupied_height_epsilon = 0.001;

        ScanContext sc(cfg);

        const int nx =
            int(std::floor((xmax-xmin)/step))+1;

        const int ny =
            int(std::floor((ymax-ymin)/step))+1;

        const int total = nx * ny;

        std::cout << "===== VIRTUAL SC GENERATOR =====\n";
        std::cout << "Map points: "
                  << valid_map.size() << "\n";

        std::cout << "Grid step: "
                  << step << " m\n";

        std::cout << "Grid size: "
                  << nx << " x " << ny << "\n";

        std::cout << "Sampling centers: "
                  << total << "\n";

        std::cout << "SC radius: "
                  << cfg.max_radius << " m\n";

        fs::create_directories(out_dir);

        std::ofstream stats(
            out_dir / "sampling_statistics.csv"
        );

        stats << std::setprecision(17);

        stats << "grid_id,x,y,radius_points,"
                 "valid_points,occupied_sectors,"
                 "occupied_cells,valid\n";

        std::vector<VirtualRecord> records;

        pcl::PointCloud<pcl::PointXYZ> centers;

        std::vector<int> indices;
        std::vector<float> distances;

        uint64_t grid_id = 0;

        for (int ix = 0; ix < nx; ++ix)
        {
            for (int iy = 0; iy < ny; ++iy)
            {
                const double cx = xmin + ix * step;
                const double cy = ymin + iy * step;

                const pcl::PointXYZ query(
                    float(cx), float(cy), 0.0f
                );

                indices.clear();
                distances.clear();

                tree.radiusSearch(
                    query,
                    cfg.max_radius,
                    indices,
                    distances
                );

                pcl::PointCloud<LIDAR_POINT>::Ptr local(
                    new pcl::PointCloud<LIDAR_POINT>()
                );

                local->reserve(indices.size());

                for (const int index : indices)
                {
                    const auto& p = valid_map[index];

                    LIDAR_POINT q{};

                    q.x = float(double(p.x) - cx);
                    q.y = float(double(p.y) - cy);

                    // Relative-height SC does not require
                    // the virtual sensor Z for retrieval.
                    q.z = p.z;

                    local->push_back(q);
                }

                auto descriptor =
                    sc.MakeDescriptor(local);

                stats << grid_id << ","
                      << cx << "," << cy << ","
                      << indices.size() << ","
                      << descriptor.valid_points << ","
                      << descriptor.occupied_sectors << ","
                      << descriptor.occupied_cells << ","
                      << int(descriptor.valid) << "\n";

                if (descriptor.valid)
                {
                    records.push_back({
                        grid_id,
                        cx,
                        cy,
                        std::move(descriptor)
                    });

                    centers.push_back(
                        pcl::PointXYZ(
                            float(cx),
                            float(cy),
                            0.0f
                        )
                    );
                }

                ++grid_id;

                if (grid_id % 50 == 0 ||
                    grid_id == uint64_t(total))
                {
                    std::cout
                        << "Processed: "
                        << grid_id << "/" << total
                        << " | Valid: "
                        << records.size()
                        << std::endl;
                }
            }
        }

        if (records.empty())
            throw std::runtime_error(
                "No valid virtual descriptors"
            );

        // Independent virtual pose CSV.
        std::ofstream poses(
            out_dir / "virtual_poses.csv"
        );

        poses << std::setprecision(17);

        poses << "id,x,y,z,qx,qy,qz,qw,"
                 "valid_points,occupied_sectors,"
                 "occupied_cells\n";

        // Same binary descriptor layout as FRSCDB01.
        std::ofstream bin(
            out_dir / "sc_descriptors.bin",
            std::ios::binary
        );

        bin.write("FRSCDB01", 8);

        WriteBinary(bin, uint32_t(1));
        WriteBinary(bin, uint32_t(cfg.num_rings));
        WriteBinary(bin, uint32_t(cfg.num_sectors));
        WriteBinary(bin, uint64_t(records.size()));

        for (const auto& record : records)
        {
            const auto& d = record.descriptor;

            poses << record.id << ","
                  << record.x << ","
                  << record.y << ","
                  << "0,0,0,0,1,"
                  << d.valid_points << ","
                  << d.occupied_sectors << ","
                  << d.occupied_cells << "\n";

            WriteBinary(bin, uint64_t(record.id));

            WriteBinary(
                bin, uint64_t(d.valid_points)
            );

            WriteBinary(
                bin, uint64_t(d.occupied_sectors)
            );

            WriteBinary(
                bin, uint64_t(d.occupied_cells)
            );

            for (int r = 0; r < d.matrix.rows(); ++r)
            {
                for (int c = 0; c < d.matrix.cols(); ++c)
                {
                    WriteBinary(
                        bin, float(d.matrix(r,c))
                    );
                }
            }
        }

        bin.close();
        poses.close();
        stats.close();

        if (!bin || !poses || !stats)
            throw std::runtime_error("Output write failed");

        if (pcl::io::savePCDFileBinary(
                (out_dir/"virtual_centers.pcd").string(),
                centers) < 0)
        {
            throw std::runtime_error(
                "Cannot save virtual centers"
            );
        }

        const double elapsed =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now()-start
            ).count();

        std::cout
            << "\n===== GENERATION COMPLETE =====\n"
            << "Sampled centers: " << total << "\n"
            << "Valid descriptors: "
            << records.size() << "\n"
            << "Invalid descriptors: "
            << total-records.size() << "\n"
            << "Generation time: "
            << elapsed << " s\n"
            << "Output: " << out_dir << "\n";

        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "ERROR: "
                  << e.what() << "\n";
        return 1;
    }
}
