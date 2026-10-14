#include "occupancyMap.h"
#include <octomap/OcTree.h>
#include <octomap/Pointcloud.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

using Clock = std::chrono::steady_clock;

int main() {
    const auto params = Parameter::getInstance();
    const float resolution = params->getResolution();
    const int depth = params->getOctreeDepth();

    // This fixture occupies a small region around the map origin.
    if (!(resolution > 0.0f) || !std::isfinite(resolution) ||
        depth < 4 ||
        params->getMapCenterInVoxels() != Voxel3D::Zero() ||
        params->getRange() <= 10.0f * resolution ||
        (params->getMapBounds().array() <= 10.0f * resolution).any()) {
        throw std::runtime_error(
            "Fixture requires a zero-centered map, depth >= 4, "
            "and range/bounds greater than 10 voxel widths.");
    }

    const float hit = params->getLogOddsOccupied();
    const float miss = params->getLogOddsFree();

    // Keep all three scans below the reference tree's clamp limits.
    if (!std::isfinite(hit) || !std::isfinite(miss) ||
        hit <= 0.0f || miss >= 0.0f ||
        3.0f * std::max(hit, -miss) >= 12.0f) {
        throw std::runtime_error("Unsupported sensor evidence for this fixture.");
    }

    const Point3D origin =
        resolution * Point3D(0.25f, 0.25f, 0.25f);
    const std::vector<Point3D> world_points{
        resolution * Point3D(4.75f, 0.25f, 0.25f),
        resolution * Point3D(-3.75f, 0.25f, 0.25f),
        resolution * Point3D(2.75f, 1.25f, 0.25f),
        resolution * Point3D(4.75f, 0.25f, 0.25f) // Duplicate hit.
    };

    std::vector<Point3D> sensor_points;
    octomap::Pointcloud reference_points;
    for (const auto& point : world_points) {
        sensor_points.push_back(point - origin);
        reference_points.push_back(point.x(), point.y(), point.z());
    }

    Transformation world_T_sensor = Transformation::Identity();
    world_T_sensor.block<3, 1>(0, 3) = origin;

    OccupancyMap custom;
    octomap::OcTree reference(resolution);
    const auto probability = [](double log_odds) {
        return 1.0 / (1.0 + std::exp(-log_odds));
    };
    reference.setProbHit(probability(hit));
    reference.setProbMiss(probability(miss));
    reference.setClampingThresMin(1e-6);
    reference.setClampingThresMax(1.0 - 1e-6);

    std::cout << "scan,custom_ms,octomap_ms,query_mismatches\n";
    std::size_t total_mismatches = 0;

    for (int scan = 1; scan <= 3; ++scan) {
        const auto begin = Clock::now();
        custom.processPointCloud(sensor_points, world_T_sensor);
        const auto middle = Clock::now();
        reference.insertPointCloud(
            reference_points,
            octomap::point3d(origin.x(), origin.y(), origin.z()),
            params->getRange(), false, false);
        const auto end = Clock::now();

        std::vector<OctreeLeaf> leaves;
        custom.getOctree().getLeaves(leaves);
        std::unordered_map<VoxelKey, float, VoxelKeyHash> custom_values;
        for (const auto& leaf : leaves) {
            custom_values.emplace(leaf.key, leaf.log_odds);
        }

        std::size_t mismatches = 0;
        // Compare known/unknown status and log odds at voxel centers.
        for (int x = -6; x <= 6; ++x) {
            for (int y = -6; y <= 6; ++y) {
                for (int z = -6; z <= 6; ++z) {
                    const VoxelKey key(x, y, z);
                    Point3D center;
                    key.keyToCenter(center, resolution);

                    const auto ours = custom_values.find(key);
                    const auto* theirs =
                        reference.search(center.x(), center.y(), center.z());
                    const bool known = ours != custom_values.end();

                    if (known != (theirs != nullptr) ||
                        (known && theirs &&
                         std::abs(ours->second - theirs->getLogOdds()) > 1e-4f)) {
                        ++mismatches;
                    }
                }
            }
        }

        const double custom_ms =
            std::chrono::duration<double, std::milli>(middle - begin).count();
        const double reference_ms =
            std::chrono::duration<double, std::milli>(end - middle).count();

        std::cout << scan << ',' << custom_ms << ','
                  << reference_ms << ',' << mismatches << '\n';
        total_mismatches += mismatches;
    }

    return total_mismatches == 0 ? 0 : 1;
}
