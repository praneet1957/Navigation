#ifndef VOXEL_KEY
#define VOXEL_KEY

#include <iostream>
#include <vector>
#include <cmath>
#include <cstddef>
#include <functional>
#include <unordered_set>
#include "parameters.h"
#include "utilities.h"

class VoxelKey;
using Neighbor = std::pair<VoxelKey, Eigen::Vector3i>;

class VoxelKey {
    public:
        VoxelKey();
        VoxelKey(VoxelIndex x, VoxelIndex y, VoxelIndex z);

        VoxelIndex getX() const { return x_; }
        VoxelIndex getY() const { return y_; }
        VoxelIndex getZ() const { return z_; }

        bool operator==(const VoxelKey& other) const {
            return x_ == other.x_ && y_ == other.y_ && z_ == other.z_;
        }

        void worldToVoxelKey(const Point3D& p, const float& resolution) {
            x_ = static_cast<VoxelIndex>(std::floor(p.x() / resolution));
            y_ = static_cast<VoxelIndex>(std::floor(p.y() / resolution));
            z_ = static_cast<VoxelIndex>(std::floor(p.z() / resolution));
        }

        void worldToVoxelKey(const float& x, const float& y, const float& z, const float& resolution) {
            x_ = static_cast<VoxelIndex>(std::floor(x / resolution));
            y_ = static_cast<VoxelIndex>(std::floor(y / resolution));
            z_ = static_cast<VoxelIndex>(std::floor(z / resolution));
        }

        void keyToCenter(Point3D& p, const float& resolution) const {
            p.x() = (static_cast<float>(x_) + 0.5f) * resolution;
            p.y() = (static_cast<float>(y_) + 0.5f) * resolution;
            p.z() = (static_cast<float>(z_) + 0.5f) * resolution;
        }

        void getNeighbors(
            const Eigen::Vector3i& map_bounds,
            std::vector<Neighbor>& neighbors) const
        {
            neighbors.clear();
            neighbors.reserve(26);

            for (int dx = -1; dx <= 1; ++dx) {
                if (std::abs(x_ + dx) > map_bounds.x()) continue;

                for (int dy = -1; dy <= 1; ++dy) {
                    if (std::abs(y_ + dy) > map_bounds.y()) continue;

                    for (int dz = -1; dz <= 1; ++dz) {
                        if (std::abs(z_ + dz) > map_bounds.z()) continue;
                        if (dx == 0 && dy == 0 && dz == 0) continue;

                        neighbors.emplace_back(
                            VoxelKey(x_ + dx, y_ + dy, z_ + dz),
                            Eigen::Vector3i(dx, dy, dz));
                    }
                }
            }
        }

        void getInPlaneNeighbors(
            const Eigen::Vector3i& map_bounds,
            std::vector<VoxelKey>& neighbors) const
        {
            neighbors.clear();
            neighbors.reserve(8);

            for (int dx = -1; dx <= 1; ++dx) {
                if (std::abs(x_ + dx) > map_bounds.x()) continue;

                for (int dy = -1; dy <= 1; ++dy) {
                    if (std::abs(y_ + dy) > map_bounds.y()) continue;
                    if (dx == 0 && dy == 0) continue;

                    neighbors.emplace_back(
                        VoxelKey(x_ + dx, y_ + dy, z_));
                }
            }
        }

        ~VoxelKey() = default;


    private:
        VoxelIndex x_;
        VoxelIndex y_;
        VoxelIndex z_;
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const noexcept {
        std::size_t seed = std::hash<int>{}(key.getX());
        seed ^= std::hash<int>{}(key.getY())
              + std::size_t{0x9e3779b9} + (seed << 6) + (seed >> 2);
        seed ^= std::hash<int>{}(key.getZ())
              + std::size_t{0x9e3779b9} + (seed << 6) + (seed >> 2);
        return seed;
    }
};

using VoxelKeySet = std::unordered_set<VoxelKey, VoxelKeyHash>;

#endif