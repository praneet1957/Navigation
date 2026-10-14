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

class VoxelKey {
    public:
        VoxelKey();
        VoxelKey(int x, int y, int z);

        int getX() const { return x_; }
        int getY() const { return y_; }
        int getZ() const { return z_; }

        bool operator==(const VoxelKey& other) const {
            return x_ == other.x_ && y_ == other.y_ && z_ == other.z_;
        }

        void worldToVoxelKey(const Point3D& p, const float& resolution) {
            x_ = static_cast<int>(std::floor(p.x() / resolution));
            y_ = static_cast<int>(std::floor(p.y() / resolution));
            z_ = static_cast<int>(std::floor(p.z() / resolution));
        }

        void worldToVoxelKey(const float& x, const float& y, const float& z, const float& resolution) {
            x_ = static_cast<int>(std::floor(x / resolution));
            y_ = static_cast<int>(std::floor(y / resolution));
            z_ = static_cast<int>(std::floor(z / resolution));
        }

        void keyToCenter(Point3D& p, const float& resolution) const {
            p.x() = (static_cast<float>(x_) + 0.5f) * resolution;
            p.y() = (static_cast<float>(y_) + 0.5f) * resolution;
            p.z() = (static_cast<float>(z_) + 0.5f) * resolution;
        }

        ~VoxelKey() = default;


    private:
        int x_;
        int y_;
        int z_;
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