#ifndef ELEVATION_MAP
#define ELEVATION_MAP

#include "utilities.h"
#include "parameters.h"

struct elevation {
    float value = 0;
    float variance = 1;
    float last_scan = 0;
    bool valid = false;
};

struct XYHash {
    std::size_t operator()(
        const std::pair<VoxelIndex, VoxelIndex>& key) const noexcept
    {
        const auto hx = std::hash<VoxelIndex>{}(key.first);
        const auto hy = std::hash<VoxelIndex>{}(key.second);
        return hx ^ (hy + std::size_t{0x9e3779b9}
                     + (hx << 6) + (hx >> 2));
    }
};

class ElevationMap{
    public:
        ElevationMap();

        ~ElevationMap() = default;

        // Caller must synchronize with updates while copying this snapshot.
        void getSurfacePoints(std::vector<Point3D>& points) const;

        // static std::shared_ptr<ElevationMap> getInstance();

        void update_elevation(const int x, const int y, const float& measured_height);

        void update_elevation_map(const std::unordered_map<std::pair<VoxelIndex,VoxelIndex> , float, XYHash>& elevation_points);

    private:
        std::shared_ptr<Parameter> params_;

        // static std::shared_ptr<ElevationMap> elevation_map_;

        int map_size_in_voxels_;

        float mahalonobis_distance_threshold_;

        float point_variance_;

        float multi_height_noise_ = 9.0e-7f; // Variance increment in m^2 per conflicting observation.
        
        std::vector<std::vector<elevation>> elevation_;

};

#endif
