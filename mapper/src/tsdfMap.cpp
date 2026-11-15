#include "tsdfMap.h"
#include <algorithm>
#include <cstdint>
#include <limits>
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif

std::shared_ptr<tsdfMap> tsdfMap::tsdf_map_ = nullptr;

tsdfMap::tsdfMap(){
    params_ = Parameter::getInstance();
    truncation_distance_ = params_->getTruncationDistance();
    resolution_ = params_->getResolution();
    robot_height_ = params_->getRobotHeight();
    map_bounds_ = (params_->getMapBounds() / resolution_).cast<int>();
    initSurface();
}

void tsdfMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor){
    std::unordered_map<std::string, TsdfVoxelMap> voxel_map;
    voxel_map["tsdf"];
    const Point3D sensor_origin = world_T_sensor.block<3, 1>(0, 3);
    std::vector<Point3D> world_points;
    transformPointCloud(point_cloud, world_T_sensor, world_points);

    profiler_->start("castRay");
    for (const auto& point : world_points) {
        cast_ray_.castRay(sensor_origin, point, voxel_map);
    }
    profiler_->stop("castRay");

    profiler_->start("updateTSDFMap");
    std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> updated_voxels;
    update(voxel_map, updated_voxels);
    profiler_->stop("updateTSDFMap");

}


void tsdfMap::update(std::unordered_map<std::string, TsdfVoxelMap>& voxel_map, std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf_voxel_map ){
    // Lets assume linear tape off for now;
    updated_tsdf_voxel_map.clear();

    for(const auto& [key, sample] : voxel_map["tsdf"]){
        // sample holds this scan's fused distance and its accumulated weight
        // (one measurement weight per ray that crossed the voxel).
        const float sdf = sample.getDistance();
        if (sdf < - truncation_distance_){
            continue;
        }
        auto it = voxels_.find(key);

        const float weight = sample.getWeight();

        if (it == voxels_.end()){
            voxels_[key] = tsdfVoxel(key, weight, sdf);
        } else {
            it->second.updateVoxel(sdf, weight);
        }
        updated_tsdf_voxel_map[key] = voxels_.at(key);
    }
#if BUILD_VISUALIZER
    // Persistent distances are in metres; publish the complete observed map.
    std::vector<TsdfMarkerVoxel> snapshot;
    snapshot.reserve(voxels_.size());
    for (const auto& [key, voxel] : voxels_) {
        Point3D center;
        key.keyToCenter(center, resolution_);
        snapshot.push_back({center, voxel.getDistance(), voxel.getWeight()});
    }
    Visualizer::getInstance().publishPendingTsdf(snapshot);
#endif
}


void tsdfMap::initSurface() {
    surface_.clear();
}

void tsdfMap::getSurface(const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf) {
    // Unique (x, y) columns touched by this scan, keyed with z = 0.
    std::unordered_set<VoxelKey, VoxelKeyHash> tsdf_xy;
    for (const auto& [key, voxel] : updated_tsdf) {
        tsdf_xy.insert(VoxelKey(key.getX(), key.getY(), 0));
    }   

    // Scan range in voxels: the full map height.
    const VoxelIndex z_min = -map_bounds_.z();
    const VoxelIndex z_max = map_bounds_.z() - 1;

    for (const auto& xy_key : tsdf_xy) {
        // Walk the column bottom-up through the full TSDF map. A surface lies
        // between vertically adjacent observed voxels where the distance goes
        // from negative (behind the surface) at z-1 to non-negative at z.
        // Later (higher) crossings overwrite earlier ones, so the highest
        // crossing in the column wins.
        bool found = false;
        float height = 0.0f;
        bool have_below = false;
        float d_below = 0.0f;

        for (VoxelIndex z = z_min; z <= z_max; ++z) {
            auto it = voxels_.find(VoxelKey(xy_key.getX(), xy_key.getY(), z));
            if (it == voxels_.end()) {
                have_below = false; // Unobserved gap: no crossing across it.
                continue;
            }

            const float d = it->second.getDistance();
            if (have_below && d_below < 0.0f && d >= 0.0f) {
                // Linear interpolation of the zero level between the two centres.
                const float z_below_center = (static_cast<float>(z - 1) + 0.5f) * resolution_;
                const float t = d_below / (d_below - d); // in (0, 1]
                height = z_below_center + t * resolution_;
                found = true;
            }
            d_below = d;
            have_below = true;
        }

        if (found) {
            surface_[xy_key] = height;
        } else {
            surface_.erase(xy_key); // Column re-observed with no surface left.
        }
    }

#if BUILD_VISUALIZER
    // The marker is replaced on every publish, so send the whole surface.
    std::vector<Point3D> surface_points;
    surface_points.reserve(surface_.size());
    for (const auto& [xy_key, height] : surface_) {
        surface_points.emplace_back((static_cast<float>(xy_key.getX()) + 0.5f) * resolution_,
                                    (static_cast<float>(xy_key.getY()) + 0.5f) * resolution_,
                                    height);
    }
    Visualizer::getInstance().publishPendingSurface(surface_points);
#endif
}
