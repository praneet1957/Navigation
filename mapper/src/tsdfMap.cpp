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
    clear_robot_footprint_ = params_->getClearRobotFootprint();
    robot_length_ = params_->getRobotLength();
    robot_width_ = params_->getRobotWidth();
    robot_ground_clearance_ = params_->getRobotGroundClearance();
    lidar_T_robot_ = params_->getRobotToLidarTransform().inverse();
    map_bounds_ = (params_->getMapBounds() / resolution_).cast<int>();
    initSurface();
}

void tsdfMap::clearRobotFootprint(const Transformation& world_T_sensor,
                                  std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf_voxel_map) {
    if (!clear_robot_footprint_ || robot_height_ <= robot_ground_clearance_) return;

    // The sensor is offset from the robot frame (and sits above the ground), so
    // recover the robot pose before placing the footprint.
    const Transformation world_T_robot = world_T_sensor * lidar_T_robot_;

    const Eigen::Matrix3f world_R_robot = world_T_robot.block<3, 3>(0, 0);
    const Point3D robot_origin = world_T_robot.block<3, 1>(0, 3);
    const float half_length = 0.5f * robot_length_;
    const float half_width = 0.5f * robot_width_;

    // The robot frame origin is taken as ground level. Voxels below the clearance are
    // left alone so the floor's zero crossing (and so the surface under the robot) survives.
    const float z_low = robot_origin.z() + robot_ground_clearance_;
    const float z_high = robot_origin.z() + robot_height_;

    // Axis-aligned world bounds of the (possibly rotated) box, in voxels.
    const float reach = std::sqrt(half_length * half_length + half_width * half_width);
    const auto to_index = [this](float v) {
        return static_cast<VoxelIndex>(std::floor(v / resolution_));
    };
    const VoxelIndex x_min = std::max(to_index(robot_origin.x() - reach), -map_bounds_.x());
    const VoxelIndex x_max = std::min(to_index(robot_origin.x() + reach), map_bounds_.x() - 1);
    const VoxelIndex y_min = std::max(to_index(robot_origin.y() - reach), -map_bounds_.y());
    const VoxelIndex y_max = std::min(to_index(robot_origin.y() + reach), map_bounds_.y() - 1);
    const VoxelIndex z_min = std::max(to_index(z_low), -map_bounds_.z());
    const VoxelIndex z_max = std::min(to_index(z_high), map_bounds_.z() - 1);

    const float free_weight = params_->getTsdfMeasurementWeight();

    for (VoxelIndex x = x_min; x <= x_max; ++x) {
        for (VoxelIndex y = y_min; y <= y_max; ++y) {
            // Test the column centre against the box in the robot frame.
            const Point3D column_center((static_cast<float>(x) + 0.5f) * resolution_,
                                        (static_cast<float>(y) + 0.5f) * resolution_,
                                        robot_origin.z());
            const Point3D in_robot = world_R_robot.transpose() * (column_center - robot_origin);
            if (std::abs(in_robot.x()) > half_length || std::abs(in_robot.y()) > half_width) continue;

            for (VoxelIndex z = z_min; z <= z_max; ++z) {
                const float z_center = (static_cast<float>(z) + 0.5f) * resolution_;
                if (z_center < z_low || z_center > z_high) continue;

                const VoxelKey key(x, y, z);
                auto it = voxels_.find(key);
                if (it == voxels_.end()) {
                    it = voxels_.emplace(key, tsdfVoxel(key, free_weight, truncation_distance_)).first;
                } else {
                    it->second.setDistance(truncation_distance_);
                }
                updated_tsdf_voxel_map[key] = it->second;
            }
        }
    }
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

    // Space occupied by the robot body is free; must run after update().
    profiler_->start("clearRobotFootprint");
    clearRobotFootprint(world_T_sensor, updated_voxels);
    profiler_->stop("clearRobotFootprint");

}


void tsdfMap::update(std::unordered_map<std::string, TsdfVoxelMap>& voxel_map, std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf_voxel_map ){
    // Lets assume linear tape off for now;
    updated_tsdf_voxel_map.clear();
    float max_weight = params_->getTsdfMaxWeight();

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
            it->second.updateVoxel(sdf, weight, max_weight);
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

void tsdfMap::getSurface(const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf, std::unordered_map<VoxelKey, float, VoxelKeyHash>& updated_surface_map) {
    // Unique (x, y) columns touched by this scan, keyed with z = 0.
    std::unordered_map<VoxelKey, std::pair<VoxelIndex, VoxelIndex>, VoxelKeyHash> columns_updated;

    for (const auto& [key, voxel] : updated_tsdf) {
        auto [it, inserted] = columns_updated.try_emplace(VoxelKey(key.getX(), key.getY(), 0), key.getZ(), key.getZ());
        if (!inserted) {
            it->second.first = std::min(it->second.first, key.getZ());
            it->second.second = std::max(it->second.second, key.getZ());
        }
    }

    // Scan range in voxels: the full map height.
    const VoxelIndex z_map_min = -map_bounds_.z();
    const VoxelIndex z_map_max = map_bounds_.z() - 1;
    updated_surface_map.clear();

    for (const auto& [xy_key, z_range] : columns_updated) {
        
        bool found      = false;
        float height    = 0.0f;
        bool have_below = false;
        float d_below   = 0.0f;
        
        for (VoxelIndex z = z_range.first - 1 ; z <= z_range.second; ++z) {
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
                break;
            }
            d_below = d;
            have_below = true;
        }

        if (found) {
            surface_[xy_key] = height;
            updated_surface_map[xy_key] = height;
        } else {
            // surface_.erase(xy_key); // Column re-observed with no surface left.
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


bool tsdfMap::getDistanceAndGradient(const Point3D& pt, float& distance, Vec3D& grad) const {
    VoxelKey vox;
    Point3D center;
    vox.worldToVoxelKey(pt, resolution_);
    vox.keyToCenter(center, resolution_);

    const VoxelIndex x = vox.getX();
    const VoxelIndex y = vox.getY();
    const VoxelIndex z = vox.getZ();

    const int u = (pt.x() >= center.x()) ? 1 : -1;
    const int v = (pt.y() >= center.y()) ? 1 : -1;
    const int w = (pt.z() >= center.z()) ? 1 : -1;

    const Vec3D frac{std::abs(pt.x() - center.x()) / resolution_,
                     std::abs(pt.y() - center.y()) / resolution_,
                     std::abs(pt.z() - center.z()) / resolution_};

    Eigen::Matrix2f C0;   
    Eigen::Matrix2f D0;  
    Eigen::Vector2f C1;   

    for (int i : {0, v}) {
        for (int j : {0, w}) {
            const VoxelKey vox_0(x,     y + i, z + j);
            const VoxelKey vox_1(x + u, y + i, z + j);

            const auto tsdf_0 = voxels_.find(vox_0);
            const auto tsdf_1 = voxels_.find(vox_1);
            if (tsdf_0 == voxels_.end() || tsdf_1 == voxels_.end() ||
                tsdf_0->second.getWeight() <= 0.0f || tsdf_1->second.getWeight() <= 0.0f) {
                return false;
            }

            const float d0 = tsdf_0->second.getDistance();
            const float d1 = tsdf_1->second.getDistance();
            C0(std::abs(i), std::abs(j)) = (1.0f - frac[0]) * d0 + frac[0] * d1;
            D0(std::abs(i), std::abs(j)) = d1 - d0;
        }
    }

    C1[0] = C0(0, 0) * (1.0f - frac[1]) + C0(1, 0) * frac[1];
    C1[1] = C0(0, 1) * (1.0f - frac[1]) + C0(1, 1) * frac[1];

    distance = C1[0] * (1.0f - frac[2]) + C1[1] * frac[2];

    const float dfz = C1[1] - C1[0];
    const float dfy = (1.0f - frac[2]) * (C0(1, 0) - C0(0, 0))
                    +         frac[2]  * (C0(1, 1) - C0(0, 1));
    const float dfx = (1.0f - frac[2]) * ((1.0f - frac[1]) * D0(0, 0) + frac[1] * D0(1, 0))
                    +         frac[2]  * ((1.0f - frac[1]) * D0(0, 1) + frac[1] * D0(1, 1));

    grad = Vec3D(u * dfx, v * dfy, w * dfz) / resolution_;
    return true;
}
