#include "esdfMap.h"
#include "profiler.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif

std::shared_ptr<esdfMap> esdfMap::esdf_map_= nullptr;

esdfMap::esdfMap(){
    params_               = Parameter::getInstance();
    truncation_distance_  = params_->getTruncationDistance();
    max_distance_         = params_->getEsdfMaxDistance();
    resolution_          = params_->getResolution();
    map_bounds_           = (params_->getMapBounds()/ resolution_).cast<int>();
    step_cost_            = { resolution_, std::sqrt(2.0f) * resolution_, std::sqrt(3.0f) * resolution_ };

}

void esdfMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor){
   // will implement later

}

void esdfMap::update(const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& tsdf_map){
    const auto profiler = Profiler::getInstance();
    profiler->start("esdfInitialize");
    lower_queue_ = std::queue<VoxelKey>();
    raise_queue_ = std::queue<VoxelKey>();
    // raise_pops_ = 0;
    // lower_pops_ = 0;

    for (const auto& [vox, tsdf] : tsdf_map){
        // std::cout << "Updating ESDF for voxel: (" << vox.getX() << ", " << vox.getY() << ", " << vox.getZ() << ") with TSDF distance: " << tsdf.getDistance() << std::endl;
        auto it = voxels_.find(vox);

        if (it == voxels_.end()) {
            voxels_.emplace(vox, esdfVoxel(vox, 0.0f));
            it = voxels_.find(vox);
        }

        esdfVoxel& esdf = it->second;

        if (isFixed(tsdf)){
            // Inside the TSDF band: the distance comes straight from the TSDF and
            // propagation must never overwrite it.
            esdf.setFixedStatus(true);
            esdf.setParentDir(Eigen::Vector3i::Zero());

            if (std::abs(esdf.getDistance() - tsdf.getDistance()) < 0.005) continue;

            if (esdf.getDistance() > tsdf.getDistance()  || !esdf.isObserved()){
                esdf.setObservedStatus(true);
                esdf.updateDistance(tsdf.getDistance());
                insertLower(esdf);

            } else {
                esdf.updateDistance(tsdf.getDistance());
                insertLower(esdf);
                insertRaise(esdf);
            }

        } else {
            if (esdf.isFixed()){
                // Left the band: becomes a free voxel again and its dependants
                // must be re-derived.
                esdf.setFixedStatus(false);
                esdf.setObservedStatus(true);
                esdf.updateDistance(sign(tsdf.getDistance()) * max_distance_);
                insertRaise(esdf);

            } else if (!esdf.isObserved()){
                esdf.setObservedStatus(true);
                esdf.updateDistance(sign(tsdf.getDistance()) * max_distance_);
                esdf.setParentDir(Eigen::Vector3i::Zero());
                insertNeighboursLower(esdf);

            }
        }
    }
    profiler->stop("esdfInitialize");
    profiler->start("esdfRaiseQueue");
    processRaiseQueue();
    profiler->stop("esdfRaiseQueue");
    profiler->start("esdfLowerQueue");
    processLowerQueue();
    profiler->stop("esdfLowerQueue");
    // std::cout << "ESDF pops: raise=" << raise_pops_ << " lower=" << lower_pops_
    //           << " (updated tsdf=" << tsdf_map.size() << ", esdf voxels=" << voxels_.size() << ")"
    //           << std::endl;
    

#if BUILD_VISUALIZER
    profiler->start("esdfMarkerSnapshot");
    std::vector<EsdfMarkerVoxel> snapshot;
    snapshot.reserve(voxels_.size());
    for (const auto& [key, voxel] : voxels_) {
        Point3D center;
        key.keyToCenter(center, resolution_);
        snapshot.push_back({center, voxel.getDistance(), voxel.isObserved()});
    }
    profiler->stop("esdfMarkerSnapshot");
    profiler->start("esdfMarkerPublish");
    Visualizer::getInstance().publishPendingEsdf(snapshot);
    profiler->stop("esdfMarkerPublish");
#endif

}


void esdfMap::processRaiseQueue(){
    while(raise_queue_.size() != 0){
        const VoxelKey key = raise_queue_.front();
        raise_queue_.pop();
        raise_pending_.erase(key);
        // ++raise_pops_;
        auto current = voxels_.find(key);
        if (current == voxels_.end()) continue;
        esdfVoxel& esdf = current->second;

        // A fixed voxel keeps its TSDF distance; it is only here so that the
        // voxels that derived their distance from it get invalidated below.
        if (!esdf.isFixed()) {
            esdf.updateDistance(sign(esdf.getDistance()) * max_distance_);
            esdf.setParentDir(Eigen::Vector3i::Zero());
        }

        std::vector<Neighbor> neighbors;
        esdf.getNeighbors(map_bounds_, neighbors);

        for (const auto& [neigbor_vox, dir] : neighbors){

            auto neighbor = voxels_.find(neigbor_vox);
            if (neighbor == voxels_.end()) continue;
            auto& neigbor_esdf_vox = neighbor->second;

            if(dir == -neigbor_esdf_vox.getParentDir()){
                insertRaise(neigbor_esdf_vox);
            } else {
                insertLower(neigbor_esdf_vox);
            }
        }
    }
}

void esdfMap::processLowerQueue(){
    while(lower_queue_.size() != 0){

        const VoxelKey key = lower_queue_.front();
        lower_queue_.pop();
        lower_pending_.erase(key);
        // ++lower_pops_;
        auto current = voxels_.find(key);
        if (current == voxels_.end()) continue;
        esdfVoxel& esdf = current->second;

        std::vector<Neighbor> neighbors;
        esdf.getNeighbors(map_bounds_, neighbors);

        for (const auto& [neigbor_vox, dir] : neighbors){

            auto neighbor = voxels_.find(neigbor_vox);
            if (neighbor == voxels_.end() || !neighbor->second.isObserved() || neighbor->second.isFixed()) continue;
            auto& neigbor_esdf_vox = neighbor->second;

            const float dist = step_cost_[std::abs(dir.x()) + std::abs(dir.y()) + std::abs(dir.z()) - 1];

            if((neigbor_esdf_vox.getDistance() > 0) && ((esdf.getDistance() + dist) < neigbor_esdf_vox.getDistance())){
                neigbor_esdf_vox.updateDistance(esdf.getDistance() + dist);
                neigbor_esdf_vox.setParentDir(-dir);
                insertLower(neigbor_esdf_vox);

            } else if ((neigbor_esdf_vox.getDistance() < 0) && ((esdf.getDistance() - dist) > neigbor_esdf_vox.getDistance())) {
                neigbor_esdf_vox.updateDistance(esdf.getDistance() - dist);
                neigbor_esdf_vox.setParentDir(-dir);
                insertLower(neigbor_esdf_vox);
            }
        }
    }
}


void esdfMap::getSurface(const std::unordered_map<VoxelKey, float, VoxelKeyHash>& updated_tsdf_surface_map, std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& updated_esdf_surface_map) {
    updated_esdf_surface_map.clear();
    int robot_height_in_voxels = static_cast<int>(params_->getRobotHeight() / resolution_);
    
    for (const auto& [key, height] : updated_tsdf_surface_map){
        int z_voxel =  height / resolution_;
        float distance = 10000.0f; 

        for (int z = z_voxel + 1; z < z_voxel + robot_height_in_voxels; ++z) {
            VoxelKey robot_voxel(key.getX(), key.getY(), z);
            auto robot_it = voxels_.find(robot_voxel);
            if (robot_it == voxels_.end()) continue;
            if (robot_it->second.getParentDir()[2] == -1) continue; 
            distance = std::min(distance, robot_it->second.getDistance());  
        }

        surface_[key] = std::make_pair(height, distance);
        updated_esdf_surface_map[key] = std::make_pair(height, distance);
    }

#if BUILD_VISUALIZER
    // Elevation surface coloured by clearance. The marker is replaced on every publish, so send all.
    std::vector<EsdfMarkerVoxel> cells;
    cells.reserve(surface_.size());
    for (const auto& [key, cell] : surface_) {
        EsdfMarkerVoxel marker_cell;
        marker_cell.center = Point3D((static_cast<float>(key.getX()) + 0.5f) * resolution_,
                                     (static_cast<float>(key.getY()) + 0.5f) * resolution_,
                                     cell.first);
        marker_cell.distance = cell.second;
        marker_cell.observed = cell.second < 10000.0f; // 10000 = no ESDF voxel found in the column.
        cells.push_back(marker_cell);
    }
    Visualizer::getInstance().publishPendingEsdfSurface(cells);
#endif
}




