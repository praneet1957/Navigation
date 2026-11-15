#include "esdfMap.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

void require(bool condition, const char* message) {
    if (!condition) { std::cerr << message << '\n'; std::exit(EXIT_FAILURE); }
}
void add(EsdfMap::TsdfStorage& map, int x, int y, int z, float distance, float weight = 1) {
    const VoxelKey key(x,y,z);
    map.emplace(key, tsdfVoxel(key, weight, distance));
}
float distanceAt(const EsdfMap& map, int x, int y, int z) {
    EsdfVoxel result;
    require(map.getVoxel(VoxelKey(x,y,z), result), "Missing observed ESDF voxel");
    return result.distance;
}
int main() {
    bool rejected = false;
    try { EsdfMap invalid(0); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Invalid resolution accepted");
    EsdfMap map(1.0f);
    EsdfMap::TsdfStorage tsdf;
    map.update(tsdf);
    float value = 123;
    require(!map.getDistance(Point3D::Zero(), value) && value == 123, "Unknown modified query");
    // Plane x=1.25, crossing between centers at .5 and 1.5.
    for (int x=-2; x<=4; ++x) add(tsdf, x,0,0, x + .5f - 1.25f);
    map.update(tsdf);
    for (int x=-2; x<=4; ++x)
        require(std::abs(distanceAt(map,x,0,0) - (x + .5f - 1.25f)) < 1e-5f, "Signed plane distance");
    EsdfVoxel voxel;
    require(map.getVoxel(VoxelKey(0,0,0), voxel) && (voxel.gradient - Point3D::UnitX()).norm()<1e-5f,
            "Signed gradient incorrect");
    require(!map.getVoxel(VoxelKey(0,1,0), voxel), "Unknown space filled");
    // Brute-force oracle for Euclidean distances, including disconnected observations.
    tsdf.clear();
    add(tsdf, -3,2,1,0); add(tsdf, 4,-1,-2,0); add(tsdf, 0,0,0,0);
    const Point3D seeds[] = {Point3D(-3,2,1), Point3D(4,-1,-2), Point3D(0,0,0)};
    for (int x=-5; x<=5; ++x) for (int y=-4; y<=4; ++y) for(int z=-3; z<=3; ++z)
        if (tsdf.find(VoxelKey(x,y,z)) == tsdf.end()) add(tsdf,x,y,z,1);
    add(tsdf, 30,0,0,1,0);
    map.update(tsdf);
    for (const auto& [key, sample] : tsdf) {
        if (sample.getWeight() == 0) continue;
        float expected = std::numeric_limits<float>::infinity();
        const Point3D p(key.getX(),key.getY(),key.getZ());
        for (const auto& seed : seeds) expected = std::min(expected,(p-seed).norm());
        require(std::abs(distanceAt(map,key.getX(),key.getY(),key.getZ())-expected)<1e-5f,
                "KD tree disagrees with Euclidean brute force");
    }
    require(!map.getVoxel(VoxelKey(30,0,0),voxel), "Zero weight included");
    require(!map.getDistance(Point3D(std::numeric_limits<float>::infinity(),0,0),value), "Invalid query accepted");
    // Removal must discard old distances, not retain a deleted obstacle.
    tsdf.clear(); add(tsdf, 0,0,0,1);
    map.update(tsdf);
    require(map.getVoxels().empty(), "Stale surface retained");
    tsdf.clear(); add(tsdf, 2,0,0,0); add(tsdf,0,0,0,1);
    map.update(tsdf);
    require(std::abs(distanceAt(map,0,0,0)-2)<1e-5f,"Moved surface not updated");
    std::cout << "ESDF tests passed\n";
}
