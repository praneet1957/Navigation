#include "castRay.h"
#include <cstdlib>
#include <iostream>

std::shared_ptr<Parameter> Parameter::params_;
Parameter::Parameter()
    : resolution_(1.0f), range_(10.0f), step_(Vec3D::Ones()),
      map_bounds_(100.0f, 100.0f, 100.0f) { tsdf_truncation_distance_ = 1.0f; }
std::shared_ptr<Parameter> Parameter::getInstance() {
    if (!params_) params_ = std::make_shared<Parameter>();
    return params_;
}

int main() {
    CastRay caster;
    for (float direction : {1.0f, -1.0f}) {
        std::unordered_map<std::string, TsdfVoxelMap> observations;
        const Point3D origin(0.5f, 0.5f, 0.5f);
        const Point3D end(0.5f + 3.0f * direction, 0.5f, 0.5f);
        caster.castRay(origin, end, observations);
        bool surface = false, behind = false;
        for (const auto& [key, voxel] : observations["tsdf"]) {
            Point3D center;
            voxel.keyToCenter(center, 1.0f);
            const float expected = std::min(1.0f, 3.0f - (center.x() - origin.x()) * direction);
            if (std::abs(voxel.getDistance() - expected) > 1e-5f) return EXIT_FAILURE;
            if (std::abs(voxel.getDistance()) < 1e-5f) surface = true;
            if (voxel.getDistance() < 0.0f) behind = true;
        }
        if (!surface || !behind || observations["tsdf"].size() != 5) {
            std::cerr << "Expected a finite ray containing surface and behind-surface voxels\n";
            return EXIT_FAILURE;
        }
    }
    std::unordered_map<std::string, TsdfVoxelMap> empty;
    caster.castRay(Point3D::Zero(), Point3D::Zero(), empty);
    return empty.empty() ? EXIT_SUCCESS : EXIT_FAILURE;
}
