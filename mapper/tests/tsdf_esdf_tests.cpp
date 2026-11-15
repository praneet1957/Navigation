#include "tsdfMap.h"
#include <cmath>
#include <cstdlib>
#include <iostream>

int main() {
    tsdfMap map;
    const auto resolution = Parameter::getInstance()->getResolution();
    const Transformation pose = Transformation::Identity();
    // One return produces observed free space and a negative band behind it.
    map.processPointCloud({Point3D(1.0f, 0.025f, 0.025f)}, pose);
    const auto& esdf = map.getEsdfMap();
    if (esdf.getVoxels().empty()) {
        std::cerr << "Sensor integration produced no ESDF\n";
        return EXIT_FAILURE;
    }
    float distance;
    if (!esdf.getDistance(Point3D(0.5f,0.025f,0.025f),distance) || distance <= 0) {
        std::cerr << "Free-space ESDF query failed\n";
        return EXIT_FAILURE;
    }
    if (!esdf.getDistance(Point3D(1.0f + resolution,0.025f,0.025f),distance) || distance >= 0) {
        std::cerr << "Behind-surface ESDF query failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "TSDF to ESDF integration passed\n";
}
