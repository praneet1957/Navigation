#include "elevationMap.h"
#include <cstdlib>
#include <iostream>

Parameter::Parameter() : resolution_(0.5f), octree_depth_(3) {}
std::shared_ptr<Parameter> Parameter::getInstance() {
    static auto parameters = std::make_shared<Parameter>();
    return parameters;
}

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

int main() {
    ElevationMap map;
    std::vector<Point3D> points{Point3D::Zero()};
    map.getSurfacePoints(points);
    check(points.empty(), "Unknown cells must not appear in snapshot");
    map.update_elevation(-4, -4, -1.0f);
    map.update_elevation(0, 0, 0.0f);
    map.update_elevation(3, 3, 2.0f);
    map.getSurfacePoints(points);
    check(points.size() == 3, "Expected exactly three valid cells");
    check(points[0].isApprox(Point3D(-1.75f, -1.75f, -1.0f)), "Negative keys or offset incorrect");
    check(points[1].isApprox(Point3D(0.25f, 0.25f, 0.0f)), "Zero height must remain visible");
    check(points[2].isApprox(Point3D(1.75f, 1.75f, 2.0f)), "Positive keys or height incorrect");
    map.getSurfacePoints(points);
    check(points.size() == 3, "Snapshots must replace rather than append points");
}
