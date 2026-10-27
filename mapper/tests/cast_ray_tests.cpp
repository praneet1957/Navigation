#include "castRay.h"
#include <cstdlib>
#include <iostream>
#include <string>

// Test-only Parameter implementation: do not link the production parameters
// library into this executable. Isolates traversal from YAML/ROS configuration.
std::shared_ptr<Parameter> Parameter::params_;
Parameter::Parameter()
        : resolution_(1.0f), range_(10.0f), step_(1.0f, 1.0f, 1.0f),
            map_bounds_(100.0f, 100.0f, 100.0f) {}
std::shared_ptr<Parameter> Parameter::getInstance() {
    if (!params_) params_ = std::make_shared<Parameter>();
    return params_;
}

void expectKeys(const VoxelKeySet& actual,
                const std::vector<VoxelKey>& expected, const char* label) {
    if (actual == VoxelKeySet(expected.begin(), expected.end())) return;
    std::cerr << label << " mismatch\nExpected:";
    for (const auto& k : expected)
        std::cerr << " (" << k.getX() << ',' << k.getY() << ',' << k.getZ() << ')';
    std::cerr << "\nActual:";
    for (const auto& k : actual)
        std::cerr << " (" << k.getX() << ',' << k.getY() << ',' << k.getZ() << ')';
    std::cerr << '\n';
    std::exit(EXIT_FAILURE);
}

int main(int argc, char** argv) {
    if (argc != 2) return EXIT_FAILURE;
    const std::string name(argv[1]);
    Point3D origin(0.5f, 0.5f, 0.5f), end = origin;
    std::vector<VoxelKey> expected_free, expected_hit;

    if (name == "positive_x") {
        end.x() = 3.5f;
        expected_free = {{0,0,0}, {1,0,0}, {2,0,0}};
        expected_hit = {{3,0,0}};
    } else if (name == "positive_y") {
        end.y() = 3.5f;
        expected_free = {{0,0,0}, {0,1,0}, {0,2,0}};
        expected_hit = {{0,3,0}};
    } else if (name == "positive_z") {
        end.z() = 3.5f;
        expected_free = {{0,0,0}, {0,0,1}, {0,0,2}};
        expected_hit = {{0,0,3}};
    } else if (name == "negative_x") {
        end.x() = -2.5f;
        expected_free = {{0,0,0}, {-1,0,0}, {-2,0,0}};
        expected_hit = {{-3,0,0}};
    } else if (name == "negative_y") {
        end.y() = -2.5f;
        expected_free = {{0,0,0}, {0,-1,0}, {0,-2,0}};
        expected_hit = {{0,-3,0}};
    } else if (name == "negative_z") {
        end.z() = -2.5f;
        expected_free = {{0,0,0}, {0,0,-1}, {0,0,-2}};
        expected_hit = {{0,0,-3}};
    } else if (name == "same_voxel") {
        end = Point3D(0.8f, 0.7f, 0.6f);
        expected_hit = {{0,0,0}};
    } else if (name == "zero_length") {
        expected_hit = {{0,0,0}};
    } else if (name == "boundary_start") {
        origin.x() = 0.0f;
        end.x() = 2.5f;
        expected_free = {{0,0,0}, {1,0,0}};
        expected_hit = {{2,0,0}};
    } else if (name == "negative_boundary") {
        origin.x() = 0.0f;
        end.x() = -2.5f;
        expected_free = {{0,0,0}, {-1,0,0}, {-2,0,0}};
        expected_hit = {{-3,0,0}};
    } else if (name == "negative_oblique") {
        origin = Point3D(2.75f, 1.25f, 0.5f);
        end = Point3D(0.25f, 0.25f, 0.5f);
        expected_free = {{2,1,0}, {2,0,0}, {1,0,0}};
        expected_hit = {{0,0,0}};
    } else if (name == "oblique") {
        // Unequal crossing times: no corner-tie policy is required here.
        origin = Point3D(0.25f, 0.25f, 0.5f);
        end = Point3D(2.75f, 1.25f, 0.5f);
        expected_free = {{0,0,0}, {1,0,0}, {2,0,0}};
        expected_hit = {{2,1,0}};
    } else return EXIT_FAILURE;

    std::unordered_map<std::string, VoxelKeySet> voxel_map;
    auto& free_cells = voxel_map["unoccupied"];
    auto& hit_cells = voxel_map["occupied"];
    CastRay caster;
    caster.castRay(origin, end, voxel_map);
    expectKeys(free_cells, expected_free, "Free cells");
    expectKeys(hit_cells, expected_hit, "Occupied cells");
    // Repeating a ray must not duplicate keys.
    caster.castRay(origin, end, voxel_map);
    expectKeys(free_cells, expected_free, "Repeated free cells");
    expectKeys(hit_cells, expected_hit, "Repeated occupied cells");

    // A disjoint second ray must preserve all results from the first ray.
    caster.castRay(Point3D(10.5f, 10.5f, 10.5f),
                   Point3D(12.5f, 10.5f, 10.5f), voxel_map);
    expected_free.emplace_back(10, 10, 10);
    expected_free.emplace_back(11, 10, 10);
    expected_hit.emplace_back(12, 10, 10);
    expectKeys(free_cells, expected_free, "Accumulated free cells");
    expectKeys(hit_cells, expected_hit, "Accumulated occupied cells");
    return EXIT_SUCCESS;
}
