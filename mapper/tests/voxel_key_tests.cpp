#include "VoxelKey.h"
#include <cstdlib>
#include <limits>
#include <string>

namespace {
void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

void constructors() {
    check(VoxelKey() == VoxelKey(0, 0, 0), "default key must be zero");
    const VoxelKey key(-2, 3, 4);
    check(key.getX() == -2 && key.getY() == 3 && key.getZ() == 4,
          "constructor/getters must preserve coordinates");
    check(!(key == VoxelKey(-1, 3, 4)), "equality must compare X");
    check(!(key == VoxelKey(-2, 4, 4)), "equality must compare Y");
    check(!(key == VoxelKey(-2, 3, 5)), "equality must compare Z");
}

void conversion() {
    const Point3D point(0.74f, -0.01f, -0.76f);
    VoxelKey vector_key, scalar_key;
    vector_key.worldToVoxelKey(point, 0.25f);
    scalar_key.worldToVoxelKey(point.x(), point.y(), point.z(), 0.25f);
    check(vector_key == VoxelKey(2, -1, -4), "conversion must floor negative coordinates");
    check(scalar_key == vector_key, "conversion overloads must agree");
}

void boundaries() {
    VoxelKey key;
    key.worldToVoxelKey(Point3D(0.0f, 0.5f, -0.5f), 0.5f);
    check(key == VoxelKey(0, 1, -1), "exact boundaries belong to the floor-indexed cell");
    const float inf = std::numeric_limits<float>::infinity();
    key.worldToVoxelKey(Point3D(std::nextafter(0.5f, -inf),
                               std::nextafter(-0.5f, -inf),
                               std::nextafter(-0.5f, inf)), 0.5f);
    check(key == VoxelKey(0, -2, -1), "positions adjacent to boundaries must use correct cells");
}

void centers() {
    Point3D center;
    VoxelKey(-2, 0, 3).keyToCenter(center, 0.25f);
    check((center - Point3D(-0.375f, 0.125f, 0.875f)).norm() < 1e-6f,
          "center must scale both index and half-cell offset");
}

void round_trip() {
    for (float resolution : {0.1f, 0.25f, 1.0f}) {
        for (int x = -8; x <= 8; ++x) {
            for (int y = -8; y <= 8; ++y) {
                for (int z = -8; z <= 8; ++z) {
                    const VoxelKey original(x, y, z);
                    Point3D center;
                    original.keyToCenter(center, resolution);
                    VoxelKey recovered;
                    recovered.worldToVoxelKey(center, resolution);
                    check(recovered == original, "key-center-key round trip must preserve key");
                }
            }
        }
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return EXIT_FAILURE;
    const std::string name(argv[1]);
    if (name == "constructors") constructors();
    else if (name == "conversion") conversion();
    else if (name == "boundaries") boundaries();
    else if (name == "centers") centers();
    else if (name == "round_trip") round_trip();
    else return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
