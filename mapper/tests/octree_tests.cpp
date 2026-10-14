#include "octree.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

// Test-only constructor; this executable does not link production parameters.
Parameter::Parameter()
    : resolution_(1.0f), range_(10.0f), step_(1, 1, 1),
      octree_depth_(3), map_center_(0, 0, 0) {}

std::shared_ptr<Parameter> Parameter::getInstance() {
    static const auto parameters = std::make_shared<Parameter>();
    return parameters;
}

void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

float logOddsForProbability(float probability) {
    return std::log(probability / (1.0f - probability));
}

void expectProbability(Octree& tree, const VoxelKey& key,
                       int depth, float expected) {
    float actual = -1.0f;
    check(tree.getOccupancyProbability(key, actual, depth),
          "Expected node is missing");
    check(std::abs(actual - expected) < 1e-6f,
          "Unexpected occupancy probability");
}

int main(int argc, char** argv) {
    if (argc != 2) return EXIT_FAILURE;
    const std::string name(argv[1]);
    Octree tree;
    const VoxelKey key(0, 0, 0);

    if (name == "empty") {
        check(tree.getNode(key, 3) == nullptr, "Empty leaf exists");
        float p = -1.0f;
        check(!tree.getOccupancyProbability(key, p, 3),
              "Missing lookup succeeded");
        expectProbability(tree, key, 0, 0.5f);
    } else if (name == "neighbors") {
        const float initial_log_odds = logOddsForProbability(0.8f);
        check(tree.update(key, initial_log_odds), "Update failed");
        auto* original = tree.getNode(key, 3);
        check(original != nullptr, "Inserted leaf missing");
        check(tree.getNode(VoxelKey(1, 0, 0), 3) == nullptr,
              "Neighbor unexpectedly allocated");
        tree.update(VoxelKey(1, 0, 0), logOddsForProbability(0.2f));
        expectProbability(tree, key, 3, 0.8f);
        expectProbability(tree, VoxelKey(1, 0, 0), 3, 0.2f);
        tree.update(key, logOddsForProbability(0.7f) - initial_log_odds);
        check(tree.getNode(key, 3) == original, "Leaf was replaced");
        expectProbability(tree, key, 3, 0.7f);
    } else if (name == "octants") {
        for (int x : {-4, 3})
            for (int y : {-4, 3})
                for (int z : {-4, 3})
                    tree.update(VoxelKey(x, y, z),
                                logOddsForProbability(x < 0 ? 0.2f : 0.8f));
        for (int x : {-4, 3})
            for (int y : {-4, 3})
                for (int z : {-4, 3})
                    expectProbability(tree, VoxelKey(x, y, z), 3,
                                      x < 0 ? 0.2f : 0.8f);
    } else if (name == "ancestors") {
        const float occupied_log_odds = logOddsForProbability(0.9f);
        tree.update(key, occupied_log_odds);
        for (int depth = 0; depth <= 3; ++depth)
            expectProbability(tree, key, depth, 0.9f);
        tree.update(key, logOddsForProbability(0.2f) - occupied_log_odds);
        expectProbability(tree, key, 3, 0.2f);
        for (int depth = 0; depth < 3; ++depth)
            expectProbability(tree, key, depth, 0.5f);
    } else if (name == "free_children") {
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z)
                    tree.update(VoxelKey(x, y, z),
                                logOddsForProbability(0.2f));
        expectProbability(tree, key, 2, 0.2f);
        expectProbability(tree, key, 1, 0.5f);
        expectProbability(tree, key, 0, 0.5f);
    } else {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
