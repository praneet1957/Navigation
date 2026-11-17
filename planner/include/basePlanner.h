#ifndef BASE_PLANNER_H
#define BASE_PLANNER_H

#include "utilities.h"
#include "parameters.h"
#include "VoxelKey.h"


class BasePlanner {
    public:
        BasePlanner() = default;
        virtual ~BasePlanner() = default;

        virtual bool planPath(const std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& map, const Point3D& start, const Point3D& goal, const bool flg_new_goal) = 0;

        virtual bool getPath(std::vector<VoxelKey>& path) = 0;

    private:
        std::vector<VoxelKey> path_;    


};

#endif