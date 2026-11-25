#ifndef CONTROL_H
#define CONTROL_H

#include <memory>
#include <vector>
#include <unordered_map>
#include "utilities.h"
#include "VoxelKey.h"
#include "parameters.h"

using SurfaceMap = std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>;

class BaseController{
    public:
        BaseController()  = default;

        // Virtual: controllers are destroyed through shared_ptr<BaseController>.
        virtual ~BaseController() = default;

        virtual void setPath(const std::vector<VoxelKey>& path, const SurfaceMap& surface_map) = 0;

        virtual void getCommands(float& linear_velocity, float& angular_velocity) = 0;

        virtual bool isRunning() = 0;

        virtual void computeControl(const Transformation& world_T_robot, const Twist& robot_twist) = 0;

        virtual void stop() = 0;

    protected:
        static std::shared_ptr<BaseController> controller_;
};

#endif
