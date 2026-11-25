#include "dwaController.h"


DWAController::DWAController(){
    params_    = Parameter::getInstance();
    dv_        = params_->getLinearVelocityResolution();
    dw_        = params_->getAngularVelocityResolution();
    a_lin_max_ = params_->getMaxLinearAccel();
    a_ang_max_ = params_->getMaxAngularAccel();
    heading_cost_  = params_->getHeadingCost();
    distance_cost_ = params_->getDistanceCost();
    forward_cost_  = params_->getForwardCost();
    lookahead_distance_ = params_->getLookaheadDistance();
}

void DWAController::computeControl(const Transformation& world_T_robot, const Twist& robot_twist){
    // lets implement DWA, Not considering angular goal as of now,

    {
        std::unique_lock<std::mutex> lk(update_mutex_);
        // No path yet (or path finished): stay still.
        if (!pursuing_goal_) {
            desired_linear_vel_  = 0.0f;
            desired_angular_vel_ = 0.0f;
            return;
        }

        // Lookahead target: skip waypoints closer than the lookahead distance. Path cells are only
        // one voxel apart, and a target nearer than the trajectory length gets overshot, which
        // makes every fast trajectory end facing away from it, so DWA would pick the slowest.
        while (!goal_path_.empty() && isGoalAchieved(current_goal_, world_T_robot, lookahead_distance_)) {
            // std::queue::pop() returns void: read front() first.
            current_goal_ = goal_path_.front();
            goal_path_.pop();
        }
        // Final waypoint: stop once within the goal threshold.
        if (goal_path_.empty() && isGoalAchieved(current_goal_, world_T_robot, params_->getGoalAchievedThreshold())) {
            pursuing_goal_       = false;
            desired_linear_vel_  = 0.0;
            desired_angular_vel_ = 0.0;
            return;
        }
    
        std::pair<float, float> v_bounds;
        std::pair<float, float> w_bounds;

        float v_optimal;
        float w_optimal;
        float t_accel = 0.1;

        profiler_->start("dwaVelocityBounds");
        bool found_bounds = computeVelocityBounds(surface_map_, world_T_robot, t_accel, robot_twist, v_bounds, w_bounds);
        profiler_->stop("dwaVelocityBounds");

        bool found_pair = false;
        if (found_bounds) {
            profiler_->start("dwaOptimalVelocityPair");
            found_pair = obtainOptimalVelocityPair(surface_map_, world_T_robot, v_bounds, w_bounds, v_optimal, w_optimal);
            profiler_->stop("dwaOptimalVelocityPair");
        }

        if (found_pair){
            desired_linear_vel_  = v_optimal;
            desired_angular_vel_ = w_optimal;
        } else {
            // No feasible window, or every sampled trajectory collides: stop.
            desired_linear_vel_  = 0.0f;
            desired_angular_vel_ = 0.0f;
        }
    }
}


bool DWAController::isGoalAchieved(VoxelKey& goal, const Transformation& world_T_robot, float threshold){
    Point3D cur_pos;
    goal.keyToCenter(cur_pos, params_->getResolution());
    const float d_norm = std::hypot(world_T_robot(0, 3) - cur_pos.x(), world_T_robot(1, 3) - cur_pos.y());

    return d_norm < threshold;
}

bool DWAController::computeVelocityBounds(const SurfaceMap& surface_map, const Transformation& world_T_robot,
                                          const float& dt, const Twist& robot_twist,
                                          std::pair<float,float>& v_bound, std::pair<float,float>& w_bound) {
    const float v = robot_twist[0];
    const float w = robot_twist[5];

    // Dynamic window only (robot limits + reachable in dt). The stopping-distance check (Va)
    // is done per trajectory in obtainOptimalVelocityPair, using that trajectory's clearance:
    // the robot's own cell is often unknown (lidar blind spot under the robot), which here
    // would force v_stop = 0 and pin the robot to spinning in place.
    (void)surface_map;
    (void)world_T_robot;

    v_bound.first  = std::max(params_->getMinLinearVel(), v - a_lin_max_ * dt);
    v_bound.second = std::min(params_->getMaxLinearVel(), v + a_lin_max_ * dt);

    w_bound.first  = std::max(-params_->getMaxAngularVel(), w - a_ang_max_ * dt);
    w_bound.second = std::min( params_->getMaxAngularVel(), w + a_ang_max_ * dt);

    return v_bound.first <= v_bound.second && w_bound.first <= w_bound.second;   
}

bool DWAController::obtainOptimalVelocityPair(const SurfaceMap& surface_map, const Transformation& world_T_robot,
                                              std::pair<float,float>& v_bound, std::pair<float,float>& w_bound,
                                              float& v_optimal, float& w_optimal){

    const int v_steps = static_cast<int>( (v_bound.second - v_bound.first) / dv_);
    const int w_steps = static_cast<int>( (w_bound.second - w_bound.first) / dw_);

    const float t_horizon = params_->getDWAPlanningHorizon();
    std::vector<Eigen::Vector3f> traj;

    // Goal is the same for every sample.
    Point3D goal_point;
    current_goal_.keyToCenter(goal_point, params_->getResolution());

    // Alignment from the current pose (same for every sample): speed is only rewarded when the
    // target is roughly ahead, so a target behind makes turning in place win over driving an arc.
    const float yaw     = std::atan2(world_T_robot(1, 0), world_T_robot(0, 0));
    const float bearing = std::atan2(goal_point.y() - world_T_robot(1, 3), goal_point.x() - world_T_robot(0, 3));
    const float alignment = std::max(0.0f, std::cos(bearing - yaw));

    float v_opt    = 0.0f;
    float w_opt    = 0.0f;
    float cost_opt = std::numeric_limits<float>::lowest();   // we maximise, so start at the worst
    bool  found    = false;
    float d_min, cost;

    // Inclusive loops starting at the bound, so v_bound.first / w_bound.first are sampled too.
    for (int i = 0; i <= v_steps; i++) {
        const float v = v_bound.first + i * dv_;
        for (int j = 0; j <= w_steps; j++){
            const float w = w_bound.first + j * dw_;   // reset for every v
            profiler_->start("dwaSimulateTraj");
            simulateTraj( v , w , t_horizon , world_T_robot , traj);
            profiler_->stop("dwaSimulateTraj");

            profiler_->start("dwaCollisionCheck");
            const bool hit = traj.empty() || isPathHittingObstacle(traj, surface_map, d_min);
            profiler_->stop("dwaCollisionCheck");
            if (hit) continue;

            // Admissible (Va): must be able to stop within this trajectory's clearance.
            if (std::abs(v) > std::sqrt(2.0f * a_lin_max_ * d_min)) continue;

            const Eigen::Vector3f& end = traj.back();          // (x, y, yaw)
            const float angle_to_goal = std::atan2(goal_point.y() - end.y(), goal_point.x() - end.x());
            const float heading_error = std::atan2(std::sin(angle_to_goal - end.z()),
                                                   std::cos(angle_to_goal - end.z()));   // wrap to [-pi, pi]
            const float heading = std::abs(heading_error) / static_cast<float>(M_PI);

            calculateCostFunction(v, d_min, heading, alignment, cost);
            if (cost > cost_opt){
                cost_opt = cost;
                v_opt    = v;
                w_opt    = w;
                found    = true;
                // std::cout<<"Cost"<<cost<<std::endl;
            }
        }
    }

    v_optimal = v_opt;
    w_optimal = w_opt;
    return found;   // false: every trajectory collided
}


void DWAController::calculateCostFunction(const float& v, const float& min_distance, const float& heading,
                                          const float& alignment, float& cost){
    // Maximised: every term is larger when better.
    // heading is 0 when facing the goal, so use (1 - heading) to reward facing it.
    // Each term is normalised to [0, 1] so the weights are comparable. Raw v (<= 0.26 m/s) was
    // too small to matter, and clearance beyond 0.5 m shouldn't keep paying off.
    const float clearance = std::min(min_distance, 0.5f) / 0.5f;
    const float speed     = alignment * v / params_->getMaxLinearVel();
    cost =  distance_cost_ * clearance + heading_cost_ * (1.0f - heading) + forward_cost_ * speed ;
}


void DWAController::simulateTraj(float v_lin, float v_ang, float t_horizon, 
                                 const Transformation& world_T_robot,
                                 std::vector<Eigen::Vector3f>& traj){
    const float dt = 0.1f; // for now a parameter

    float x = world_T_robot(0, 3);
    float y = world_T_robot(1, 3);
    float theta = std::atan2(world_T_robot(1, 0), world_T_robot(0, 0));

    const int steps = static_cast<int>(std::ceil(t_horizon / dt));
    traj.clear();
    traj.reserve(steps);

    for (int i = 0; i < steps; ++i) {
        x     += v_lin * std::cos(theta) * dt;
        y     += v_lin * std::sin(theta) * dt;
        theta += v_ang * dt;
        traj.emplace_back(x, y, theta); 
    }
}

bool DWAController::isPathHittingObstacle(const std::vector<Eigen::Vector3f>& traj, 
                                          const SurfaceMap& surface_map, 
                                          float& lowest_dist_to_obs){
    // Start at the ESDF cap, not FLT_MAX: if every point is unknown the clearance stays finite
    // and can't swamp the other cost terms.
    lowest_dist_to_obs = params_->getEsdfMaxDistance();
    const float resolution = params_->getResolution();
    for (const auto& point : traj){
        VoxelKey voxel;
        voxel.worldToVoxelKey(point[0], point[1], 0.0f, resolution);
        voxel = VoxelKey(voxel.getX(), voxel.getY(), 0);   // surface map is keyed with z = 0
        const auto it = surface_map.find(voxel);
        if (it == surface_map.end()) continue;            // unknown space: treat as open
        if (it->second.second < 0.1f) return true;           // for now a constant
        lowest_dist_to_obs = std::min(lowest_dist_to_obs, it->second.second);
    }
    return false;
}

