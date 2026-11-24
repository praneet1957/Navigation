#include "EKF.h"

#include <algorithm>
#include <iterator>

EKF::EKF(){
    params_ = Parameter::getInstance();
    history_.set_capacity(params_->getOdomBufferSize());   
}

void EKF::processImu(const float& wz,const double& t_measured){
    std::unique_lock<std::mutex> lk(m_ekf_);

    if (!initialized_) { 
        initialize(t_measured); 
        return;
    }
    if (!predictTo(t_measured)) return;
    const double dt = t_measured - t_last_stamp_;
    profiler_->start("ekfImuUpdate");
    ekf_.update(imu_model_, Eigen::Matrix<float,1,1>(wz), dt);
    storeEstimate(t_measured);
    profiler_->stop("ekfImuUpdate");
}

void EKF::processWheelEncoders(const float& wr,const float& wl, const double& t_measured){
    std::unique_lock<std::mutex> lk(m_ekf_);

    if (!initialized_) { 
        initialize(t_measured); 
        return; 
    }
    if (!predictTo(t_measured)) return;
    const double dt = t_measured - t_last_stamp_;
    Eigen::Matrix<float,2,1> enc_measured;
    enc_measured(0, 0) = wr;
    enc_measured(1, 0) = wl;
    profiler_->start("ekfEncoderUpdate");
    ekf_.update(encoder_model_, enc_measured, dt);
    storeEstimate(t_measured);
    profiler_->stop("ekfEncoderUpdate");
}

void EKF::initialize(const double& t){
    Eigen::Matrix<float, 5, 1> x0;
    x0(0) = world_T_robot_(0, 3);                                 // x
    x0(1) = world_T_robot_(1, 3);                                 // y
    x0(2) = std::atan2(world_T_robot_(1, 0), world_T_robot_(0, 0)); // yaw
    x0(3) = twist_(5);                                            // omega (angular.z)
    x0(4) = twist_(0);                                            // v (linear.x)

    ekf_.init(x0, Eigen::Matrix<float, 5, 5>::Identity() * 1e-3f);
    {
        std::unique_lock<std::mutex> lk(m_history_);
        history_.clear();
    }
    t_last_stamp_  = t;
}

void EKF::processOdometry(const Transformation& world_T_robot, const Twist& twist, const double& t ){
    std::unique_lock<std::mutex> lk(m_ekf_);
    world_T_robot_ = world_T_robot;
    twist_ = twist;
    if (!initialized_) initialize(t);
    initialized_   = true;
}

void EKF::processScanMatching(const Transformation& world_T_robot, const Eigen::Matrix<float, 6, 6>& cov, const double& t_measured){
    std::unique_lock<std::mutex> lk(m_ekf_);
    if (!initialized_) { 
        initialize(t_measured); 
        return; 
    }
    const double dt = 0.0;
    Transformation ekf_then, ekf_now;                    // ekf then is the time when scan match results actually came and ekf now is after imu and wheel odometry update
    if (!getPoseAt(ekf_then, t_measured)) return;                 // t fell out of the history
    ekf_now = history_.back().second.T; 
    const Transformation scan_now = ekf_now * ekf_then.inverse() * world_T_robot;
    
    Eigen::Matrix<float, 3, 1> match_measured;
    match_measured(0 ,0) = scan_now(0, 3);
    match_measured(1 ,0) = scan_now(1, 3);
    match_measured(2 ,0) = std::atan2(scan_now(1, 0), scan_now(0, 0));

    //  R = the [x, y, yaw] block of the 6×6 matcher covariance (δ = ωx ωy ωz vx vy vz)
    const int idx[3] = {3, 4, 2};
    Eigen::Matrix<float, 3, 3> R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) R(i, j) = cov(idx[i], idx[j]);


    profiler_->start("ekfScanUpdate");
    ekf_.update(scan_model_, match_measured, dt, R);
    storeEstimate(t_last_stamp_);
    profiler_->stop("ekfScanUpdate");

}

bool EKF::predictTo(const double& t) {
    const double dt = t - t_last_stamp_;
    if (dt < -0.01) return false;
    if (dt <= 0.0)  return true;
    if (dt > 0.5)   { initialize(t); return false; }
    profiler_->start("ekfPredict");
    ekf_.predict(motion_model_, static_cast<float>(dt));
    profiler_->stop("ekfPredict");
    t_last_stamp_ = t;
    return true;
}


bool EKF::getLatest(Transformation& world_T_robot, Twist& robot_twist){
    std::unique_lock<std::mutex> lk(m_history_);
    if (history_.empty()) return false;
    world_T_robot = history_.back().second.T;
    robot_twist   = history_.back().second.v;
    return true;
}

bool EKF::getPoseAt(Transformation& world_T_robot, const double& t){
    std::unique_lock<std::mutex> lk(m_history_);
    if (history_.size() < 2) return false;
    const auto upper = std::lower_bound(
        history_.begin(), history_.end(), t,
        [](const std::pair<double, estimate>& entry, double stamp) { return entry.first < stamp; });

    if (upper == history_.begin() || upper == history_.end()) return false;
    

    const auto lower = std::prev(upper);
    const double t0 = lower->first;
    const double t1 = upper->first;
    const Transformation& world_T_robot_0 = lower->second.T;
    const Transformation& world_T_robot_1 = upper->second.T;

    const float a = (t1 > t0) ? static_cast<float>((t - t0) / (t1 - t0)) : 0.0f;

    // Rotation: slerp between the two quaternions. Translation: linear.
    const Eigen::Quaternionf q0(Eigen::Matrix3f(world_T_robot_0.block<3, 3>(0, 0)));
    const Eigen::Quaternionf q1(Eigen::Matrix3f(world_T_robot_1.block<3, 3>(0, 0)));

    world_T_robot = Transformation::Identity();
    world_T_robot.block<3, 3>(0, 0) = q0.slerp(a, q1).toRotationMatrix();
    world_T_robot.block<3, 1>(0, 3) =
        (1.0f - a) * world_T_robot_0.block<3, 1>(0, 3) + a * world_T_robot_1.block<3, 1>(0, 3);
    return true;

    
}
