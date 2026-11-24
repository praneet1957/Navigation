#ifndef EKF_H
#define EKF_H

#include "baseEstimator.h"
#include "ekfCore.h"
#include "models.h"
#include "profiler.h"

#include <Eigen/Geometry>
#include <boost/circular_buffer.hpp>
#include <mutex>

struct estimate {
    Transformation T;
    Twist v;
};

class EKF : public Estimator {
    public:
        EKF();

        ~EKF() = default;

        void processImu(const float& wz, const double& t_measured) override;

        void processWheelEncoders(const float& wr,const float& wl, const double& t_measured) override;

        bool getPoseAt(Transformation& world_T_robot, const double& t) override;

        bool getLatest(Transformation& world_T_robot, Twist& robot_twist) override;

        void processOdometry(const Transformation& world_T_robot, const Twist& twist, const double& t ) override;

        void processScanMatching(const Transformation& world_T_robot, const Eigen::Matrix<float, 6, 6>& cov, const double& t_measured) override;

        static std::shared_ptr<Estimator> getInstance(){
            if (estimator_ == nullptr){
                estimator_ = std::make_shared<EKF>();
            }

            return estimator_;
        }
        
    private:
        ExtendedKalmanFilter<5> ekf_;
        UniCycleMotionModel motion_model_;
        EncoderMeasurementModel encoder_model_;
        ImuMeasurementModel imu_model_;
        ScanMeasurementModel scan_model_;
        std::shared_ptr<Parameter> params_;
        boost::circular_buffer<std::pair<double, estimate>> history_;
        bool initialized_ = false;
        double t_last_stamp_ = 0.0;
        Transformation world_T_robot_ = Transformation::Identity();
        Twist twist_ = Twist::Zero();
        std::mutex m_history_;
        std::mutex m_ekf_;
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();

        void initialize(const double& t);

        bool predictTo(const double& t) override;

        void storeEstimate(double t){
            // state: [x, y, theta, omega, v]
            const Eigen::Matrix<float, 5, 1>& x = ekf_.state();

            world_T_robot_(0, 3) = x(0);
            world_T_robot_(1, 3) = x(1);
            world_T_robot_.block<3, 3>(0, 0) =
                Eigen::AngleAxisf(x(2), Eigen::Vector3f::UnitZ()).toRotationMatrix();

            // twist [vx, vy, vz, wx, wy, wz]: overwrite only v and omega
            twist_(0) = x(4);
            twist_(5) = x(3);

            estimate est;
            est.T = world_T_robot_;
            est.v = twist_;
            {
                std::unique_lock<std::mutex> lk(m_history_);
                history_.push_back({t, est});
            }
        }
};

#endif