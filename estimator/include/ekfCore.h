#ifndef EKF_CORE
#define EKF_CORE

#include <Eigen/Dense>

template<int N>
class ExtendedKalmanFilter {
    public:
        template<typename MotionModel>
        void predict(const MotionModel& f, float dt){
            const Eigen::Matrix<float, N, N> F = f.jacobian(x_, dt);
            x_                                 = f.propagate(x_, dt);
            P_                                 = F * P_ * F.transpose() + f.processNoise(dt);
        }

        // Update with an explicit measurement noise R.
        template<typename MeasurementModel, int M>
        void update(const MeasurementModel& h, const Eigen::Matrix<float, M, 1>& z, float dt,
                    const Eigen::Matrix<float, M, M>& R) {
            const Eigen::Matrix<float, M, N> H = h.jacobian(x_);
            const Eigen::Matrix<float, M, 1> y = z - h.predict(x_);
            const Eigen::Matrix<float, M, M> S = H * P_ * H.transpose() + R;
            const Eigen::Matrix<float, N, M> K = P_ * H.transpose() * S.inverse();
            x_ += K * y;
            P_ = (Eigen::Matrix<float, N, N>::Identity() - K * H) * P_;
        }

        // Update with the model's own fixed noise.
        template<typename MeasurementModel, int M>
        void update(const MeasurementModel& h, const Eigen::Matrix<float, M, 1>& z, float dt) {
            update(h, z, dt, h.measurementNoise());
        }

        void init(const Eigen::Matrix<float, N, 1>& x0, const Eigen::Matrix<float, N, N>& P0) {
            x_ = x0;
            P_ = P0;
        }

        const Eigen::Matrix<float, N, 1>& state() const { return x_; }

        const Eigen::Matrix<float, N, N>& covariance() const { return P_; }

    private:
        Eigen::Matrix<float, N, 1> x_;
        Eigen::Matrix<float, N, N> P_;

};


#endif