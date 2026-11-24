#ifndef ESTIMATOR_MODELS
#define ESTIMATOR_MODELS

#include <Eigen/Dense>
#include <cmath>

struct UniCycleMotionModel {
    // x, y, theta, omega, v
    Eigen::Matrix<float, 5, 1> propagate(const Eigen::Matrix<float, 5, 1>& x, float dt) const;
    Eigen::Matrix<float, 5, 5> jacobian(const Eigen::Matrix<float, 5, 1>& x, float dt) const;
    Eigen::Matrix<float, 5, 5> processNoise(float dt) const;

    float sigma_xy    = 0.01f;  //    position model error (slip)
    float sigma_theta = 0.01f;  //    heading model error
    float sigma_alpha = 0.2f;   //    angular acceleration noise 
    float sigma_a     = 0.5f;   //    linear acceleration noise 
};


struct EncoderMeasurementModel {
    Eigen::Matrix<float, 2, 1> predict(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 2, 5> jacobian(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 2, 2> measurementNoise() const;
    float sigma_enc   = 0.3f;
    float L           = 0.287f / 2.0f;   // half wheel separation (m) 
    float r           = 0.033f;          // wheel radius (m)
};


struct ImuMeasurementModel {
    Eigen::Matrix<float, 1, 1> predict(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 1, 5> jacobian(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 1, 1> measurementNoise() const;
    float sigma_imu   = 0.003f;
};

struct ScanMeasurementModel {
    Eigen::Matrix<float, 3, 1> predict(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 3, 5> jacobian(const Eigen::Matrix<float, 5, 1>& x) const;
    Eigen::Matrix<float, 3, 3> measurementNoise(const Eigen::Matrix<float, 3, 3>& cov ) const;

};


inline Eigen::Matrix<float, 5, 1> UniCycleMotionModel::propagate(const Eigen::Matrix<float, 5, 1>& x, const float dt) const {
    Eigen::Matrix<float, 5, 1> x_n;
    // x, y, theta, omega, v

    x_n(0) = x(0) + x(4) * std::cos(x(2)) * dt;
    x_n(1) = x(1) + x(4) * std::sin(x(2)) * dt;
    x_n(2) = x(2) + x(3) * dt;
    x_n(2) = std::atan2(std::sin(x_n(2)), std::cos(x_n(2))); // wrapping theta

    x_n(3) = x(3) ; // for now modelling accelerations as noise
    x_n(4) = x(4) ;
    return x_n;
}

inline Eigen::Matrix<float, 5, 5> UniCycleMotionModel::jacobian(const Eigen::Matrix<float, 5, 1>& x, const float dt) const {
    Eigen::Matrix<float, 5, 5> F = Eigen::Matrix<float, 5, 5>::Identity() ;
    // x, y, theta, omega, v
    F(0, 2) = -x(4) * std::sin(x(2)) * dt;
    F(0, 4) = std::cos(x(2)) * dt;

    F(1, 2) = x(4) * std::cos(x(2)) * dt;
    F(1, 4) = std::sin(x(2)) * dt;

    F(2, 3) = dt;
    return F;
}

inline Eigen::Matrix<float, 5, 5> UniCycleMotionModel::processNoise(const float dt) const {
    Eigen::Matrix<float, 5, 5> Q = Eigen::Matrix<float, 5, 5>::Zero();
    Q(0,0) = sigma_xy    * sigma_xy    * dt;
    Q(1,1) = sigma_xy    * sigma_xy    * dt;
    Q(2,2) = sigma_theta * sigma_theta * dt;
    Q(3,3) = sigma_alpha * sigma_alpha * dt;   // ω random walk
    Q(4,4) = sigma_a     * sigma_a     * dt;   // v random walk
    return Q;
}


inline Eigen::Matrix<float, 2, 1> EncoderMeasurementModel::predict(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 2, 1> z;
    z(0, 0) = (x(4) + x(3) * L ) / r;  // the right wheel speed
    z(1, 0) = (x(4) - x(3) * L ) / r;  // the left  wheel speed
    // z(0, 0) = x(3); // w
    // z(1, 0) = x(4); // v
    return z;
}

inline Eigen::Matrix<float, 2, 5> EncoderMeasurementModel::jacobian(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 2, 5> H = Eigen::Matrix<float, 2, 5>::Zero();
    H(0, 3) = L / r;
    H(0, 4) = 1 / r;

    H(1, 3) = -L / r;
    H(1, 4) = 1 / r;
    // H(0, 3) = 1;
    // H(1, 4) = 1;
    return H;
}

inline Eigen::Matrix<float, 2, 2> EncoderMeasurementModel::measurementNoise() const {
    Eigen::Matrix<float, 2, 2> G = Eigen::Matrix<float, 2, 2>::Zero();
    G(0, 0) = sigma_enc * sigma_enc;
    G(1, 1) = sigma_enc * sigma_enc;
    return G;
}

inline Eigen::Matrix<float, 1, 1> ImuMeasurementModel::predict(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 1, 1> z;
    z(0, 0) = x(3); // omega
    return z;
}

inline Eigen::Matrix<float, 1, 5> ImuMeasurementModel::jacobian(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 1, 5> H = Eigen::Matrix<float, 1, 5>::Zero();
    H(0, 3) = 1;
    return H;
}

inline Eigen::Matrix<float, 1, 1> ImuMeasurementModel::measurementNoise() const {
    Eigen::Matrix<float, 1, 1> G = Eigen::Matrix<float, 1, 1>::Zero();
    G(0, 0) = sigma_imu * sigma_imu;
    return G;
}

inline Eigen::Matrix<float, 3, 1> ScanMeasurementModel::predict(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 3, 1> z;
    z(0, 0) = x(0);
    z(1, 0) = x(1);
    z(2, 0) = x(2);
    return z;
}

inline Eigen::Matrix<float, 3, 5> ScanMeasurementModel::jacobian(const Eigen::Matrix<float, 5, 1>& x) const {
    Eigen::Matrix<float, 3, 5> H = Eigen::Matrix<float, 3, 5>::Zero();
    H(0, 0) = 1;
    H(1, 1) = 1;
    H(2, 2) = 1;
    return H;
}

inline Eigen::Matrix<float, 3, 3> ScanMeasurementModel::measurementNoise(const Eigen::Matrix<float, 3, 3>& cov) const {
    Eigen::Matrix<float, 3, 3> G = Eigen::Matrix<float, 3, 3>::Zero();
    return G;
}


#endif
