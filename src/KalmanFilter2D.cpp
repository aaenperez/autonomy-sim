#include "KalmanFilter2D.hpp"

KalmanFilter2D::KalmanFilter2D(Eigen::Vector4f initialX, Eigen::Matrix4f initialP, Eigen::Matrix4f processNoise) {
    x = initialX;
    P = initialP;
    Q = processNoise;
}

void KalmanFilter2D::predict(float dt) {
    Eigen::Matrix4f F = Eigen::Matrix4f::Identity();
    F(0,2) = dt;
    F(1,3) = dt;

    x = F * x;
    P = F * P * F.transpose() + Q;
}
void KalmanFilter2D::update(const Eigen::Vector2f& z, const Eigen::Matrix<float, 2, 4>& H, const Eigen::Matrix2f& R) {
    Eigen::Vector2f y = z - H * x; // the gap = gps reading - what i expected
    Eigen::Matrix2f S = H * P * H.transpose() + R; // gps uncertainty + sensor noise
    Eigen::Matrix<float, 4, 2> K = P * H.transpose() * S.inverse(); // my uncertainty / myuncertainty + sensor noise
    x = K * y + x;
    P = (Eigen::Matrix4f::Identity() - K * H) * P;
}

Eigen::Vector4f KalmanFilter2D::getEstimate() {
    return x;
}

Eigen::Matrix4f KalmanFilter2D::getCovariance() {
    return P;
}