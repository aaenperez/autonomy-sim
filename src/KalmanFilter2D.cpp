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

Eigen::Vector4f KalmanFilter2D::getEstimate() {
    return x;
}

Eigen::Matrix4f KalmanFilter2D::getCovariance() {
    return P;
}