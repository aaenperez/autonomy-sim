#include "KalmanFilter2D.hpp"

KalmanFilter2D::KalmanFilter2D(Vec6 initialX, Mat6 initialP, Mat6 processNoise) {
    x = initialX;
    P = initialP;
    Q = processNoise;
}

void KalmanFilter2D::predict(float dt) {
    Mat6 F = Mat6::Identity();   // everything stays the same by default (including the bias)...
    F(0,2) = dt;                 // ...except position moves by velocity * dt
    F(1,3) = dt;

    x = F * x;
    P = F * P * F.transpose() + Q;
}
void KalmanFilter2D::update(const Eigen::Vector2f& z, const Eigen::Matrix<float, 2, 6>& H, const Eigen::Matrix2f& R) {
    Eigen::Vector2f y = z - H * x; // the gap = sensor reading - what i expected
    Eigen::Matrix2f S = H * P * H.transpose() + R; // my uncertainty + sensor noise
    Eigen::Matrix<float, 6, 2> K = P * H.transpose() * S.inverse(); // my uncertainty / myuncertainty + sensor noise
    x = K * y + x;
    P = (Mat6::Identity() - K * H) * P;
}

Vec6 KalmanFilter2D::getEstimate() {
    return x;
}

Mat6 KalmanFilter2D::getCovariance() {
    return P;
}
