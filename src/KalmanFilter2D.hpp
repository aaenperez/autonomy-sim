#pragma once
#include <Eigen/Dense>

class KalmanFilter2D {
public:
    KalmanFilter2D(Eigen::Vector4f initialX, Eigen::Matrix4f initialP, Eigen::Matrix4f processNoise);

    void predict(float dt);
    void update(const Eigen::Vector2f& z, const Eigen::Matrix<float, 2, 4>& H, const Eigen::Matrix2f& R);
    Eigen::Vector4f getEstimate();
    Eigen::Matrix4f getCovariance();

private:
    Eigen::Vector4f x;   // state: [px, py, vx, vy]
    Eigen::Matrix4f P;   // covariance: how unsure we are
    Eigen::Matrix4f Q;   // process noise: uncertainty added each predict
};
