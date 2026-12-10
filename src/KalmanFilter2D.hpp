#pragma once
#include <Eigen/Dense>

using Vec6 = Eigen::Matrix<float, 6, 1>;
using Mat6 = Eigen::Matrix<float, 6, 6>;

class KalmanFilter2D {
public:
    KalmanFilter2D(Vec6 initialX, Mat6 initialP, Mat6 processNoise);

    void predict(float dt);
    void update(const Eigen::Vector2f& z, const Eigen::Matrix<float, 2, 6>& H, const Eigen::Matrix2f& R);
    Vec6 getEstimate();
    Mat6 getCovariance();

private:
    Vec6 x;   // state: [px, py, vx, vy, bx, by]  (bx, by = IMU bias)
    Mat6 P;   // covariance: how unsure we are
    Mat6 Q;   // process noise: uncertainty added each predict
};
