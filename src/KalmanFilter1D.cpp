#include "KalmanFilter1D.hpp"

KalmanFilter1D::KalmanFilter1D(float initialX, float initialP, float processNoise) {
    x = initialX;
    P = initialP;
    Q = processNoise;
}


void KalmanFilter1D::predict(float velocity, float dt) {
    x = x + velocity * dt; // current estimate + speed * time
    P = P + Q; // every prediction made without fresh measurement adds uncertainty
}

void KalmanFilter1D::update(float measurement, float measurementNoise) {
    float K = P / (P + measurementNoise); // Kalman Gain: how much to trust measurement vs current estimate
    x = x + K * (measurement - x); // gap between expected and what observed
    P = (1-K) * P; // shrinks the uncertainty-> incorporating a real measurement makes us more confident than the prediction

}

float KalmanFilter1D::getEstimate() {
    return x;
}

float KalmanFilter1D::getVariance() {
    return P;
}
