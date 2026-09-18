class KalmanFilter1D {
public:
    KalmanFilter1D(float initialX, float initialP, float processNoise);
    void predict(float velocity, float dt);
    void update(float measurement, float measurementNoise);
    float getEstimate();
    float getVariance();
private:
    float x, P, Q;
};
