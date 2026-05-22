#include "IMU.hpp"
#include <SFML/Graphics.hpp>
#include <random>

IMU::IMU(float std) {
    stdDev = std;
    drift = {0.0, 0.0};
}

sf::Vector2f IMU::read(sf::Vector2f trueVelo) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<float> dist(0.f, stdDev);

    drift.x += dist(gen);
    drift.y += dist(gen);
    return {trueVelo.x + drift.x, trueVelo.y + drift.y};
}