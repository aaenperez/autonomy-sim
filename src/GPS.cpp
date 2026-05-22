#include "GPS.hpp"
#include <SFML/Graphics.hpp>
#include <random>

// adding noise via GPS to accurately estimate position
GPS::GPS(float std) {
    stdDev = std;
}

sf::Vector2f GPS::read(sf::Vector2f truePos) {

    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<float> dist(0.f, stdDev);

    return {truePos.x + dist(gen), truePos.y + dist(gen)};
}
