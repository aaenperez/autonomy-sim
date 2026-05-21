#pragma once

#include <SFML/Graphics.hpp>
#include <vector>
#include "Obstacle.hpp"

class Lidar {
public:
    Lidar(float maxRange, int numRays);
    void update(sf::Vector2f center, std::vector<Obstacle>& obstacles);
    void draw(sf::RenderWindow& window, sf::Vector2f center);

private:
    float maxRange;
    int numRays;
    std::vector<sf::Vector2f> endpoints;
};