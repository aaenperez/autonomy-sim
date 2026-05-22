#pragma once
#include <SFML/Graphics.hpp>

class IMU {
    public:
        IMU(float stdDev);
        sf::Vector2f read(sf::Vector2f);


    private:
        float stdDev;
        sf::Vector2f drift;
};