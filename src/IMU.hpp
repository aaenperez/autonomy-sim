#pragma once
#include <SFML/Graphics.hpp>
#include "Sensor.hpp"

class IMU : public Sensor{
    public:
        IMU(float stdDev);
        sf::Vector2f read(sf::Vector2f) override;


    private:
        float stdDev;
        sf::Vector2f drift;
};