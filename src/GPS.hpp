#pragma once
#include <SFML/Graphics.hpp>
#include "Sensor.hpp"

class GPS : public Sensor{
    public: 
        GPS(float stdDev);
        sf::Vector2f read(sf::Vector2f) override;
    private:
        float stdDev;
};