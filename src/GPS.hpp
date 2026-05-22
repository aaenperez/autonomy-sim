#pragma once
#include <SFML/Graphics.hpp>

class GPS {
    public: 
        GPS(float stdDev);
        sf::Vector2f read(sf::Vector2f);
    private:
        float stdDev;
};