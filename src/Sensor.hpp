#pragma once
#include <SFML/Graphics.hpp>

class Sensor {
    public: 
        virtual sf::Vector2f read(sf::Vector2f input) = 0;
        virtual ~Sensor() = default;
    

};
