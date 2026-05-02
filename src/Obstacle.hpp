#pragma once
#include <SFML/Graphics.hpp>

struct Obstacle {
    float xpos;
    float ypos;
    float height; 
    float width;

    sf::RectangleShape shape;
    void draw(sf::RenderWindow& window);

    Obstacle(float x, float y, float height, float width);

};