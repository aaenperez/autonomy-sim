#pragma once

#include <SFML/Graphics.hpp>

class Agent {
public:
    // constructor
    Agent(float startX, float startY);
    // update method (handles input + position)
    void update(float deltaTime);
    // draw method
    void draw(sf::RenderWindow& window);

    
private:
    // data
    float xpos;
    float ypos;
    sf::CircleShape shape;
};