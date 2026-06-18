#pragma once

#include <SFML/Graphics.hpp>
#include "Obstacle.hpp"

class Agent {
public:
    // constructor
    Agent(float startX, float startY);
    // update method (handles input + position)
    void update(float deltaTime);
    // draw method
    void draw(sf::RenderWindow& window);
    
    void moveToward(sf::Vector2f target, float dt);

    bool collidesWith(Obstacle &obstacle);

    float getX();
    float getY();
    void setPos(float x, float y);

    
private:
    // data
    float xpos;
    float ypos;
    sf::CircleShape shape;
};