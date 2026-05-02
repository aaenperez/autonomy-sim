#include "Obstacle.hpp"

Obstacle::Obstacle(float x, float y, float h, float w) {
    xpos = x;
    ypos = y;
    height = h;
    width = w;

    shape.setSize({width, height});
    shape.setFillColor(sf::Color::Red);
    shape.setPosition({xpos, ypos});
}

void Obstacle::draw(sf::RenderWindow& window) {
    window.draw(shape);

}