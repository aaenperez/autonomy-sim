#include "Agent.hpp"

Agent::Agent(float x, float y) {
    xpos = x;
    ypos = y;
    shape.setRadius(20.f);
    shape.setFillColor(sf::Color::Blue);
    shape.setPosition({xpos, ypos});
}

void Agent::update() {
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Right)) {
        xpos += 5.f;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Left)) {
        xpos -= 5.f;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Up)) {
        ypos -= 5.f;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Down)) {
        ypos += 5.f;
    }
    shape.setPosition({xpos, ypos});
}
void Agent::draw(sf::RenderWindow& window) {
    window.draw(shape);

}