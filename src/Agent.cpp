#include "Agent.hpp"

Agent::Agent(float x, float y) {
    xpos = x;
    ypos = y;
    shape.setRadius(20.f);
    shape.setFillColor(sf::Color::Blue);
    shape.setPosition({xpos, ypos});
}

void Agent::update(float dt) {
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Right)) {
        xpos += 200.f * dt;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Left)) {
        xpos -= 200.f * dt;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Up)) {
        ypos -= 200.f * dt;
    }
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Down)) {
        ypos += 200.f * dt;
    }
    shape.setPosition({xpos, ypos});
}
void Agent::draw(sf::RenderWindow& window) {
    window.draw(shape);

}