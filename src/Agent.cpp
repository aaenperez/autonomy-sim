#include "Agent.hpp"

Agent::Agent(float x, float y) {
    xpos = x;
    ypos = y;
    shape.setRadius(10.f);
    shape.setOrigin({10.f, 10.f});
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

bool Agent::collidesWith(Obstacle& obstacle) {
    return (xpos - 10.f < obstacle.xpos + obstacle.width &&
            xpos + 10.f > obstacle.xpos &&
            ypos - 10.f < obstacle.ypos + obstacle.height &&
            ypos + 10.f > obstacle.ypos);
}

float Agent::getX() {
    return xpos;
}
float Agent::getY() {
    return ypos;
}

void Agent::setPos(float x, float y) {
    xpos = x;
    ypos = y;
}
