#include "Agent.hpp"
#include <cmath>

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
void Agent::moveToward(sf::Vector2f target, sf::Vector2f estimatedPos, float dt) {
    float dx = target.x - estimatedPos.x;
    float dy = target.y - estimatedPos.y;
    float length = std::sqrt(dx * dx + dy * dy);

    // Already on top of the target — don't divide by ~0, just stop.
    if (length < 1.f){
        velocity = {0.f, 0.f};
        return;
    } 

    float dirX = dx / length;   // unit vector: direction only, length 1
    float dirY = dy / length;
    velocity = {dirX * 200.f, dirY * 200.f};

    xpos += dirX * 200.f * dt;  // 200 px/s, same speed as keyboard movement
    ypos += dirY * 200.f * dt;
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
sf::Vector2f Agent::getVelocity() {
    return velocity;
}
void Agent::stop() {
    velocity = {0.f, 0.f};
}