#include "Lidar.hpp"
#include <cmath>

Lidar::Lidar(float range, int rays) {
    maxRange = range;
    numRays = rays;

    endpoints.resize(numRays);
}

void Lidar::update(sf::Vector2f center, std::vector<Obstacle>& obstacles) {
    for (int i = 0; i < numRays; i++) {
        float angle = (i * 360.f / numRays) * (3.14159f / 180.f);
        
        bool hit = false;
        for (float dist = 0; dist < maxRange; dist += 1.f) {
            float px = center.x + cos(angle) * dist;
            float py = center.y + sin(angle) * dist;
            
            for (auto& obs : obstacles) {
                if (px > obs.xpos && px < obs.xpos + obs.width &&
                    py > obs.ypos && py < obs.ypos + obs.height) {
                    endpoints[i] = {px, py};
                    hit = true;
                    break;
                }
            }
            if (hit) break;
        }

        if (!hit) {
            endpoints[i] = {
                center.x + cos(angle) * maxRange,
                center.y + sin(angle) * maxRange
            };
        }
    }
}

void Lidar::draw(sf::RenderWindow& window, sf::Vector2f center) {
    for (int i = 0; i < numRays; i++) {
        sf::Color rayColor(80, 140, 80, 120);   // dull, semi-transparent green
        sf::Vertex line[2] = {
            sf::Vertex{center, rayColor},
            sf::Vertex{endpoints[i], rayColor}
        };
        window.draw(line, 2, sf::PrimitiveType::Lines);
    }
}