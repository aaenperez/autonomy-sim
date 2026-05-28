#include <SFML/Graphics.hpp>
#include "Agent.hpp"
#include "Obstacle.hpp"
#include "Lidar.hpp"
#include "GPS.hpp"
#include "IMU.hpp"
#include "SensorManager.hpp"
#include <iostream>

int main() {
    sf::RenderWindow window(sf::VideoMode({1200u, 800u}), "Autonomy Sim");
    window.setFramerateLimit(60);
    sf::Clock clock;

    Agent agent(400.f, 300.f);
    std::vector<Obstacle> obstacles = {
        Obstacle(300.f, 200.f, 80.f, 80.f)
    };
    Lidar lidar(200.f, 360);
    SensorManager sensorManager;
    sensorManager.addSensor(std::make_unique<GPS>(5.f));
    sensorManager.addSensor(std::make_unique<IMU>(0.01f));

    GPS gps(5.f);

    sf::Font font;
    font.openFromFile("../assets/Helvetica.ttc");
    sf::Text gpsText(font);
    gpsText.setCharacterSize(14);
    gpsText.setFillColor(sf::Color::Yellow);

    sf::CircleShape gpsDot(4.f);
    gpsDot.setFillColor(sf::Color::Yellow);

    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }
        }

        float dt = clock.restart().asSeconds();
        float agentX = agent.getX();
        float agentY = agent.getY();
        agent.update(dt);
        lidar.update(sf::Vector2f{agent.getX(), agent.getY()}, obstacles);
        sensorManager.updateAll({agent.getX(), agent.getY()});

        sf::Vector2f noisyPos = gps.read({agent.getX(), agent.getY()});
        gpsDot.setPosition(noisyPos);
        gpsText.setString("GPS: " + std::to_string(noisyPos.x) + ", " + std::to_string(noisyPos.y));
        gpsText.setPosition({10.f, 10.f});

        if (agent.collidesWith(obstacles[0])) {
            agent.setPos(agentX, agentY);
        }

        window.clear(sf::Color::Black);
        obstacles[0].draw(window);
        lidar.draw(window, sf::Vector2f{agent.getX(), agent.getY()});
        window.draw(gpsDot);
        window.draw(gpsText);
        agent.draw(window);
        window.display();
    }
    return 0;
}