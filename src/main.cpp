#include <SFML/Graphics.hpp>
#include "Agent.hpp"
#include "Obstacle.hpp"
#include "Lidar.hpp"
#include "GPS.hpp"
#include "IMU.hpp"
#include "SensorManager.hpp"
#include <iostream>
#include "Pathfinder.hpp"

int main() {
    sf::RenderWindow window(sf::VideoMode({1200u, 800u}), "Autonomy Sim");
    window.setFramerateLimit(60);
    sf::Clock clock;

    Agent agent(400.f, 300.f);
    std::vector<Obstacle> obstacles = {
        Obstacle(550.f, 300.f, 80.f, 80.f)
    };
    Lidar lidar(100.f, 360);
    SensorManager sensorManager;
    auto gpsSensor = std::make_unique<GPS>(5.f);
    GPS* gps = gpsSensor.get();   // non-owning pointer for direct reads in main
    sensorManager.addSensor(std::move(gpsSensor));
    sensorManager.addSensor(std::make_unique<IMU>(0.01f));
    Pathfinder pathfinder(60, 40, 20);
    pathfinder.buildGrid(obstacles);
    sf::Vector2f goal(900.f, 360.f);
    std::vector<sf::Vector2f> path = pathfinder.findPath({agent.getX(), agent.getY()}, goal);
    int waypointIndex = 0;   // which waypoint in `path` we're driving toward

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

        // --- Autonomous waypoint following ---
        if (waypointIndex < (int)path.size()) {
            sf::Vector2f target = path[waypointIndex];
            agent.moveToward(target, dt);

            // reached this waypoint? advance to the next one
            float dx = target.x - agent.getX();
            float dy = target.y - agent.getY();
            if (std::sqrt(dx * dx + dy * dy) < 5.f) {
                waypointIndex++;
            }
        }

        lidar.update(sf::Vector2f{agent.getX(), agent.getY()}, obstacles);
        sensorManager.updateAll({agent.getX(), agent.getY()});

        sf::Vector2f noisyPos = gps->read({agent.getX(), agent.getY()});
        gpsDot.setPosition(noisyPos);
        gpsText.setString("GPS: " + std::to_string(noisyPos.x) + ", " + std::to_string(noisyPos.y));
        gpsText.setPosition({10.f, 10.f});

        if (agent.collidesWith(obstacles[0])) {
            agent.setPos(agentX, agentY);
        }

        window.clear(sf::Color::Black);
        obstacles[0].draw(window);
        // Path visualization hidden for now — re-enable to debug pathfinding
        // for (auto& point : path) {
        //     sf::RectangleShape cell({20.f, 20.f});
        //     cell.setOrigin({10.f, 10.f});   // waypoints are cell centers now
        //     cell.setPosition(point);
        //     cell.setFillColor(sf::Color(0, 100, 255, 100));
        //     window.draw(cell);
        // }
        sf::CircleShape goalDot(8.f);
        goalDot.setFillColor(sf::Color::Magenta);
        goalDot.setPosition(goal);
        window.draw(goalDot);
        lidar.draw(window, sf::Vector2f{agent.getX(), agent.getY()});
        window.draw(gpsText);
        agent.draw(window);
        window.display();
    }
    return 0;
}