#include <SFML/Graphics.hpp>
#include "Agent.hpp"
#include "Obstacle.hpp"
#include "Lidar.hpp"
#include "GPS.hpp"
#include "IMU.hpp"
#include "SensorManager.hpp"
#include <iostream>
#include <fstream>
#include "Pathfinder.hpp"
#include "KalmanFilter1D.hpp"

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

    KalmanFilter1D kfX(agent.getX(), 1.f, 0.5f);
    KalmanFilter1D kfY(agent.getY(), 1.f, 0.5f);
    float gpsStdDev = 5.f;
    float gpsVariance = gpsStdDev * gpsStdDev;


    sf::Font font;
    font.openFromFile("../assets/Helvetica.ttc");
    sf::Text gpsText(font);
    gpsText.setCharacterSize(14);
    gpsText.setFillColor(sf::Color::Yellow);

    sf::CircleShape goalDot(8.f);
    goalDot.setFillColor(sf::Color::Magenta);
    goalDot.setPosition(goal);

    std::ofstream logFile("kalman_log.csv");
    logFile << "time,trueX,trueY,gpsX,gpsY,kfX,kfY\n";
    float logTimer = 0.f;
    float elapsedTime = 0.f;

    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }
        }

        float dt = clock.restart().asSeconds();
        float agentX = agent.getX();
        float agentY = agent.getY();

        if (waypointIndex < (int)path.size()) {
            sf::Vector2f target = path[waypointIndex];
            agent.moveToward(target, dt);

            float dx = target.x - agent.getX();
            float dy = target.y - agent.getY();
            if (std::sqrt(dx * dx + dy * dy) < 5.f) {
                waypointIndex++;
            }
        }
        else {
            agent.stop();
        }

        if (agent.collidesWith(obstacles[0])) {
            agent.setPos(agentX, agentY);
        }

        lidar.update(sf::Vector2f{agent.getX(), agent.getY()}, obstacles);

        kfX.predict(agent.getVelocity().x, dt);
        kfY.predict(agent.getVelocity().y, dt);

        sf::Vector2f noisyPos = gps->read({agent.getX(), agent.getY()});

        kfX.update(noisyPos.x, gpsVariance);
        kfY.update(noisyPos.y, gpsVariance);

        sf::Vector2f filteredPos = {kfX.getEstimate(), kfY.getEstimate()};

        elapsedTime += dt;
        logTimer += dt;
        if (logTimer >= 0.1f) {
            logFile << elapsedTime << ","
                     << agent.getX() << "," << agent.getY() << ","
                     << noisyPos.x << "," << noisyPos.y << ","
                     << filteredPos.x << "," << filteredPos.y << "\n";
            logTimer = 0.f;
        }

        gpsText.setString(
            "GPS:   " + std::to_string(noisyPos.x) + ", " + std::to_string(noisyPos.y) + "\n" +
            "KF:    " + std::to_string(filteredPos.x) + ", " + std::to_string(filteredPos.y)
        );
        gpsText.setPosition({10.f, 10.f});

        window.clear(sf::Color::Black);
        obstacles[0].draw(window);
        window.draw(goalDot);
        lidar.draw(window, sf::Vector2f{agent.getX(), agent.getY()});
        window.draw(gpsText);
        agent.draw(window);
        window.display();
    }
    logFile.close();
    return 0;
}