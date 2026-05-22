#include <SFML/Graphics.hpp>
#include "Agent.hpp"
#include "Obstacle.hpp"
#include "Lidar.hpp"
#include "GPS.hpp"
#include "IMU.hpp"
#include <iostream>

int main() {
    // Create a window 800 pixels wide, 600 tall
    sf::RenderWindow window(sf::VideoMode({800u, 600u}), "Autonomy Sim");
    window.setFramerateLimit(60);
    sf::Clock clock;

    // Create a circle (this will be our agent)
    Agent agent(400.f, 300.f);
    std::vector<Obstacle> obstacles = {
        Obstacle(300.f, 200.f, 100.f, 100.f)
    }; 
    Lidar lidar(200.f, 360);
    GPS gps(5.f);
    IMU imu(0.01f);

    // Main loop - runs once per frame until window closes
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
        sf::Vector2f noisyPos = gps.read({agent.getX() + 20.f, agent.getY() + 20.f});
        std::cout << "GPS: " << noisyPos.x << ", " << noisyPos.y << "\n";
        lidar.update(sf::Vector2f{agent.getX() + 20.f, agent.getY() + 20.f}, obstacles);
        sf::Vector2f imuReading = imu.read({0.f, 0.f});
        std::cout << "IMU: " << imuReading.x << ", " << imuReading.y << "\n";


        if (agent.collidesWith(obstacles[0])) {
            std::cout << "Collision!\n";
            agent.setPos(agentX, agentY);
        }

        window.clear(sf::Color::Black);
        
        obstacles[0].draw(window);
        lidar.draw(window,sf::Vector2f{agent.getX() + 20.f, agent.getY() + 20.f} );
        agent.draw(window);
        window.display();
        
    }
    return 0;
}