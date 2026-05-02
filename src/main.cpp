#include <SFML/Graphics.hpp>
#include "Agent.hpp"
#include "Obstacle.hpp"
#include <iostream>

int main() {
    // Create a window 800 pixels wide, 600 tall
    sf::RenderWindow window(sf::VideoMode({800u, 600u}), "Autonomy Sim");
    window.setFramerateLimit(60);
    sf::Clock clock;

    // Create a circle (this will be our agent)
    Agent agent(400.f, 300.f);
    Obstacle obs1(100.f, 100.f, 100.f, 100.f);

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


        if (agent.collidesWith(obs1)) {
            std::cout << "Collision!\n";
            agent.setPos(agentX, agentY);
        }

        window.clear(sf::Color::Black);
        
        obs1.draw(window);
        agent.draw(window);
        window.display();
        
    }
    return 0;
}