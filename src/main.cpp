#include <SFML/Graphics.hpp>

int main() {
    // Create a window 800 pixels wide, 600 tall
    sf::RenderWindow window(sf::VideoMode({800u, 600u}), "Autonomy Sim");
    window.setFramerateLimit(60);

    // Create a circle (this will be our agent)
    sf::CircleShape agent(20.f);
    agent.setFillColor(sf::Color::Cyan);
    agent.setPosition({400.f, 300.f});

    // Main loop - runs once per frame until window closes
    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }
        }

        window.clear(sf::Color::Black);
        window.draw(agent);
        window.display();
    }

    return 0;
}