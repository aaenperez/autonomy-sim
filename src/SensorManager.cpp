#include "SensorManager.hpp"


void SensorManager::addSensor(std::unique_ptr<Sensor> sensor) {
    sensors.push_back(std::move(sensor));
}
void SensorManager::updateAll(sf::Vector2f input) {
    for (auto& sensor : sensors) {
        sensor->read(input);
    }
}