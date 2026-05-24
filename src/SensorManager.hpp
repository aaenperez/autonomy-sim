#pragma once
#include <SFML/Graphics.hpp>
#include <vector>
#include <memory>
#include "Sensor.hpp"


class SensorManager {
    public:
        void addSensor(std::unique_ptr<Sensor> sensor);
        void updateAll(sf::Vector2f input);
    private:
        std::vector<std::unique_ptr<Sensor>> sensors;
};