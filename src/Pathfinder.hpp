#pragma once
#include <SFML/Graphics.hpp>
#include <vector>
#include "Obstacle.hpp"
#include <algorithm>
#include <cmath>

struct Node {
    int gx, gy;
    float g, h, f;
    bool blocked;
    Node *parent;
};

class Pathfinder {
    public:
        Pathfinder(int gridWidth, int gridHeight, int cellSize);
        void buildGrid(std::vector<Obstacle>& obstacles);
        std::vector<sf::Vector2f> findPath(sf::Vector2f start, sf::Vector2f goal);

    private:
        std::vector<std::vector<Node>> grid;
        int gridWidth,  gridHeight,  cellSize;
};