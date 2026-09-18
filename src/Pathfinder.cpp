#include "Pathfinder.hpp"

Pathfinder::Pathfinder(int gw, int gh, int cS) {
    gridWidth = gw;
    gridHeight = gh;
    cellSize = cS;
    grid.resize(gridWidth, std::vector<Node>(gridHeight));
    for (int x = 0; x < gridWidth; x++) {
        for (int y = 0; y < gridHeight; y++) {
            grid[x][y].gx = x;
            grid[x][y].gy = y;
            grid[x][y].blocked = false;
        }
    }


}

void Pathfinder::buildGrid(std::vector<Obstacle>& obstacles) {
    for (Obstacle& o : obstacles) {
        const float radius = 10.f;   // agent radius — cells this close are unsafe for its center
        int startX = std::floor((o.xpos - radius) / cellSize);
        int endX   = std::ceil((o.xpos + o.width + radius) / cellSize);
        int startY = std::floor((o.ypos - radius) / cellSize);
        int endY   = std::ceil((o.ypos + o.height + radius) / cellSize);

        for (int x = startX; x < endX; x++) {
            for (int y = startY; y < endY; y++) {
                if (x >= 0 && x < gridWidth && y >= 0 && y < gridHeight) {
                    grid[x][y].blocked = true;
                }
            }
        }
    }
}

std::vector<sf::Vector2f> Pathfinder::findPath(sf::Vector2f start, sf::Vector2f goal) {
    // Convert world positions to grid coordinates
    int startX = start.x / cellSize;
    int startY = start.y / cellSize;
    int goalX = goal.x / cellSize;
    int goalY = goal.y / cellSize;

    // Reset grid costs and parents
    for (int x = 0; x < gridWidth; x++) {
        for (int y = 0; y < gridHeight; y++) {
            grid[x][y].g = 0;
            grid[x][y].h = 0;
            grid[x][y].f = 0;
            grid[x][y].parent = nullptr;
        }
    }

    std::vector<Node*> openList;
    std::vector<Node*> closedList;

    Node* startNode = &grid[startX][startY];
    Node* goalNode = &grid[goalX][goalY];
    openList.push_back(startNode);

    while (!openList.empty()) {
        // Find node with lowest F in open list
        Node* current = openList[0];
        for (auto* n : openList) {
            if (n->f < current->f) current = n;
        }

        // Move to closed list
        openList.erase(std::remove(openList.begin(), openList.end(), current), openList.end());
        closedList.push_back(current);

        // Reached goal
        if (current == goalNode) {
            std::vector<sf::Vector2f> path;
            while (current != nullptr) {
                path.push_back({current->gx * (float)cellSize + cellSize / 2.f,
                                current->gy * (float)cellSize + cellSize / 2.f});
                current = current->parent;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        // Check neighbors
        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                if (dx == 0 && dy == 0) continue;
                int nx = current->gx + dx;
                int ny = current->gy + dy;
                if (nx < 0 || nx >= gridWidth || ny < 0 || ny >= gridHeight) continue;

                Node* neighbor = &grid[nx][ny];
                if (neighbor->blocked) continue;
                if (std::find(closedList.begin(), closedList.end(), neighbor) != closedList.end()) continue;

                float stepCost = (dx != 0 && dy != 0) ? 1.414f : 1.f;
                float newG = current->g + stepCost;
                float newH = std::sqrt(std::pow(nx - goalX, 2) + std::pow(ny - goalY, 2));
                float newF = newG + newH;

                if (std::find(openList.begin(), openList.end(), neighbor) == openList.end() || newF < neighbor->f) {
                    neighbor->g = newG;
                    neighbor->h = newH;
                    neighbor->f = newF;
                    neighbor->parent = current;
                    if (std::find(openList.begin(), openList.end(), neighbor) == openList.end()) {
                        openList.push_back(neighbor);
                    }
                }
            }
        }
    }

    return {}; // No path found
}