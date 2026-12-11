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
#include "KalmanFilter2D.hpp"

int main() {
    sf::RenderWindow window(sf::VideoMode({1200u, 800u}), "Autonomy Sim");
    window.setFramerateLimit(60);
    sf::Clock clock;

    Agent agent(400.f, 300.f);
    std::vector<Obstacle> obstacles = {
        Obstacle(600.f, 200.f, 250.f,  40.f),   // middle wall   (40 wide, 250 tall)
        Obstacle(150.f, 150.f,  40.f, 250.f),   // A: top-left   (250 wide, 40 tall)
        Obstacle(200.f, 550.f, 150.f, 150.f),   // B: block      (150 x 150)
        Obstacle(500.f, 600.f,  40.f, 300.f),   // C: bottom     (300 wide, 40 tall)
        Obstacle(900.f,  80.f, 220.f,  40.f)    // D: top-right  (40 wide, 220 tall)
    };
    Lidar lidar(100.f, 360);
    SensorManager sensorManager;

    auto gpsSensor = std::make_unique<GPS>(5.f);
    GPS* gps = gpsSensor.get();   // non-owning pointer for direct reads in main
    sensorManager.addSensor(std::move(gpsSensor));

    auto imuSensor = std::make_unique<IMU>(0.5f);
    IMU* imu = imuSensor.get();
    sensorManager.addSensor(std::move(imuSensor));

    Pathfinder pathfinder(60, 40, 20);
    pathfinder.buildGrid(obstacles);
    // Patrol route: visit each goal in order, then loop back to the first
    std::vector<sf::Vector2f> goals = {
        {1050.f, 150.f},   // G1: top-right, behind wall D
        {1050.f, 700.f},   // G2: bottom-right (future jamming area)
        {100.f,  450.f},   // G3: left, between A and B
        {400.f,  300.f}    // back to start
    };
    int goalIndex = 0;     // which goal in `goals` we're heading to
    std::vector<sf::Vector2f> path = pathfinder.findPath({agent.getX(), agent.getY()}, goals[goalIndex]);
    int waypointIndex = 0;   // which waypoint in `path` we're driving toward

    // State: [px, py, vx, vy, bx, by] — bx, by = IMU bias (how wrong the IMU's speed reading is)
    Vec6 x0;
    x0 << agent.getX(), agent.getY(), 0.f, 0.f, 0.f, 0.f;   // bias guess starts at 0: we don't know it yet

    Mat6 P0 = Mat6::Zero();
    P0(0,0) = 1;
    P0(1,1) = 1;
    P0(2,2) = 100;
    P0(3,3) = 100;
    P0(4,4) = 100;   // bias could be about ±10 px/s (√100) — honestly unknown at start
    P0(5,5) = 100;

    Mat6 Q0 = Mat6::Zero();
    Q0(0,0) = 0.5f;
    Q0(1,1) = 0.5f;
    Q0(2,2) = 10;
    Q0(3,3) = 10;
    Q0(4,4) = 0.25f; // bias wanders ~0.5 px/s per frame in the sim (IMU(0.5f)), and 0.5² = 0.25
    Q0(5,5) = 0.25f;

    KalmanFilter2D kf(x0, P0, Q0);

    float gpsStdDev = 5.f;
    float gpsVariance = gpsStdDev * gpsStdDev;

    Eigen::Matrix<float, 2, 6> Hgps;   // GPS sees position only (not speed, not bias)
    Hgps << 1,0,0,0,0,0,
            0,1,0,0,0,0;
    Eigen::Matrix<float,2,2> Rgps;
    Rgps << gpsVariance,0,
            0,gpsVariance;
    
    float imuVariance = 5.f * 5.f;
    Eigen::Matrix<float,2,6> Himu;     // resized only — still ignores the bias (next step changes this)
    Himu << 0,0,1,0,1,0,
            0,0,0,1,0,1;
    Eigen::Matrix<float,2,2> Rimu;
    Rimu << imuVariance, 0,
            0, imuVariance;

    sf::Vector2f filteredPos = {kf.getEstimate()(0), kf.getEstimate()(1)};


    sf::Font font;
    font.openFromFile("../assets/SourceCodePro-Regular.ttf");   // open-licensed (SIL OFL 1.1)
    sf::Text gpsText(font);
    gpsText.setCharacterSize(14);
    gpsText.setFillColor(sf::Color::Yellow);

    sf::CircleShape goalDot(8.f);
    goalDot.setFillColor(sf::Color::Magenta);
    goalDot.setOrigin({8.f, 8.f});   // center the dot on the goal (default origin is the top-left corner)
    goalDot.setPosition(goals[goalIndex]);

    // GPS jamming zone: no GPS fixes while the agent's TRUE position is inside
    sf::FloatRect jamZone({850.f, 350.f}, {300.f, 400.f});   // {left, top}, {width, height}

    sf::RectangleShape jamZoneShape(jamZone.size);           // a drawable box the same size
    jamZoneShape.setPosition(jamZone.position);
    jamZoneShape.setFillColor(sf::Color(255, 0, 0, 40));     // faint see-through red

    sf::CircleShape ellipse(1.f);                        // a circle of radius 1
    ellipse.setOrigin({1.f, 1.f});                       // rotate/stretch around its center, not its corner
    ellipse.setFillColor(sf::Color(255, 255, 0, 90));    // see-through yellow (90 of 255)

    std::ofstream logFile("kalman_log.csv");
    logFile << "time,trueX,trueY,gpsX,gpsY,kfX,kfY,trueVx,trueVy,imuVx,imuVy,posError,sigma3,gpsJammed\n";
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
            agent.moveToward(target, filteredPos, dt);

            float dx = target.x - filteredPos.x;
            float dy = target.y - filteredPos.y;
            if (std::sqrt(dx * dx + dy * dy) < 5.f) {
                waypointIndex++;
            }
        }
        else {
            // Reached the current goal: move on to the next one (wrapping around) and plan a new path.
            // Plan from the filter's estimate, since that's all a real robot knows about where it is.
            goalIndex = (goalIndex + 1) % goals.size();
            path = pathfinder.findPath(filteredPos, goals[goalIndex]);
            waypointIndex = 0;
            goalDot.setPosition(goals[goalIndex]);
        }

        for (Obstacle& o : obstacles) {
            if (agent.collidesWith(o)) {
                agent.setPos(agentX, agentY);   // undo this frame's move
                break;                          // already safe; no need to check the rest
            }
        }

        lidar.update(sf::Vector2f{agent.getX(), agent.getY()}, obstacles);

        sf::Vector2f imuVel = imu->read(agent.getVelocity());

        sf::Vector2f noisyPos = gps->read({agent.getX(), agent.getY()});

        bool gpsJammed = jamZone.contains({agent.getX(), agent.getY()});   // uses TRUE position (physical antenna)

        kf.predict(dt);
        if (!gpsJammed) {
            kf.update(Eigen::Vector2f(noisyPos.x, noisyPos.y), Hgps, Rgps);
        }
        kf.update(Eigen::Vector2f(imuVel.x, imuVel.y), Himu, Rimu);

        filteredPos = {kf.getEstimate()(0), kf.getEstimate()(1)};

        Eigen::Matrix2f Ppos = kf.getCovariance().block<2,2>(0,0);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(Ppos);
        Eigen::Vector2f evals = solver.eigenvalues();    // the two "how unsure" numbers
        Eigen::Matrix2f evecs = solver.eigenvectors();   // the two directions, one per column

        float longR = 3 * std::sqrt(evals(1));
        float shortR = 3 * std::sqrt(evals(0));

        float angle = std::atan2(evecs(1,1), evecs(0,1));

        // How far the filter's guess is from the truth (only a simulator can know this)
        float posError = std::hypot(filteredPos.x - agent.getX(), filteredPos.y - agent.getY());

        elapsedTime += dt;
        logTimer += dt;
        if (logTimer >= 0.1f) {
            logFile << elapsedTime << ","
                     << agent.getX() << "," << agent.getY() << ","
                     << noisyPos.x << "," << noisyPos.y << ","
                    << filteredPos.x << "," << filteredPos.y << ","
                    << agent.getVelocity().x << "," << agent.getVelocity().y << ","
                    << imuVel.x << "," << imuVel.y << ","
                    << posError << "," << longR << "," << gpsJammed << "\n";

            logTimer = 0.f;
        }

        // Status display for viewers: GPS state, error, uncertainty, and a color legend
        gpsText.setString(
            std::string(gpsJammed ? "GPS: JAMMED" : "GPS: OK") + "\n" +
            "Position error: " + std::to_string((int)std::round(posError)) + " px\n" +
            "Uncertainty (3 sigma): " + std::to_string((int)std::round(longR)) + " px\n" +
            "blue = true position   yellow = filter estimate"
        );
        gpsText.setFillColor(gpsJammed ? sf::Color::Red : sf::Color::Yellow);
        gpsText.setPosition({10.f, 10.f});

        ellipse.setScale({longR, shortR});         // stretch: length × width
        ellipse.setRotation(sf::radians(angle));   // point the long side along the angle
        ellipse.setPosition(filteredPos);          // center it on the filter's guess

        window.clear(sf::Color::Black);
        window.draw(jamZoneShape);
        for (Obstacle& o : obstacles) {
            o.draw(window);
        }
        window.draw(goalDot);
        
        lidar.draw(window, sf::Vector2f{agent.getX(), agent.getY()});
        window.draw(gpsText);
        agent.draw(window);
        window.draw(ellipse);
        window.display();
    }
    logFile.close();
    return 0;
}