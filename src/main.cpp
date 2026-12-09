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
        Obstacle(600.f, 200.f, 250.f, 40.f)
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
    sf::Vector2f goal(900.f, 360.f);
    std::vector<sf::Vector2f> path = pathfinder.findPath({agent.getX(), agent.getY()}, goal);
    int waypointIndex = 0;   // which waypoint in `path` we're driving toward

    Eigen::Vector4f x0(agent.getX(), agent.getY(), 0.0f, 0.0f);

    Eigen::Matrix4f P0 = Eigen::Matrix4f::Zero();
    P0(0,0) = 1;
    P0(1,1) = 1;
    P0(2,2) = 100;
    P0(3,3) = 100;

    Eigen::Matrix4f Q0 = Eigen::Matrix4f::Zero();
    Q0(0,0) = 0.5f;
    Q0(1,1) = 0.5f;
    Q0(2,2) = 10;
    Q0(3,3) = 10;

    KalmanFilter2D kf(x0, P0, Q0);

    float gpsStdDev = 5.f;
    float gpsVariance = gpsStdDev * gpsStdDev;

    Eigen::Matrix<float, 2, 4> Hgps;
    Hgps << 1,0,0,0,
            0,1,0,0;
    Eigen::Matrix<float,2,2> Rgps;
    Rgps << gpsVariance,0,
            0,gpsVariance;
    
    float imuVariance = 5.f * 5.f;
    Eigen::Matrix<float,2,4> Himu;
    Himu << 0,0,1,0,
            0,0,0,1;
    Eigen::Matrix<float,2,2> Rimu;
    Rimu << imuVariance, 0,
            0, imuVariance;

    sf::Vector2f filteredPos = {kf.getEstimate()(0), kf.getEstimate()(1)};


    sf::Font font;
    font.openFromFile("../assets/Helvetica.ttc");
    sf::Text gpsText(font);
    gpsText.setCharacterSize(14);
    gpsText.setFillColor(sf::Color::Yellow);

    sf::CircleShape goalDot(8.f);
    goalDot.setFillColor(sf::Color::Magenta);
    goalDot.setPosition(goal);

    sf::CircleShape ellipse(1.f);                        // a circle of radius 1
    ellipse.setOrigin({1.f, 1.f});                       // rotate/stretch around its center, not its corner
    ellipse.setFillColor(sf::Color(255, 255, 0, 60));    // see-through yellow (60 of 255 = mostly transparent)

    std::ofstream logFile("kalman_log.csv");
    logFile << "time,trueX,trueY,gpsX,gpsY,kfX,kfY,trueVx,trueVy,imuVx,imuVy\n";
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
            agent.stop();
        }

        if (agent.collidesWith(obstacles[0])) {
            agent.setPos(agentX, agentY);
        }

        lidar.update(sf::Vector2f{agent.getX(), agent.getY()}, obstacles);

        sf::Vector2f imuVel = imu->read(agent.getVelocity());

        sf::Vector2f noisyPos = gps->read({agent.getX(), agent.getY()});

        kf.predict(dt);
        kf.update(Eigen::Vector2f(noisyPos.x, noisyPos.y), Hgps, Rgps);
        kf.update(Eigen::Vector2f(imuVel.x, imuVel.y), Himu, Rimu);

        filteredPos = {kf.getEstimate()(0), kf.getEstimate()(1)};

        Eigen::Matrix2f Ppos = kf.getCovariance().block<2,2>(0,0);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(Ppos);
        Eigen::Vector2f evals = solver.eigenvalues();    // the two "how unsure" numbers
        Eigen::Matrix2f evecs = solver.eigenvectors();   // the two directions, one per column

        float longR = 3 * std::sqrt(evals(1));
        float shortR = 3 * std::sqrt(evals(0));

        float angle = std::atan2(evecs(1,1), evecs(0,1));

        elapsedTime += dt;
        logTimer += dt;
        if (logTimer >= 0.1f) {
            logFile << elapsedTime << ","
                     << agent.getX() << "," << agent.getY() << ","
                     << noisyPos.x << "," << noisyPos.y << ","
                    << filteredPos.x << "," << filteredPos.y << ","
                    << agent.getVelocity().x << "," << agent.getVelocity().y << ","
                    << imuVel.x << "," << imuVel.y << "\n";

            logTimer = 0.f;
        }

        gpsText.setString(
            "GPS:   " + std::to_string(noisyPos.x) + ", " + std::to_string(noisyPos.y) + "\n" +
            "KF:    " + std::to_string(filteredPos.x) + ", " + std::to_string(filteredPos.y) + "\n" +
            "P:     varX " + std::to_string(Ppos(0,0)) + "  link " + std::to_string(Ppos(0,1)) +
            "  varY " + std::to_string(Ppos(1,1))
        );
        gpsText.setPosition({10.f, 10.f});

        ellipse.setScale({longR, shortR});         // stretch: length × width
        ellipse.setRotation(sf::radians(angle));   // point the long side along the angle
        ellipse.setPosition(filteredPos);          // center it on the filter's guess

        window.clear(sf::Color::Black);
        obstacles[0].draw(window);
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