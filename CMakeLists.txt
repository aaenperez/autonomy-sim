cmake_minimum_required(VERSION 3.20)
project(autonomy_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Find SFML 3 (installed via Homebrew)
find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)
find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(autonomy_sim src/main.cpp src/Agent.cpp src/Obstacle.cpp src/Lidar.cpp src/GPS.cpp src/IMU.cpp src/SensorManager.cpp src/Pathfinder.cpp src/KalmanFilter1D.cpp src/KalmanFilter2D.cpp)
target_link_libraries(autonomy_sim PRIVATE SFML::Graphics SFML::Window SFML::System Eigen3::Eigen)