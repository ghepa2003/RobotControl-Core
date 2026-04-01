project(RobotKinematics)
cmake_minimum_required(VERSION 3.10)


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Cerca la libreria Eigen3 nel sistema Linux
find_package(Eigen3 REQUIRED)

# Crea l'eseguibile partendo dal main
add_executable(kin_test main.cpp)

# Collega Eigen all'eseguibile
target_link_libraries(kin_test Eigen3::Eigen)