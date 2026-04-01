#include <iostream>
#include "Kinematics.hpp"

int main() {
    RobotKinematics robot(0.5, 0.5, 0.2); // Link: 50cm, 50cm, 20cm
    std::vector<double> joints = {0.0, 0.0, 0.0};

    Eigen::Matrix4d end_effector_pose = robot.solveForward(joints);
    std::cout << "Posizione End-Effector:\n" << end_effector_pose.block<3,1>(0,3) << std::endl;

    std::vector<double> q_guess = {0.1, 0.1, 0.1}; // Guess iniziale per IK
    Eigen::Vector3d target_pos(0.7, 0.0, 0.5); // Posizione target

    try {
        std::vector<double> q_solution = robot.solveInverse(target_pos, q_guess);
        std::cout << "Soluzione IK:\n";
        for (size_t i = 0; i < q_solution.size(); ++i)
            std::cout << "q" << i+1 << ": " << q_solution[i]*180.0/M_PI << " deg" << ", " << q_solution[i] << " rad\n";
    } catch (const std::exception& e) {
        std::cerr << "Errore: " << e.what() << std::endl;
    }
    return 0;
}