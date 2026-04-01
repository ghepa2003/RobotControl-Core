#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include <Eigen/Dense>
#include <vector>
#include <cmath>

class RobotKinematics {
public:
    // Lunghezze dei link del braccio
    double L1, L2, L3;
    std::vector<std::pair<double, double>> joint_limits; // Limiti per ciascun giunto (min, max)

    RobotKinematics(double l1, double l2, double l3) : L1(l1), L2(l2), L3(l3) {}

    // Calcola la matrice di trasformazione omogenea per un singolo giunto
    Eigen::Matrix4d getTransformationMatrix(double theta, double d, double a, double alpha) {
        Eigen::Matrix4d T;
        T << cos(theta), -sin(theta) * cos(alpha),  sin(theta) * sin(alpha), a * cos(theta),
             sin(theta),  cos(theta) * cos(alpha), -cos(theta) * sin(alpha), a * sin(theta),
             0,           sin(alpha),               cos(alpha),              d,
             0,           0,                        0,                       1;
        return T;
    }

    // Forward Kinematics: calcola la posa finale dati i 3 angoli (in radianti)
    Eigen::Matrix4d solveForward(const std::vector<double>& joints) {
        // Giunto 1: Rotazione su Z
        // Giunto 2: Rotazione su Y
        // Giunto 3: Rotazione su Y

        if (isPoseSafe(joints) == false) {
            throw std::runtime_error("Posizione dei giunti non sicura!");
        }
        
        Eigen::Matrix4d T01 = getTransformationMatrix(joints[0], L1, 0, M_PI/2);
        Eigen::Matrix4d T12 = getTransformationMatrix(joints[1], 0, L2, 0);
        Eigen::Matrix4d T23 = getTransformationMatrix(joints[2], 0, L3, 0);

        return T01 * T12 * T23;
    }

    std::vector<double> solveInverse(const Eigen::Vector3d& target_pos, const std::vector<double>& q_guess) {
        std::vector<double> q_current = q_guess;
        
        // Parametri di Tuning 
        const double lambda = 0.01;       // Fattore di smorzamento
        double alpha = 0.5;               // Step size 
        const double tolerance = 1e-4;    // Precisione richiesta 
        const int max_iterations = 500;   // Limite per evitare loop infiniti
        const double max_dq = 0.2;        // Limite massimo spostamento giunto per iterazione (radianti)

        for (int i = 0; i < max_iterations; ++i) {
            // Calcola la posizione attuale con la Cinematica Diretta
            Eigen::Matrix4d T = solveForward(q_current);
            Eigen::Vector3d x_current = T.block<3,1>(0,3);

            // Calcola l'errore cartesiano
            Eigen::Vector3d error = target_pos - x_current;

            // Condizione di uscita
            if (error.norm() < tolerance) {
                // std::cout << "IK Converged in " << i << " iterations." << std::endl;
                return q_current;
            }

            // Calcola lo Jacobiano (3xN per la sola posizione)
            Eigen::MatrixXd J = computeJacobian(q_current);
            // Prendiamo solo la parte lineare (prime 3 righe)
            Eigen::MatrixXd J_pos = J.block(0, 0, 3, q_current.size());

            // Calcolo della Pseudo-Inversa Smorzata (DLS)
            // dq = J^T * (J * J^T + lambda^2 * I)^-1 * error
            Eigen::Matrix3d JJt = J_pos * J_pos.transpose();
            Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
            Eigen::Matrix3d damp_matrix = JJt + (lambda * lambda) * I;

            // Risoluzione del sistema lineare per trovare dq
            Eigen::VectorXd dq = J_pos.transpose() * damp_matrix.ldlt().solve(error);

            // Clamping 
            if (dq.norm() > max_dq) {
                dq = dq.normalized() * max_dq;
            }

            // Aggiornamento dei giunti
            for (size_t j = 0; j < q_current.size(); ++j) {
                q_current[j] += alpha * dq(j);
                
            if (!isPoseSafe(q_current)) {
                    // Verifica sicurezza dopo l'aggiornamento
                    q_current[j] -= alpha * dq(j);
                    alpha *= 0.5; 
                }
            }
        }

        std::cerr << "Warning: IK did not converge within max iterations!" << std::endl;
        return q_current;
    }

    Eigen::MatrixXd computeJacobian(const std::vector<double>& joints) {
        
        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(3, joints.size());
        Eigen::Matrix4d T = solveForward(joints);
        Eigen::Vector3d pos_current = T.block<3,1>(0,3);

        for (size_t i = 0; i < joints.size(); ++i) {
            std::vector<double> perturbedJoints = joints;
            double epsilon = 1e-6;
            perturbedJoints[i] += epsilon;
            
            Eigen::Matrix4d T_perturbed = solveForward(perturbedJoints);
            Eigen::Vector3d pos_perturbed = T_perturbed.block<3,1>(0,3);

            J.col(i) = (pos_perturbed - pos_current) / epsilon;
        }

        return J;
    }

    bool isPoseSafe(const std::vector<double>& joints) {
        if (joints[0] < -M_PI || joints[0] > M_PI) return false; // Limiti per giunto 1
        if (joints[1] < -M_PI/2 || joints[1] > M_PI/2) return false; // Limiti per giunto 2
        if (joints[2] < -M_PI/2 || joints[2] > M_PI/2) return false; // Limiti per giunto 3        
        return true;
    }

    double getManipulability(const std::vector<double>& joints) {
        Eigen::Matrix4d J = computeJacobian(joints);
        Eigen::Matrix4d JJt = J * J.transpose();
        return sqrt(JJt.determinant());
    }
};


#endif