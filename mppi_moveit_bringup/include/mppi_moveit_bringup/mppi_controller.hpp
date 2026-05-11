#ifndef MPPI_CONTROLLER_HPP
#define MPPI_CONTROLLER_HPP

#include <Eigen/Dense>
#include <random>
#include <vector>
#include <memory>
#include "rclcpp/rclcpp.hpp"

namespace mppi_moveit {

struct MPPIParams {
    // Vehicle parameters
    double wheelbase = 0.33;      // meters
    double max_steering = 0.6;    // radians
    double max_speed = 2.0;       // m/s
    
    // MPPI hyperparameters
    int num_samples = 1024;        // Number of trajectories to sample
    int horizon_steps = 40;        // Prediction horizon
    double dt = 0.05;              // Time step (seconds)
    int num_iterations = 5;        // MPPI iterations per control step
    
    // Cost weights
    double lambda_goal = 1.0;      // Goal attraction
    double lambda_obstacle = 100.0; // Obstacle avoidance
    double lambda_ctrl = 0.1;      // Control effort
    
    // Sampling parameters
    double temperature = 0.5;      // Exploration factor
    double control_variance = 0.3; // Noise magnitude
};

class MPPIController {
public:
    explicit MPPIController(const MPPIParams& params);
    
    // Main control loop
    Eigen::VectorXd computeControl(
        const Eigen::VectorXd& current_state,      // [x, y, theta, v]
        const Eigen::Vector2d& goal_position,
        const std::vector<Eigen::Vector2d>& obstacles
    );
    
    // Get sampled trajectories for visualization
    std::vector<std::vector<Eigen::Vector3d>> getLastTrajectories() const {
        return last_trajectories_;
    }
    
private:
    std::vector<Eigen::VectorXd> sampleControlSequences();
    double computeTrajectoryCost(const std::vector<Eigen::Vector3d>& trajectory,
                                  const Eigen::Vector2d& goal,
                                  const std::vector<Eigen::Vector2d>& obstacles);
    Eigen::VectorXd updateControlSequence(const std::vector<Eigen::VectorXd>& samples,
                                          const std::vector<double>& costs);
    Eigen::VectorXd dynamics(const Eigen::VectorXd& state, 
                            const Eigen::VectorXd& control);
    
    double gaussian(double mean, double variance);
    double obstacleCost(const Eigen::Vector2d& position, 
                       const std::vector<Eigen::Vector2d>& obstacles);
    
    MPPIParams params_;
    Eigen::VectorXd nominal_control_;
    
    std::random_device rd_;
    std::mt19937 gen_;
    std::normal_distribution<> norm_dist_{0.0, 1.0};
    
    std::vector<std::vector<Eigen::Vector3d>> last_trajectories_;
};

} // namespace mppi_moveit

#endif
