#include "mppi_moveit_bringup/mppi_controller.hpp"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace mppi_moveit {

MPPIController::MPPIController(const MPPIParams& params) 
    : params_(params), gen_(rd_()) {
    nominal_control_ = Eigen::VectorXd::Zero(2 * params_.horizon_steps);
}

Eigen::VectorXd MPPIController::computeControl(
    const Eigen::VectorXd& current_state,
    const Eigen::Vector2d& goal_position,
    const std::vector<Eigen::Vector2d>& obstacles) {
    
    // MPPI iterations
    for (int iter = 0; iter < params_.num_iterations; ++iter) {
        // Sample control sequences
        auto samples = sampleControlSequences();
        
        // Evaluate costs
        std::vector<double> costs(samples.size());
        std::vector<std::vector<Eigen::Vector3d>> trajectories(samples.size());
        
        for (size_t i = 0; i < samples.size(); ++i) {
            Eigen::VectorXd state = current_state;
            std::vector<Eigen::Vector3d> trajectory;
            trajectory.push_back(Eigen::Vector3d(state(0), state(1), state(2)));
            
            for (int step = 0; step < params_.horizon_steps; ++step) {
                Eigen::VectorXd control(2);
                control(0) = samples[i](step * 2);
                control(1) = samples[i](step * 2 + 1);
                state = dynamics(state, control);
                trajectory.push_back(Eigen::Vector3d(state(0), state(1), state(2)));
            }
            
            costs[i] = computeTrajectoryCost(trajectory, goal_position, obstacles);
            trajectories[i] = trajectory;
        }
        
        if (iter == params_.num_iterations - 1) {
            last_trajectories_ = trajectories;
        }
        
        // Calculate weights
        std::vector<double> weights(samples.size());
        double min_cost = *std::min_element(costs.begin(), costs.end());
        double sum_weights = 0.0;
        
        for (size_t i = 0; i < samples.size(); ++i) {
            double exponent = -(costs[i] - min_cost) / params_.temperature;
            weights[i] = std::exp(exponent);
            sum_weights += weights[i];
        }
        
        for (auto& w : weights) w /= sum_weights;
        
        // Update control sequence
        Eigen::VectorXd new_control = Eigen::VectorXd::Zero(nominal_control_.size());
        for (size_t i = 0; i < samples.size(); ++i) {
            new_control += weights[i] * samples[i];
        }
        
        double alpha = 0.7;
        nominal_control_ = alpha * new_control + (1 - alpha) * nominal_control_;
    }
    
    Eigen::VectorXd command(2);
    command << nominal_control_(0), nominal_control_(1);
    return command;
}

std::vector<Eigen::VectorXd> MPPIController::sampleControlSequences() {
    std::vector<Eigen::VectorXd> samples(params_.num_samples);
    
    for (int i = 0; i < params_.num_samples; ++i) {
        samples[i] = Eigen::VectorXd::Zero(nominal_control_.size());
        
        for (int j = 0; j < params_.horizon_steps; ++j) {
            double noise_speed = gaussian(0, params_.control_variance);
            double noise_steering = gaussian(0, params_.control_variance * 0.5);
            
            samples[i](j * 2) = std::clamp(
                nominal_control_(j * 2) + noise_speed,
                0.0, params_.max_speed
            );
            samples[i](j * 2 + 1) = std::clamp(
                nominal_control_(j * 2 + 1) + noise_steering,
                -params_.max_steering, params_.max_steering
            );
        }
    }
    return samples;
}

double MPPIController::computeTrajectoryCost(
    const std::vector<Eigen::Vector3d>& trajectory,
    const Eigen::Vector2d& goal,
    const std::vector<Eigen::Vector2d>& obstacles) {
    
    double total_cost = 0.0;
    
    for (const auto& pose : trajectory) {
        Eigen::Vector2d position(pose(0), pose(1));
        double dist_to_goal = (position - goal).norm();
        total_cost += params_.lambda_goal * (1.0 - std::exp(-dist_to_goal / 2.0));
        total_cost += params_.lambda_obstacle * obstacleCost(position, obstacles);
    }
    
    return total_cost;
}

double MPPIController::obstacleCost(const Eigen::Vector2d& position,
                                    const std::vector<Eigen::Vector2d>& obstacles) {
    double min_distance = 1e6;
    double safety_radius = 0.3;
    
    for (const auto& obs : obstacles) {
        double dist = (position - obs).norm();
        if (dist < safety_radius) {
            return 1000.0 * (safety_radius - dist);
        }
        min_distance = std::min(min_distance, dist);
    }
    
    if (min_distance < 0.5) {
        return 1.0 / (min_distance + 0.1);
    }
    return 0.0;
}

Eigen::VectorXd MPPIController::dynamics(const Eigen::VectorXd& state,
                                         const Eigen::VectorXd& control) {
    double x = state(0);
    double y = state(1);
    double theta = state(2);
    double v = state(3);
    
    double a = control(0);
    double delta = control(1);
    
    double next_x = x + v * std::cos(theta) * params_.dt;
    double next_y = y + v * std::sin(theta) * params_.dt;
    double next_theta = theta + (v / params_.wheelbase) * std::tan(delta) * params_.dt;
    double next_v = v + a * params_.dt;
    
    next_v = std::clamp(next_v, 0.0, params_.max_speed);
    
    Eigen::VectorXd next_state(4);
    next_state << next_x, next_y, next_theta, next_v;
    return next_state;
}

double MPPIController::gaussian(double mean, double variance) {
    return mean + std::sqrt(variance) * norm_dist_(gen_);
}

} // namespace mppi_moveit
