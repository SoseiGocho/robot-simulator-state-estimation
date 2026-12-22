#include "robot_simulator_state_estimation/csv_writer.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>

namespace robot_simulator_state_estimation {

bool write_csv(const std::string& path, const std::vector<TrajectoryPoint>& trajectory) {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs) {
        std::cerr << "Error: cannot open CSV file for writing: " << path << '\n';
        return false;
    }

    ofs << std::fixed << std::setprecision(6);
    ofs << "time,x,y,theta\n";
    for (const auto& point : trajectory) {
        ofs << point.time << ','
            << point.state[0] << ','
            << point.state[1] << ','
            << point.state[2] << '\n';
    }

    return static_cast<bool>(ofs);
}

bool write_observation_csv(const std::string& path, const std::vector<ObservationSample>& samples) {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs) {
        std::cerr << "Error: cannot open CSV file for writing: " << path << '\n';
        return false;
    }

    ofs << std::fixed << std::setprecision(6);
    ofs << "time,obs_x,obs_y\n";
    for (const auto& sample : samples) {
        ofs << sample.time << ','
            << sample.observation[0] << ','
            << sample.observation[1] << '\n';
    }

    return static_cast<bool>(ofs);
}

bool write_encoder_csv(const std::string& path, const std::vector<EncoderSample>& samples) {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs) {
        std::cerr << "Error: cannot open CSV file for writing: " << path << '\n';
        return false;
    }

    ofs << std::fixed << std::setprecision(6);
    ofs << "time,delta_counts_left,delta_counts_right\n";
    for (const auto& sample : samples) {
        ofs << sample.time << ','
            << sample.observation[0] << ','
            << sample.observation[1] << '\n';
    }

    return static_cast<bool>(ofs);
}

bool write_estimate_csv(const std::string& path, const std::vector<EstimateSample>& samples) {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs) {
        std::cerr << "Error: cannot open CSV file for writing: " << path << '\n';
        return false;
    }

    ofs << std::fixed << std::setprecision(6);
    ofs << "time,est_x,est_y,est_theta\n";
    for (const auto& sample : samples) {
        ofs << sample.time << ','
            << sample.estimate[0] << ','
            << sample.estimate[1] << ','
            << sample.estimate[2] << '\n';
    }

    return static_cast<bool>(ofs);
}

bool write_metric_csv(const std::string& path, const std::vector<MetricSample>& samples) {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs) {
        std::cerr << "Error: cannot open CSV file for writing: " << path << '\n';
        return false;
    }

    ofs << std::fixed << std::setprecision(6);
    ofs << "time,distance,theta_error\n";
    for (const auto& sample : samples) {
        ofs << sample.time << ','
            << sample.distance << ','
            << sample.theta_error << '\n';
    }

    return static_cast<bool>(ofs);
}

}
