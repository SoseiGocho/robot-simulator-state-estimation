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

}
