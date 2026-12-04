#include "robot_simulator_state_estimation/csv_writer.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace rsse = robot_simulator_state_estimation;

int main() {
    const std::string path = "test_csv_writer_output.csv";

    std::vector<rsse::TrajectoryPoint> trajectory = {
        {0.0, rsse::State{0.0, 0.0, 0.0}},
        {0.01, rsse::State{0.995004, 0.009983, 0.01}},
        {0.02, rsse::State{1.980033, 0.019973, 0.02}},
    };

    if (!rsse::write_csv(path, trajectory)) {
        std::cerr << "Test failed: write_csv returned false\n";
        return 1;
    }

    std::ifstream ifs(path);
    if (!ifs) {
        std::cerr << "Test failed: cannot reopen " << path << '\n';
        return 1;
    }

    std::string header;
    if (!std::getline(ifs, header) || header != "time,x,y,theta") {
        std::cerr << "Test failed: unexpected header: '" << header << "'\n";
        return 1;
    }

    long data_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    if (data_lines != static_cast<long>(trajectory.size())) {
        std::cerr << "Test failed: expected " << trajectory.size()
                  << " data lines, got " << data_lines << '\n';
        return 1;
    }

    std::remove(path.c_str());

    std::cout << "test_csv_writer passed\n";
    return 0;
}
