#include "robot_simulator_state_estimation/csv_writer.hpp"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;

TEST(CsvWriterTest, WritesTrajectoryAndReopens) {
    const std::string path = "test_csv_writer_output.csv";

    const std::vector<rsse::TrajectoryPoint> trajectory = {
        {0.0, rsse::State{0.0, 0.0, 0.0}},
        {0.01, rsse::State{0.995004, 0.009983, 0.01}},
        {0.02, rsse::State{1.980033, 0.019973, 0.02}},
    };

    ASSERT_TRUE(rsse::write_csv(path, trajectory));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,x,y,theta");

    long data_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, static_cast<long>(trajectory.size()));

    std::remove(path.c_str());
}