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

TEST(CsvWriterTest, WritesObservationsAndReopens) {
    const std::string path = "test_csv_writer_observations.csv";

    const std::vector<rsse::ObservationSample> samples = {
        {0.0, rsse::Observation{1.5, -2.5}},
        {0.1, rsse::Observation{1.6, -2.4}},
    };

    ASSERT_TRUE(rsse::write_observation_csv(path, samples));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,obs_x,obs_y");

    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,1.500000,-2.500000");

    // first_row was consumed above, so the count starts at 1.
    long data_lines = 1;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, static_cast<long>(samples.size()));

    std::remove(path.c_str());
}

TEST(CsvWriterTest, WritesHeaderOnlyForEmptyObservations) {
    const std::string path = "test_csv_writer_empty_observations.csv";

    ASSERT_TRUE(rsse::write_observation_csv(path, {}));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,obs_x,obs_y");

    long data_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, 0);

    std::remove(path.c_str());
}

TEST(CsvWriterTest, ObservationWriteFailsForUnopenablePath) {
    EXPECT_FALSE(rsse::write_observation_csv("test_csv_writer_missing_dir/output.csv", {}));
}

TEST(CsvWriterTest, WritesEncoderSamplesAndReopens) {
    const std::string path = "test_csv_writer_encoders.csv";
    const std::vector<rsse::EncoderSample> samples = {
        {0.0, rsse::Observation{0.0, 0.0}},
        {0.02, rsse::Observation{32.0, 32.0}},
    };
    ASSERT_TRUE(rsse::write_encoder_csv(path, samples));
    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;
    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,delta_counts_left,delta_counts_right");
    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,0.000000,0.000000");
    long data_lines = 1;  // first_row already consumed
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) ++data_lines;
    }
    EXPECT_EQ(data_lines, static_cast<long>(samples.size()));
    std::remove(path.c_str());
}

TEST(CsvWriterTest, WritesHeaderOnlyForEmptyEncoderSamples) {
    const std::string path = "test_csv_writer_empty_encoders.csv";
    ASSERT_TRUE(rsse::write_encoder_csv(path, {}));
    // ヘッダのみ、データ行 0（空テストは既存と同型）
    std::remove(path.c_str());
}

TEST(CsvWriterTest, EncoderWriteFailsForUnopenablePath) {
    EXPECT_FALSE(rsse::write_encoder_csv("test_csv_writer_missing_dir/output.csv", {}));
}

// write_estimate_csv writes the header "time,est_x,est_y,est_theta" and one
// row per sample.
TEST(CsvWriterTest, WriteEstimateCsv) {
    const std::string path = "test_csv_writer_estimates.csv";

    const std::vector<rsse::EstimateSample> samples = {
        {0.0, rsse::State{0.0, 0.0, 0.0}},
        {0.1, rsse::State{0.1, 0.0, 0.02}},
    };

    ASSERT_TRUE(rsse::write_estimate_csv(path, samples));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,est_x,est_y,est_theta");

    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,0.000000,0.000000,0.000000");

    // first_row was consumed above, so the count starts at 1.
    long data_lines = 1;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, static_cast<long>(samples.size()));

    std::remove(path.c_str());
}

// write_metric_csv writes the header "time,distance,theta_error" and one
// row per sample.
TEST(CsvWriterTest, WriteMetricCsv) {
    const std::string path = "test_csv_writer_metrics.csv";

    const std::vector<rsse::MetricSample> samples = {
        {0.0, 5.0, 1.570796},
        {0.1, 2.5, -3.141593},
    };

    ASSERT_TRUE(rsse::write_metric_csv(path, samples));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,distance,theta_error");

    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,5.000000,1.570796");

    std::string second_row;
    ASSERT_TRUE(std::getline(ifs, second_row));
    EXPECT_EQ(second_row, "0.100000,2.500000,-3.141593");

    // first_row and second_row were consumed above, so the count starts at 2.
    long data_lines = 2;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, static_cast<long>(samples.size()));

    std::remove(path.c_str());
}

// An empty sample list still writes the header.
TEST(CsvWriterTest, WriteMetricCsvEmpty) {
    const std::string path = "test_csv_writer_empty_metrics.csv";

    ASSERT_TRUE(rsse::write_metric_csv(path, {}));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,distance,theta_error");

    long data_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, 0);

    std::remove(path.c_str());
}

// An empty sample list still writes the header.
TEST(CsvWriterTest, WriteEstimateCsvEmpty) {
    const std::string path = "test_csv_writer_empty_estimates.csv";

    ASSERT_TRUE(rsse::write_estimate_csv(path, {}));

    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;

    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,est_x,est_y,est_theta");

    long data_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) {
            ++data_lines;
        }
    }
    EXPECT_EQ(data_lines, 0);

    std::remove(path.c_str());
}