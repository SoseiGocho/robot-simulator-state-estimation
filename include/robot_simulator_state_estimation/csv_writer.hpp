#ifndef ROBOT_SIMULATOR_STATE_ESTIMATION_CSV_WRITER_HPP
#define ROBOT_SIMULATOR_STATE_ESTIMATION_CSV_WRITER_HPP

#include <string>
#include <vector>

#include "robot_simulator_state_estimation/type.hpp"

namespace robot_simulator_state_estimation {

// A single recorded sample: the simulation time and the state (x, y, theta).
struct TrajectoryPoint {
    double time;
    State state;
};

// Serialize a trajectory to a headered CSV file with the header "time,x,y,theta".
// An existing file at `path` is overwritten.
// Returns true on success, false on failure (for example when the file cannot be opened).
bool write_csv(const std::string& path, const std::vector<TrajectoryPoint>& trajectory);

}

#endif
