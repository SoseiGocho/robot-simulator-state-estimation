#include "robot_simulator_state_estimation/hello.hpp"

#include <iostream>

int main()
{
    const auto result = robot_simulator_state_estimation::hello();

    if (result != "Hello") {
        std::cerr
            << "Test failed: unexpected result: "
            << result << '\n';
        return 1;
    }

    return 0;
}
