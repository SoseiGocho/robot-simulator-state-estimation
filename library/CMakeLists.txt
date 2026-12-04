# Library
add_library(robot_simulator_state_estimation_lib
    hello.cpp
    csv_writer.cpp
)

target_link_libraries(robot_simulator_state_estimation_lib
    PUBLIC Eigen3::Eigen
)

target_include_directories(robot_simulator_state_estimation_lib
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

