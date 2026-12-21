# Library
add_library(robot_simulator_state_estimation_lib
    config.cpp
    csv_writer.cpp
    metrics.cpp
)

target_link_libraries(robot_simulator_state_estimation_lib
    PUBLIC Eigen3::Eigen
)

target_link_libraries(robot_simulator_state_estimation_lib
    PRIVATE nlohmann_json::nlohmann_json
)

target_include_directories(robot_simulator_state_estimation_lib
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

