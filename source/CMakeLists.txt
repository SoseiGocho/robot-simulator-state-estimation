# Executable
add_executable(robot_simulator_state_estimation
    main.cpp
)

target_link_libraries(robot_simulator_state_estimation
    PRIVATE
        robot_simulator_state_estimation_lib
)
