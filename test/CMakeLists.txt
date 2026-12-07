add_executable(test_eigen_smoke
    test_eigen_smoke.cpp
)

target_link_libraries(test_eigen_smoke
    PRIVATE
        Eigen3::Eigen
        GTest::gtest_main
)

add_test(
    NAME test_eigen_smoke
    COMMAND test_eigen_smoke
)

add_executable(test_csv_writer
    test_csv_writer.cpp
)

target_link_libraries(test_csv_writer
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_csv_writer
    COMMAND test_csv_writer
)

add_executable(test_config
    test_config.cpp
)

target_link_libraries(test_config
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_config
    COMMAND test_config
)

add_executable(test_simulator
    test_simulator.cpp
)

target_link_libraries(test_simulator
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_simulator
    COMMAND test_simulator
)