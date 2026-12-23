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

add_executable(test_gps_sensor
    test_gps_sensor.cpp
)

target_link_libraries(test_gps_sensor
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_gps_sensor
    COMMAND test_gps_sensor
)

add_executable(test_encoder_sensor
    test_encoder_sensor.cpp
)

target_link_libraries(test_encoder_sensor
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_encoder_sensor
    COMMAND test_encoder_sensor
)

add_executable(test_noise_model
    test_noise_model.cpp
)

target_link_libraries(test_noise_model
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_noise_model
    COMMAND test_noise_model
)

add_executable(test_observation_schedule
    test_observation_schedule.cpp
)

target_link_libraries(test_observation_schedule
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_observation_schedule
    COMMAND test_observation_schedule
)

add_executable(test_process_noise
    test_process_noise.cpp
)

target_link_libraries(test_process_noise
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_process_noise
    COMMAND test_process_noise
)

add_executable(test_noisy_simulator
    test_noisy_simulator.cpp
)

target_link_libraries(test_noisy_simulator
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_noisy_simulator
    COMMAND test_noisy_simulator
)

add_executable(test_kalman_filter
    test_kalman_filter.cpp
)

target_link_libraries(test_kalman_filter
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_kalman_filter
    COMMAND test_kalman_filter
)

add_executable(test_state_estimator_factory
    test_state_estimator_factory.cpp
)

target_link_libraries(test_state_estimator_factory
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_state_estimator_factory
    COMMAND test_state_estimator_factory
)

add_executable(test_experiment_runner
    test_experiment_runner.cpp
)

target_link_libraries(test_experiment_runner
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_experiment_runner
    COMMAND test_experiment_runner
)

add_executable(test_kinematics
    test_kinematics.cpp
)

target_link_libraries(test_kinematics
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_kinematics
    COMMAND test_kinematics
)

add_executable(test_integrator
    test_integrator.cpp
)

target_link_libraries(test_integrator
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_integrator
    COMMAND test_integrator
)

add_executable(test_rng_streams
    test_rng_streams.cpp
)

target_link_libraries(test_rng_streams
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_rng_streams
    COMMAND test_rng_streams
)

add_executable(test_metrics
    test_metrics.cpp
)

target_link_libraries(test_metrics
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_metrics
    COMMAND test_metrics
)

add_executable(test_odometry
    test_odometry.cpp
)

target_link_libraries(test_odometry
    PRIVATE
        robot_simulator_state_estimation_lib
        GTest::gtest_main
)

add_test(
    NAME test_odometry
    COMMAND test_odometry
)