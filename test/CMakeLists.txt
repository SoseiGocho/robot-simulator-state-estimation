add_executable(test_eigen_smoke
    test_eigen_smoke.cpp
)

target_link_libraries(test_eigen_smoke
    PRIVATE
        Eigen3::Eigen
)

add_test(
    NAME test_eigen_smoke
    COMMAND test_eigen_smoke
)

add_executable(test_hello
    test_hello.cpp
)

target_link_libraries(test_hello
    PRIVATE
        robot_simulator_state_estimation_lib
)

add_test(
    NAME test_hello
    COMMAND test_hello
)

