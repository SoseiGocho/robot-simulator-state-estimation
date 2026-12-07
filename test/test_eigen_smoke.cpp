#include <limits>

#include <Eigen/Core>
#include <gtest/gtest.h>

TEST(EigenSmokeTest, MatrixMultiply)
{
    Eigen::Matrix2d matrix;
    matrix <<
        1.0, 2.0,
        3.0, 4.0;

    const Eigen::Matrix2d result = matrix * matrix;

    Eigen::Matrix2d expected;
    expected <<
        7.0, 10.0,
        15.0, 22.0;

    EXPECT_TRUE(result.isApprox(expected, std::numeric_limits<double>::epsilon()));
}