#include <gtest/gtest.h>

#include "kalman_filter.hpp"

TEST(KalmanFilter, FirstMeasurementIsTrustedAlmostCompletely)
{
    KalmanFilter filter(1.0, 1.0);
    filter.update(50.0);
    EXPECT_NEAR(filter.position(), 50.0, 0.1);
}

TEST(KalmanFilter, FindsTheVelocityFromPositionsOnly)
{
    KalmanFilter filter(0.5, 0.1);
    for (int step = 1; step <= 100; ++step) {
        filter.predict(0.1);
        filter.update(3.0 * step * 0.1);  // moves at exactly 3 m/s
    }
    EXPECT_NEAR(filter.velocity(), 3.0, 0.05);
    EXPECT_NEAR(filter.position(), 30.0, 0.05);
}

TEST(KalmanFilter, PredictingMakesItLessCertain)
{
    KalmanFilter filter(1.0, 1.0);
    filter.update(0.0);
    const double before = filter.position_variance();
    filter.predict(1.0);
    EXPECT_GT(filter.position_variance(), before);
}

TEST(KalmanFilter, MeasuringMakesItMoreCertain)
{
    KalmanFilter filter(1.0, 1.0);
    filter.predict(1.0);
    const double before = filter.position_variance();
    filter.update(0.0);
    EXPECT_LT(filter.position_variance(), before);
}

TEST(KalmanFilter, OneWildMeasurementOnlyMovesItALittle)
{
    KalmanFilter filter(2.0, 0.1);
    for (int step = 0; step < 100; ++step) {
        filter.predict(0.1);
        filter.update(0.0);
    }
    filter.predict(0.1);
    filter.update(100.0);
    EXPECT_LT(filter.position(), 15.0);
}
