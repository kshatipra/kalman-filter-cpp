#pragma once

// Tracks one object moving along a line (for example a car on a straight road).
// It only ever receives noisy positions, but it estimates position AND velocity.
class KalmanFilter
{
public:
    // measurement_stddev: how far off the sensor usually is, in metres.
    // acceleration_stddev: how strongly the object may speed up or brake, in m/s^2.
    KalmanFilter(double measurement_stddev, double acceleration_stddev);

    // Step 1: guess where the object is now, dt seconds after the last step.
    void predict(double dt);

    // Step 2: correct that guess with a new measured position.
    void update(double measured_position);

    double position() const { return position_; }
    double velocity() const { return velocity_; }
    double position_variance() const { return p00_; }

private:
    double measurement_variance_;
    double acceleration_variance_;

    // The estimate. We start at 0 and admit that we know nothing (large variances).
    double position_ = 0.0;
    double velocity_ = 0.0;

    // The uncertainty, a symmetric 2x2 matrix:
    //   [ p00  p01 ]   p00: variance of the position
    //   [ p01  p11 ]   p11: variance of the velocity, p01: how the two are linked
    double p00_ = 1000.0;
    double p01_ = 0.0;
    double p11_ = 1000.0;
};
