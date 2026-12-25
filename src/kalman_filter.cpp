#include "kalman_filter.hpp"

KalmanFilter::KalmanFilter(double measurement_stddev, double acceleration_stddev)
    : measurement_variance_(measurement_stddev * measurement_stddev),
      acceleration_variance_(acceleration_stddev * acceleration_stddev)
{
}

void KalmanFilter::predict(double dt)
{
    // The object keeps its speed, so it moves by velocity * time.
    position_ += velocity_ * dt;

    // Uncertainty grows, because an unknown velocity error also moves the position.
    // This is P = F * P * F^T with F = [1 dt; 0 1], multiplied out by hand.
    p00_ += 2.0 * dt * p01_ + dt * dt * p11_;
    p01_ += dt * p11_;

    // Extra uncertainty, because the object may have accelerated (this is Q).
    p00_ += acceleration_variance_ * dt * dt * dt * dt / 4.0;
    p01_ += acceleration_variance_ * dt * dt * dt / 2.0;
    p11_ += acceleration_variance_ * dt * dt;
}

void KalmanFilter::update(double measured_position)
{
    const double surprise = measured_position - position_;
    const double total_variance = p00_ + measurement_variance_;

    // The gain is between 0 and 1: 0 ignores the sensor, 1 trusts it completely.
    const double position_gain = p00_ / total_variance;
    const double velocity_gain = p01_ / total_variance;

    position_ += position_gain * surprise;
    velocity_ += velocity_gain * surprise;

    // A measurement always makes us more certain. p11 goes first: it needs the old p01.
    p11_ -= velocity_gain * p01_;
    p01_ *= 1.0 - position_gain;
    p00_ *= 1.0 - position_gain;
}
