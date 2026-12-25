// Simulates a car, measures it with a noisy sensor and tracks it with the filter.
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>

#include "kalman_filter.hpp"

int main()
{
    const double dt = 0.1;              // 10 measurements per second
    const double sensor_stddev = 2.0;   // the sensor is usually about 2 m off
    const int steps = 300;

    std::mt19937 random(42);            // fixed seed: the same result on every run
    std::normal_distribution<double> noise(0.0, sensor_stddev);

    KalmanFilter filter(sensor_stddev, 1.0);
    double true_position = 0.0;
    double true_velocity = 10.0;
    double measured_error = 0.0;
    double filtered_error = 0.0;

    std::ofstream csv("track.csv");
    csv << "time,true_position,measured_position,filtered_position,true_velocity,filtered_velocity\n";

    for (int step = 0; step < steps; ++step) {
        const double time = step * dt;
        // The car drives steadily, brakes from 10 s to 15 s, then drives steadily again.
        const double acceleration = (time >= 10.0 && time < 15.0) ? -1.0 : 0.0;
        true_velocity += acceleration * dt;
        true_position += true_velocity * dt;

        const double measured_position = true_position + noise(random);
        filter.predict(dt);
        filter.update(measured_position);

        measured_error += std::pow(measured_position - true_position, 2);
        filtered_error += std::pow(filter.position() - true_position, 2);
        csv << time << ',' << true_position << ',' << measured_position << ','
            << filter.position() << ',' << true_velocity << ',' << filter.velocity() << '\n';
    }

    std::cout << "Average error of the raw sensor:    " << std::sqrt(measured_error / steps) << " m\n"
              << "Average error of the Kalman filter: " << std::sqrt(filtered_error / steps) << " m\n"
              << "Saved every step to track.csv\n";
}
