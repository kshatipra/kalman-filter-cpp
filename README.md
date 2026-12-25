# Kalman filter in C++

A car drives along a road and a sensor measures its position, but the sensor is usually about 2 m off. This Kalman filter makes a better estimate of the position. It also works out the speed, which the sensor doesn't measure at all.

![Error of the sensor and the filter, and the estimated speed](docs/result.png)

In this simulation the average error (RMS) goes from 2.01 m to 1.02 m.

## The idea

The filter repeats two steps:

1. **Predict.** The car was here and moved at this speed, so now it should be there. The filter becomes a bit less certain.
2. **Update.** A measurement comes in. The new estimate lies somewhere between the prediction and the measurement, closer to whichever is more certain.

How far it moves towards the measurement is called the Kalman gain.

The matrix equations are written out by hand in `src/kalman_filter.cpp`. With only position and velocity they are short, and it's easier to see what happens than with a matrix library.

## Run it

Needs CMake 3.24 and a C++17 compiler.

```
cmake -S . -B build
cmake --build build
ctest --test-dir build
cd build && ./track_car
```

This writes `track.csv`. For the plot, install `matplotlib` and go back to the main folder:

```
python3 scripts/plot.py build/track.csv
```

## Where it struggles

Look at the seconds 10 to 15 in the plot. The car brakes, but the filter assumes a constant speed, so it reacts late. Setting `acceleration_stddev` higher in `main.cpp` makes it react faster, and also makes the estimate noisier. Finding a good value is most of the work with a Kalman filter.
