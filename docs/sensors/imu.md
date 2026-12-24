# IMU sensor settings

The IMU reports what an accelerometer and a gyroscope on the vehicle feel, along
the vehicle's own axes (forward, right, down), and the vehicle's orientation. The
acceleration includes gravity: a level vehicle at rest reads about -9.81 m/s^2
down.

By default it has the noise and the slow drift of a small IMU, a new reading in
every physics step, and an exact orientation. The settings below add what else a
real one suffers from: the vibration of the motors, a constant error that is
different at every start, its own rate and delay, and errors in the orientation.

## Sample config

```json
{
  "id": "IMU1",
  "type": "imu",
  "enabled": true,
  "parent-link": "Frame",
  "accelerometer": {
    "velocity-random-walk": 2.353596e-3,
    "tau": 800,
    "bias-stability": 3.530394e-4,
    "turn-on-bias": "0 0 0",
    "turn-on-bias-sigma": 0.05
  },
  "gyroscope": {
    "angle-random-walk": 8.726646e-5,
    "tau": 500,
    "bias-stability": 2.230143e-5,
    "turn-on-bias": "0 0 0",
    "turn-on-bias-sigma": 0.0025
  },
  "vibration": {
    "accelerometer": 0.5,
    "gyroscope": 0.5,
    "motor-speed": 4650,
    "propeller-blades": 2
  },
  "orientation": {
    "tilt-error-deg": 1.0,
    "heading-error-deg": 2.0,
    "error-time-constant": 60
  },
  "update-frequency": 100,
  "update-latency": 0.0,
  "noise-seed": 1
}
```

## Settings

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `update-frequency` | float | 0 | Readings per second. Each one is the average since the last. 0 gives a reading in every physics step. |
| `update-latency` | float | 0 | Age of a reading when it comes out, in seconds. |
| `noise-seed` | integer | 0 | The same seed always gives the same errors. Each IMU has its own errors, also with the same seed. |

`accelerometer` and `gyroscope`, in m/s^2 and rad/s:

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `velocity-random-walk`, `angle-random-walk` | float | 2.35e-3, 8.73e-5 | Noise density, per square root of Hz. A reading that averages over a time T has a noise of this / sqrt(T). |
| `bias-stability`, `tau` | float | 3.53e-4 and 800, 2.23e-5 and 500 | The slow drift: a random walk that grows to `bias-stability` in `tau` seconds. `tau` may only be 0 if `bias-stability` is 0 too. |
| `turn-on-bias` | string of 3 floats | "0 0 0" | Constant error on each axis. |
| `turn-on-bias-sigma` | float | 0 | Standard deviation of a random constant error on top of it. |

`vibration`, off by default:

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `accelerometer` | float | 0 | How strongly the motors shake it on each axis, in m/s^2 (root mean square). |
| `gyroscope` | float | 0 | The same in rad/s. |
| `motor-speed` | float | | The motor speed that causes this vibration, in revolutions per minute. |
| `propeller-blades` | integer | 2 | Blades of each propeller. |

`orientation`, exact by default:

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `tilt-error-deg` | float | 0 | Standard deviation of the error in roll and in pitch, in degrees. |
| `heading-error-deg` | float | 0 | Standard deviation of the error in heading, in degrees. |
| `error-time-constant` | float | 60 | Time over which these errors change, in seconds. |

### Vibration

A propeller is never perfectly balanced, so it pulls the vehicle around once per
turn, and each blade that passes pushes it up and down. Each motor therefore
shakes the IMU at its own rotation frequency sideways and in yaw, and at the
frequency of its passing blades up and down, in roll and in pitch. The strength
grows with the motor speed squared, like the force of an unbalanced weight. The
shaking of all motors together has the strength in the settings when all of them
turn at `motor-speed`. When a motor stops, so does its vibration.

Like the filter in a real IMU, a reading averages the vibration over its own
time, so slow readings jitter less. The vibration is only in the readings: it
doesn't move the vehicle.

To find the values for a real vehicle, let it hover, note the motor speed, and
choose the strengths so that the simulated readings, at the same rate, jitter as
much as the real ones.

### Landings and collisions

The accelerometer feels it when the vehicle lands or hits something. The physics
stops a vehicle within a single step, but nothing is perfectly stiff: legs, frame
and the mount of the sensor give way a little. The accelerometer therefore feels
a push that fades with a time constant of 10 ms and adds up to the whole change
of speed. A touchdown at 0.7 m/s gives 6 to 7 g for a moment. The weight of the
vehicle doesn't fade: the accelerometer always feels at once what carries it.

A hit also changes how fast the vehicle turns, in the middle of a step. The
gyroscope feels the whole turn of that step.

This is so for Fast Physics, and for JSBSim airplanes where they look for
obstacles themselves. With other physics, the sensor feels what their
accelerations contain.

### Orientation

A real IMU doesn't measure its orientation but works it out from its other
readings and a compass, with errors that change slowly. Here the errors are a
first-order Gauss-Markov process that starts at a random value of its full size.
The sizes in the sample are those of a
[good small sensor](https://www.vectornav.com/products/vn-100) in motion.

### Time stamps

`time_stamp` is the simulation time when a reading came out, in nanoseconds. What
it measured is older: by half its averaging time and by `update-latency`.

### PX4, ArduPilot and Simulink

These connections send the latest reading at their own rate, whether it is new or
not. PX4 works out the orientation itself. ArduPilot and Simulink are given the
reported one, with its errors.

PX4 stores the readings like a sensor with a range of 16 g and 2000 degrees per
second. Larger ones, as in a crash, are sent to it as this limit.

---

Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.
