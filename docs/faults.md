# Failing sensors and motors

Sensors and motors of real robots fail. In the simulator you can let them fail in flight, and see whether your program notices it and what the robot does then.

Python:

```python
drone.set_sensor_fault("GPS", "stop", seconds=10)
drone.set_sensor_fault("Barometer", "drift", drift=[0.5])
drone.update_actuator_fault_state("Prop_FR_actuator", True)
```

C++:

```cpp
bool ok;
drone->SetSensorFault("GPS", "stop", 10.0f, {}, &ok);
drone->SetSensorFault("Barometer", "drift", 0.0f, {0.5f}, &ok);
drone->UpdateActuatorFaultState("Prop_FR_actuator", true, &ok);
```

The names are those of the sensors and actuators in the [settings of the robot](config_robot.md).

## Sensors

| Fault | What the sensor does |
| ----- | -------------------- |
| `stop` | It tells nothing anymore, as if its cable had come off. |
| `freeze` | It tells its last reading again and again. The time stamps are new, so it looks like a sensor that works. |
| `drift` | Its readings run away from the truth, further and further. |
| `block` | Only for airspeed sensors: the [tube is blocked](sensors/airspeed.md#a-blocked-tube). |
| `none` | It works again. |

- A fault starts with the next step of the simulation and lasts for `seconds` of simulated time. If they are 0, it lasts until the next call. That is the default in Python.
- A new fault takes the place of the old one. Loading a scene repairs everything.
- If a sensor cannot have a fault, the call fails and tells why.

### How fast readings drift

`drift` is a list with how much is added to each value of the sensor in every second. Numbers that you leave out at its end are 0.

| Sensor | Numbers |
| ------ | ------- |
| `imu` | The turn rates about X, Y, and Z in rad/s, then the accelerations along them in m/s². The orientation that it tells stays right. |
| `gps` | The place to the north, to the east, and downwards in m. The speed that it tells stays right. |
| `barometer` | The altitude in m. Its pressure changes with it. |
| `magnetometer` | The magnetic field along X, Y, and Z in Gauss. |
| `airspeed` | The pressure in Pa. |
| `distance-sensor` | The distance in m. It stays between the smallest and the largest one that the sensor can measure. If the sensor sees nothing, that does not change. |
| `optical-flow` | How fast the picture moves to the right and downwards, in rad/s. The quality that it tells does not change. |

A `camera`, `lidar`, `radar`, or `battery` cannot drift.

### Good to know

- **Camera:** While it has stopped, `get_images()` fails. Faults have no effect on [streamed video](sensors/camera_streaming.md).
- **Battery:** It really goes on draining while it tells nothing or old readings.

### What flight controllers do then

- **Simple Flight** flies on the true state, so it notices no fault. With [`fly-on-sensors`](controllers/simple_flight.md#flying-on-sensors), it goes on without sensors that have stopped. Only the IMU must work. But it believes what frozen and drifting sensors tell, and follows them.
- **PX4** gets nothing from a sensor that has stopped. What it does then depends on its own settings. PX4 also has a command to make its sensors fail, `failure`.
- **ArduPilot** and **Simulink** get the last reading of a sensor that has stopped again and again, because their messages always hold the readings of all sensors.

## Actuators

An actuator stays broken until you repair it with `False`.

| Actuator | With a fault |
| -------- | ------------ |
| `rotor` | Stops at once, without thrust. |
| `lift-drag-control-surface` | The flap or rudder is stuck where it is. |
| `tilt` | Stuck where it is. |
| `gimbal` | Stuck where it is. |
| `wheel` | Cannot fail, the call returns `False`. So do those of vehicles that Unreal moves. |

With [JSBSim](physics/jsbsim.md), a rotor with a fault gets no throttle, and a flap or tilt stays at its last command.

---
Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License. All rights reserved.
