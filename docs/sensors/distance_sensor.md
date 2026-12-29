# Distance sensor

A distance sensor measures how far away the nearest thing is in one direction. Drones use it to land softly, to keep their height above the ground, or to stop before a wall. It looks along its X axis, so `"rpy-deg": "0 -90 0"` makes it look straight down.

Without further settings it measures exactly. It can also have [the errors of a real sensor](#errors-of-a-real-sensor).

## Where the distances come from

In Unity and in the [runtime without graphics](../development/use_source.md), the simulator measures by itself, in the same way as the [laser scanner](lidar.md#where-the-scans-come-from). It sees generated worlds, everything that vehicles can hit, other robots and environment actors, but not its own robot.

In Unreal, the engine measures. There the settings for errors and `beam-angle-deg` have no effect yet.

## Distance data

Every measurement is a message on the topic `distance_sensor` of the sensor.

| Field | Description |
| ----- | ----------- |
| `time_stamp` | When it was measured, in ns. |
| `current_distance` | The distance in m, from `min-distance` to `max-distance`. It is **0 if something is closer** than that, and **infinite if nothing is there**, or if too little light comes back. |
| `pose` | Where the sensor was, in the frame of the scene. |
| `min_distance`, `max_distance` | What the sensor can measure, in m, as in its settings. |
| `beam_angle` | How wide its beam is, in radians, or 0 for a thin line. |

## Distances for flight controllers

- **Simple Flight** only uses a sensor that looks down, and only together with an [optical flow sensor](optical_flow.md).
- **PX4** gets the distances of all sensors, with their range and direction. For its height above the ground it only uses a sensor that looks down. Up to 20 degrees off still count as down. Tell PX4 about such an angle with its parameter `EKF2_RNG_PITCH`.
- **ArduPilot** gets the distances of the first sensor in the file, if `use-distance-sensor` is true in the [settings of the controller](../controllers/ardupilot.md). It should look down.
- **Simulink** gets those of the first sensor, too.

## Settings

```json
{
  "id": "Altimeter",
  "type": "distance-sensor",
  "enabled": true,
  "parent-link": "Frame",
  "report-frequency": 50,
  "min-distance": 0.2,
  "max-distance": 40,
  "origin": {
    "xyz": "0 0 0.1",
    "rpy-deg": "0 -90 0"
  }
}
```

| Parameter | Type | Default | Description |
| --------- | ---- | ------- | ----------- |
| `report-frequency` | float | 0 | How many times per second it measures. 0 means in every step of the simulation. |
| `min-distance`, `max-distance` | float | 0.2, 40 | What it can measure, in m. |
| `beam-angle-deg` | float | 0 | How wide its beam is, from one edge to the other. The nearest thing in it counts. With 0, the beam is a thin line. |
| `draw-debug-points` | bool | false | Shows in Unreal what it hits. |
| `origin` | object | 0 0 -1 | Place and direction of the sensor on the robot. |

### Errors of a real sensor

All of them are off unless you set them. They mean the same as [those of the laser scanner](lidar.md#errors-of-a-real-scanner).

| Parameter | Description |
| --------- | ----------- |
| `range-noise-sigma`, `range-noise-sigma-max` | The standard deviation of the distance close to the sensor, and that of a dark surface at the end of its range, in m. |
| `range-at-10-percent` | How far away it still sees dark surfaces that give back 10 % of the light, in m. With this, `max-distance` is the range for bright surfaces. |
| `noise-seed` | Another number gives other errors. |

---
Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License. All rights reserved.
