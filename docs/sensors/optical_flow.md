# Optical flow sensor

An optical flow sensor is a small camera that looks at the ground and tells how its picture moves. Together with the distance to the ground, that gives the speed of the drone. Drones use it to hold their place where there is no GPS, for example in buildings.

It looks along its X axis, so `"rpy-deg": "0 -90 0"` makes it look straight down. The top of its picture is then towards the front of the drone.

Without further settings it measures exactly. It can also have [the errors of a real sensor](#errors-of-a-real-sensor).

## Where the flow comes from

The simulator does not compare pictures. In every step of the simulation, it looks at 25 points spread over the picture and calculates how far they moved, because the sensor moved or turned, or because the things themselves did. It sees the same things as the [distance sensor](distance_sensor.md#where-the-distances-come-from), and it also works without graphics.

It always has enough light, and enough details on the ground to follow. Real ones get lost above water, in the dark, or above a floor of one single colour. To see what your drone does then, [let the sensor fail](../faults.md).

In Unreal it does not work yet.

## Flow data

Every measurement is a message on the topic `optical_flow` of the sensor.

| Field | Description |
| ----- | ----------- |
| `time_stamp` | When the measurement ended, in ns. |
| `integration_time` | How long it took, in s. |
| `flow_x`, `flow_y` | How far the picture moved to the right and downwards in this time, in radians. |
| `quality` | How much of the picture it could follow, from 0 for nothing to 255 for everything. If it is 0, the flow is 0, too. |

### From the flow to the speed

The picture moves when the drone flies, but also when it only turns. For a sensor that looks straight down:

- `flow_x / integration_time` = turn rate about X − speed to the right / distance
- `flow_y / integration_time` = turn rate about Y + speed ahead / distance

The turn rates come from the IMU. The distance comes from a [distance sensor](distance_sensor.md) that looks in the same direction.

## Flow for flight controllers

- **Simple Flight** can [hold its place with it](../controllers/simple_flight.md#with-optical-flow) where there is no GPS. It takes the first sensor in the file that looks down, and also needs a distance sensor that looks down.
- **PX4** gets the flow of the first sensor in the file that looks down. Up to 20 degrees off still count as down. It also needs a distance sensor that looks down. [PX4's guide](https://docs.px4.io/main/en/sensor/optical_flow) tells which of its parameters turn the flow on. You do not need `SENS_FLOW_ROT` if the sensor is turned on the drone, because PX4 gets the flow in the directions of the drone.
- **ArduPilot** does not get it. It can simulate a flow sensor by itself, with its parameter `SIM_FLOW_ENABLE`.

## Settings

```json
{
  "id": "Flow",
  "type": "optical-flow",
  "enabled": true,
  "parent-link": "Frame",
  "report-frequency": 100,
  "origin": {
    "xyz": "0 0 0.1",
    "rpy-deg": "0 -90 0"
  }
}
```

| Parameter | Type | Default | Description |
| --------- | ---- | ------- | ----------- |
| `report-frequency` | float | 100 | How many times per second it tells the flow. 0 means in every step of the simulation. |
| `fov-degrees` | float | 42 | How wide its picture is, from one edge to the other. More than 0, at most 120. |
| `min-distance` | float | 0.08 | It cannot see what is closer than this, in m. |
| `max-flow-rate` | float | 7.4 | It cannot follow a picture that moves faster than this, in rad/s. |
| `origin` | object | 0 0 0, looks ahead | Place and direction of the sensor on the robot. |

The default values are those of a common small sensor, the PMW3901.

### Errors of a real sensor

All of them are off unless you set them.

| Parameter | Type | Default | Description |
| --------- | ---- | ------- | ----------- |
| `flow-noise-sigma` | float | 0 | The standard deviation of the flow, in rad/s. It is new in every measurement. PX4 assumes 0.15 for a good picture. |
| `scale-factor` | float | 1 | What the flow is multiplied by, for example 1.05 for a lens that makes everything look 5 % faster. |
| `noise-seed` | integer | 0 | Another number gives other errors. |

---
Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License. All rights reserved.
