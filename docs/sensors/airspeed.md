# Airspeed sensor

An airspeed sensor tells how fast the drone flies through the air. That is what carries a wing, so winged drones need it. It is a Pitot tube: air flows into its open end and stops there, and the sensor measures how much higher the pressure in the tube is than that of the air around it.

It measures the wind too, with its gusts and as it is at this height (see [wind settings](../config_scene.md#wind-settings)). A drone that hovers in wind from ahead measures that wind. Air from behind gives 0.

## Airspeed data

Every step of the simulation gives a message on the topic `airspeed` of the sensor. `get_airspeed_data()` returns the last one.

| Field | Description |
| ----- | ----------- |
| `time_stamp` | Simulated time in nanoseconds. |
| `diff_pressure` | How much higher the pressure in the tube is, in Pa. |

This makes a speed out of it:

```python
import math

def get_airspeed(diff_pressure, air_density=1.225):
    return math.copysign(math.sqrt(2 * abs(diff_pressure) / air_density), diff_pressure)
```

With 1.225 kg/m³, the density at sea level, it is the *indicated* airspeed in m/s. Pilots and flight controllers use that one, because a wing carries as much at the same indicated airspeed at every height. With the density of the air at the drone, it is the real speed through the air.

## Settings

```json
{
  "id": "Airspeed",
  "type": "airspeed",
  "enabled": true,
  "parent-link": "Frame",
  "forward-xyz": "1.0 0.0 0.0",
  "uncorrelated-noise-sigma": 1.052,
  "scale-factor": 0.97,
  "pressure-offset": 4.0
}
```

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `forward-xyz` | string, `"x y z"` | `"1 0 0"` | Where the open end of the tube points to, relative to the drone. The sensor measures the part of the airspeed in this direction. |
| `uncorrelated-noise-sigma` | float | 1.052 | Standard deviation of the noise in Pa. |
| `pressure-factor-sigma` | float | 0.001825 | How far the pressure slowly drifts away, as a part of itself (standard deviation). |
| `pressure-factor-tau` | float | 3600 | Time constant of this drift in s. |
| `scale-factor` | float | 1 | What the airspeed is multiplied by. A tube too close to the body or a wing does not get the full speed. |
| `pressure-offset` | float | 0 | What is added to the pressure in Pa, as if the sensor had not been set to zero before the flight. |
| `noise-seed` | integer | 0 | The same seed always gives the same errors. Each airspeed sensor has its own errors, also with the same seed. |

Noise disturbs slow flight most, because the pressure grows with the square of the speed: 1 Pa too much looks like 1.3 m/s if the drone stands still, but only like 0.05 m/s at 18 m/s.

## A blocked tube

Ice, water, dirt or insects can block the tube. [Let it happen](../faults.md) in flight:

```python
drone.set_sensor_fault("Airspeed", "block")
```

Then the air of that moment is trapped in the tube, and its pressure does not change anymore. So the sensor does not notice if the drone gets faster or slower. But the air around the drone gets thinner when it climbs: 10 m higher, the reading is already about 120 Pa larger, and the drone seems to get faster and faster. When it descends, it seems to get slower. This is also what the [FAA warns pilots of](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_91-43.pdf).

## What flight controllers do with it

- **PX4** gets the pressure. It flies multirotors without it, but winged drones need it. PX4 can notice that an airspeed cannot be right, see [airspeed validation](https://docs.px4.io/main/en/advanced_config/airspeed_validation). It also finds out by itself how far the scale is off.
- **Simple Flight** does not use it.
- **ArduPilot** does not get it yet.

---

Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License.
