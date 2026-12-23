# GPS sensor settings

The GPS reports the vehicle's latitude, longitude, altitude and velocity. By
default they are exact and new in every physics step. With the settings below it
makes the errors of a real receiver: fixes come a few times per second and a
little late, and the position is off by an error that slowly wanders.

## Sample config

```json
{
  "id": "GPS",
  "type": "gps",
  "enabled": true,
  "parent-link": "Frame",
  "update-frequency": 10,
  "update-latency": 0.12,
  "horizontal-noise-sigma": 0.05,
  "vertical-noise-sigma": 0.05,
  "velocity-noise-sigma": 0.05,
  "horizontal-drift-sigma": 2.0,
  "vertical-drift-sigma": 2.5,
  "horizontal-drift-time-constant": 900,
  "vertical-drift-time-constant": 400,
  "noise-seed": 1
}
```

## Settings

All settings are optional and can't be negative.

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `update-frequency` | integer | 0 | New fixes per second. In between, the last fix stays available. 0 gives a new fix in every physics step. |
| `update-latency` | float | 0 | Age of a fix when it comes out, in seconds. |
| `horizontal-noise-sigma`, `vertical-noise-sigma` | float | 0 | Standard deviation of the position error that is new in every fix, in meters. The horizontal one is for north and for east. |
| `velocity-noise-sigma` | float | 0 | Standard deviation of the velocity error on each axis, in m/s. |
| `horizontal-drift-sigma`, `vertical-drift-sigma` | float | 0 | Standard deviation of the position error that changes slowly, in meters. |
| `horizontal-drift-time-constant`, `vertical-drift-time-constant` | float | 900, 400 | Time over which that error changes, in seconds. Must be above zero. |
| `noise-seed` | integer | 0 | The same seed always gives the same errors. Each GPS has its own errors, also with the same seed. |
| `eph-initial`, `epv-initial` | float | 100 | Reported horizontal and vertical dilution of precision at the start. |
| `eph-final`, `epv-final` | float | 0.1 | The values they settle at. |
| `eph-time-constant`, `epv-time-constant` | float | 0.9 | Time over which they settle, in seconds. |
| `eph-min-3d`, `eph-min-2d` | float | 3, 4 | A 3D or 2D fix is reported while the horizontal dilution is at or below these. |

The dilution of precision is only reported. It doesn't change the errors, and the
errors don't change it.

### Position errors

The slowly changing error is a first-order Gauss-Markov process that starts at a
random value of its full size. The drift values in the sample are measured: they
fit the GPS recordings of about 200 flights of a DJI Matrice 100
([Rodrigues et al. 2021](https://doi.org/10.1184/R1/12683453)) from the same
takeoff spot, for changes that take from 10 seconds to half an hour. The noise
values are typical, not measured. If a data sheet gives a circular error
probable (CEP), sigma is CEP / 1.18.

### Time stamps

`time_stamp` is the simulation time when the fix came out, in nanoseconds.
`time_utc_millis` is the simulation time when it was measured, in milliseconds,
so the two are `update-latency` apart.

### PX4, ArduPilot and Simulink

These connections send the latest fix at their own rate, whether it is new or not.
For PX4, set `hil-gps-update-rate-hz` to the same rate as `update-frequency`: its
default sends a fix in every physics step. A fix can still wait for up to one
period before it is sent.

---

Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.
